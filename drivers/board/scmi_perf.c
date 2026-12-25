/*
 * SM8845 CPU performance over SCMI.
 * Transport adapted from hakios-sm8845 (805567b), macan power driver.
 * The firmware owns the clocks and its own (LMh) limits; it clamps every level asked for to them.
 *
 *   scmi_perf=1   the levels and limits are logged, nothing changed (thermal=2 is given no domain)
 *   scmi_perf=2   each domain is also asked for its highest level (the UI is drawn by the CPUs);
 *                 the level it was found at stays the floor that thermal=2 holds it back to
 *
 * Each domain's attributes (PERFORMANCE_DOMAIN_ATTRIBUTES) are logged: whether this agent may set its
 * level and its limits, whether it has fast channels, its sustained frequency.
 *
 * board/thermal.c uses hakios_scmi_perf_domain() and hakios_scmi_perf_set() when the SoC has no EPSS.
 * Prime-core SCMI PERFORMANCE_LIMITS_SET ceiling (scmi_prime_max) and thermal guard / Low Power Mode
 * ceiling integration ported from melvincarroz/ios-hyper.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include <sys/systm.h>

#define SCMI_SHMEM_SIZE 0x80UL
#define SCMI_MAILBOX_SIZE 0x1000UL
#define SCMI_WORDS        ((SCMI_SHMEM_SIZE - 0x1c) / 4)
#define SCMI_PERF               0x13
#define SCMI_VERSION            0x0
#define SCMI_ATTRIBUTES         0x1
#define SCMI_PERF_DOMAIN_ATTRIBUTES 0x3
#define SCMI_PERF_LIMITS_SET    0x5
#define SCMI_PERF_LIMITS_GET    0x6
#define SCMI_PERF_LEVEL_SET     0x7
#define SCMI_PERF_LEVEL_GET     0x8
#define SCMI_PERF_DESCRIBE_FASTCHANNEL 0xb
#define SCMI_DOMAINS_MAX  4

static vm_offset_t scmi_shmem, scmi_mailbox;
static uint32_t scmi_token, scmi_doorbell;
static unsigned scmi_domains;                   /* domains with their level, limits and level indexing known */
static unsigned scmi_handed;                    /* of those, the ones thermal=2 may set: scmi_perf=2's, once raised */
static uint32_t scmi_found[SCMI_DOMAINS_MAX], scmi_top[SCMI_DOMAINS_MAX], scmi_now[SCMI_DOMAINS_MAX];
static uint32_t scmi_min[SCMI_DOMAINS_MAX];     /* firmware's lowest allowed level (LIMITS_GET limits[1]) */
static uint32_t scmi_limit_top[SCMI_DOMAINS_MAX]; /* original firmware ceiling from LIMITS_GET limits[0] */
static uint32_t scmi_limit_now[SCMI_DOMAINS_MAX]; /* narrowed ceiling set via LIMITS_SET (0: never narrowed) */
static uint32_t scmi_floor[SCMI_DOMAINS_MAX];   /* the level found, or the firmware's lowest if that is higher */
static uint32_t scmi_sustained[SCMI_DOMAINS_MAX]; /* sustained level from PERFORMANCE_DOMAIN_ATTRIBUTES (0 if unknown) */
static uint32_t scmi_sustained_khz[SCMI_DOMAINS_MAX]; /* sustained frequency in kHz (0 if unknown) */
static bool scmi_fast[SCMI_DOMAINS_MAX];        /* domain advertises fast channels (attr[0] bit 27) */
static vm_offset_t scmi_fc_set[SCMI_DOMAINS_MAX];   /* mapped fastchannel LEVEL_SET register (0: use mailbox) */
static vm_offset_t scmi_fc_db[SCMI_DOMAINS_MAX];    /* mapped fastchannel doorbell register (if scmi_fc_has_db) */
static vm_offset_t scmi_fc_get[SCMI_DOMAINS_MAX];   /* mapped fastchannel LEVEL_GET register */
static uint32_t scmi_fc_db_set[SCMI_DOMAINS_MAX];   /* doorbell set mask */
static uint32_t scmi_fc_db_pres[SCMI_DOMAINS_MAX];  /* doorbell preserve mask */
static uint32_t scmi_fc_rate_us[SCMI_DOMAINS_MAX];  /* firmware fastchannel rate limit in microseconds */
static uint64_t scmi_fc_gap_abs[SCMI_DOMAINS_MAX];  /* minimum abs-time gap between runtime fastchannel writes */
static uint64_t scmi_fc_last_abs[SCMI_DOMAINS_MAX]; /* abs-time of last fastchannel write */
static bool scmi_fc_has_db[SCMI_DOMAINS_MAX];
static bool scmi_can_scale[SCMI_DOMAINS_MAX];       /* verified scalable domain for dynamic CPU governor */
static LCK_GRP_DECLARE(scmi_lock_group, "hakios-scmi-perf");
static LCK_MTX_DECLARE(scmi_lock, &scmi_lock_group);   /* one message on the channel at a time */

static vm_offset_t
scmi_map_fc_reg(uint64_t phys, uint64_t share_phys, vm_offset_t share_va)
{
	vm_offset_t page = (vm_offset_t)(phys & ~0xfffULL);
	vm_offset_t off = (vm_offset_t)(phys & 0xfffULL);
	vm_offset_t map;

	if (phys == 0 || (phys & (sizeof(uint32_t) - 1)) != 0 || off + sizeof(uint32_t) > 0x1000UL) {
		return 0;
	}
	if (share_va != 0 && (share_phys & ~0xfffULL) == (phys & ~0xfffULL)) {
		return (share_va & ~0xfffUL) + off;
	}
	map = ml_io_map(page, 0x1000UL);
	return map != 0 ? map + off : 0;
}

static void
scmi_fc_settle(unsigned domain)
{
	uint32_t us = scmi_fc_rate_us[domain];

	if (us > 25000u) {
		us = 50000u;
	} else {
		us *= 2u;
		if (us < 2000u) {
			us = 2000u;
		}
	}
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
scmi_fc_write(unsigned domain, uint32_t level)
{
	*(volatile uint32_t *)scmi_fc_set[domain] = level;
	hakios_barrier();
	if (scmi_fc_has_db[domain]) {
		volatile uint32_t *db = (volatile uint32_t *)scmi_fc_db[domain];
		uint32_t v = scmi_fc_db_pres[domain] != 0 ?
		    ((*db & scmi_fc_db_pres[domain]) | scmi_fc_db_set[domain]) :
		    scmi_fc_db_set[domain];

		*db = v;
		hakios_barrier();
	}
}

static volatile uint32_t *
scmi_word(unsigned offset)
{
	return (volatile uint32_t *)(scmi_shmem + offset);
}

static void
scmi_ring(void)
{
	hakios_barrier();
	*(volatile uint32_t *)(scmi_mailbox + scmi_doorbell) = 1;
	hakios_barrier();
}

/*
 * One SCMI message of the performance protocol. Returns the SCMI status (0: success), or -100 and
 * below when the channel did not answer; `out` gets the answer's words after the status. -100: nothing
 * was sent (the channel was not free); -101 and below: sent, and the answer not there or not readable.
 */
static int
scmi_query(uint32_t message, const uint32_t *in, unsigned nin, uint32_t *out, unsigned nout, unsigned *nanswer)
{
	uint32_t header, length;
	unsigned i, words;

	for (i = 0; i < 1000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (nin > SCMI_WORDS || !(*scmi_word(0x4) & 1)) {
		return -100;
	}
	header = ((++scmi_token & 0x3ff) << 18) | (SCMI_PERF << 10) | message;
	*scmi_word(0x10) = 0;
	*scmi_word(0x14) = 4 + 4 * nin;
	*scmi_word(0x18) = header;
	for (i = 0; i < nin; i++) {
		*scmi_word(0x1c + 4 * i) = in[i];
	}
	hakios_barrier();
	*scmi_word(0x4) = 0;
	scmi_ring();
	for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (!(*scmi_word(0x4) & 1)) {
		return -101;
	}
	if (*scmi_word(0x4) & 2) {
		return -102;
	}
	if (*scmi_word(0x18) != header) {
		return -103;
	}
	length = *scmi_word(0x14);
	if (length < 8 || length > SCMI_SHMEM_SIZE - 0x18 || (length & 3)) {
		return -104;
	}
	words = (length - 8) / 4;
	for (i = 0; i < nout && i < words; i++) {
		out[i] = *scmi_word(0x20 + 4 * i);
	}
	if (nanswer != NULL) {
		*nanswer = words;
	}
	return (int)*scmi_word(0x1c);
}

void hakios_scmi_perf_init(void);
int hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top);
int hakios_scmi_perf_set(unsigned domain, uint32_t level);
int hakios_scmi_perf_gov_domain(unsigned domain, uint32_t *min_level, uint32_t *found, uint32_t *top,
    uint32_t *sustained_khz);
int hakios_scmi_perf_gov_set(unsigned domain, uint32_t level);
int hakios_scmi_perf_set_limits(unsigned domain, uint32_t max_level);
uint32_t hakios_scmi_perf_now(unsigned domain);
static int scmi_set_clamped(unsigned domain, uint32_t level, uint32_t lower);
static int scmi_set(unsigned domain, uint32_t level);
static int scmi_apply_limits(unsigned domain, uint32_t max_level);
#if defined(FAKEKERNEL_H)
#ifndef HAKIOS_TEST_THERMAL_GUARD
static inline uint32_t hakios_thermal_guard(void) { return 0; }
#endif
#else
extern uint32_t hakios_thermal_guard(void);
#endif

void
hakios_scmi_perf_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t version, attributes, enabled = 0;
	unsigned words;

	if (!hakios_board_has(HAKIOS_HAS_CPUFREQ_SCMI) ||
	    !PE_parse_boot_argn("scmi_perf", &enabled, sizeof(enabled)) || enabled < 1 || enabled > 2) {
		return;
	}
	scmi_doorbell = board->scmi_perf.doorbell;
	if (!board->scmi_perf.shmem || !board->scmi_perf.mailbox ||
	    scmi_doorbell > SCMI_MAILBOX_SIZE - sizeof(uint32_t) || (scmi_doorbell & 3)) {
		hakios_say("scmi-perf: invalid channel description\n");
		return;
	}
	scmi_shmem = ml_io_map(board->scmi_perf.shmem, SCMI_SHMEM_SIZE);
	scmi_mailbox = ml_io_map(board->scmi_perf.mailbox, SCMI_MAILBOX_SIZE);
	if (!scmi_shmem || !scmi_mailbox) {
		hakios_say("scmi-perf: cannot map SCMI channel\n");
		return;
	}
	if (scmi_query(SCMI_VERSION, NULL, 0, &version, 1, &words) != 0 || words < 1 ||
	    scmi_query(SCMI_ATTRIBUTES, NULL, 0, &attributes, 1, &words) != 0 || words < 1) {
		hakios_say("scmi-perf: SCMI performance protocol unavailable\n");
		return;
	}

	uint32_t domains = MIN(attributes & 0xffff, SCMI_DOMAINS_MAX);
	hakios_say("scmi-perf: SCMI performance %u.%u, %u domains\n",
	    version >> 16, version & 0xffff, domains);
	for (uint32_t domain = 0; domain < domains; domain++) {
		uint32_t level = 0, limits[2] = { 0, 0 }, attr[4];
		uint32_t sustained = 0, sustained_khz = 0;
		bool have_level, have_limits, indexed = false, fast = false;

		/* what this agent may do with the domain, as the firmware says (PERFORMANCE_DOMAIN_ATTRIBUTES) */
		if (scmi_query(SCMI_PERF_DOMAIN_ATTRIBUTES, &domain, 1, attr, 4, &words) == 0 && words >= 1) {
			sustained_khz = words >= 4 ? attr[2] : 0;
			sustained = words >= 4 ? attr[3] : 0;
			fast = (attr[0] >> 27) & 1;
			hakios_say("scmi-perf: domain %u attributes %#x: set limits %u, set level %u, fast channels %u, "
			    "level indexing %u, sustained %u kHz at level %u\n", domain, attr[0], attr[0] >> 31, (attr[0] >> 30) & 1,
			    fast, (attr[0] >> 25) & 1, sustained_khz, sustained);
			indexed = (attr[0] >> 25) & 1;
		}

		have_level = scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) == 0 && words >= 1;
		if (have_level) {
			hakios_say("scmi-perf: domain %u current level %u\n", domain, level);
		}
		have_limits = scmi_query(SCMI_PERF_LIMITS_GET, &domain, 1, limits, 2, &words) == 0 && words >= 2;
		if (have_limits) {
			hakios_say("scmi-perf: domain %u limits %u..%u\n", domain, limits[1], limits[0]);
		}
		/*
		 * SM8850 warm-boot firmware quirk: LIMITS_GET can return degenerate/inverted bounds
		 * (e.g. 0..0 on domain 1 with current level 8, sustained 26) or an out-of-range sentinel
		 * ceiling (e.g. 0..255 on a 27-OPP indexed domain). Sanitize bogus limits to safe OPP
		 * bounds so domain 1 is preserved and out-of-range ceilings are never requested.
		 */
		if (have_level && have_limits) {
			if ((limits[0] < limits[1] || (limits[0] == limits[1] && (limits[0] < level || limits[0] == 0))) &&
			    (sustained > 0 || level > 0)) {
				uint32_t safe_max = MAX(sustained, level);
				uint32_t safe_min = 0;

				hakios_say("scmi-perf: domain %u bogus limits %u..%u (level %u, sustained %u), "
				    "falling back to %u..%u\n", domain, limits[1], limits[0], level, sustained,
				    safe_min, safe_max);
				limits[0] = safe_max;
				limits[1] = safe_min;
			} else if (indexed && sustained > 0 && level <= sustained && limits[1] <= sustained &&
			    (uint64_t)limits[0] > (uint64_t)sustained * 2u) {
				hakios_say("scmi-perf: domain %u bogus limits %u..%u (level %u, sustained %u), "
				    "falling back to %u..%u\n", domain, limits[1], limits[0], level, sustained,
				    limits[1], sustained);
				limits[0] = sustained;
			}
		}
		/* only a prefix of domains that answered both is handed on: a gap would shift the numbering */
		if (!have_level || !have_limits || domain != scmi_domains || limits[0] < level) {
			continue;
		}
		/*
		 * Without level indexing a level is one of the values the firmware lists (PERFORMANCE_DESCRIBE_LEVELS), not
		 * a step: the top less one, the first that thermal=2 would ask for, is none of them. Such a domain is neither
		 * raised nor handed on, and with it the prefix ends.
		 */
		if (!indexed) {
			hakios_say("scmi-perf: domain %u: its levels are not known to be steps (no level indexing): left as found, "
			    "and not held back by thermal\n", domain);
			continue;
		}
		scmi_found[domain] = scmi_now[domain] = level;
		scmi_min[domain] = limits[1];
		scmi_top[domain] = limits[0];
		scmi_limit_top[domain] = limits[0];
		scmi_limit_now[domain] = 0;
		scmi_floor[domain] = MAX(level, limits[1]);
		scmi_sustained[domain] = sustained;
		scmi_sustained_khz[domain] = sustained_khz;
		scmi_fast[domain] = fast;
		scmi_domains++;
	}
	if (enabled >= 2) {
		uint32_t fc_enable = 1, scmi_max = 0, prime_max = 0;

		PE_parse_boot_argn("scmi_fc", &fc_enable, sizeof(fc_enable));
		/*
		 * Optional per-domain ceilings via SCMI PERFORMANCE_LIMITS_SET before the boot raise:
		 *   scmi_max=LEVEL        optional ceiling level for non-prime domains (default 0 = uncapped); clamps
		 *                         both LIMITS_SET and scmi_top before boot raise (restored in quiesce()).
		 *   scmi_prime_max=LEVEL  optional ceiling level for the prime (last) domain when scmi_domains >= 2
		 *                         (default 0 = uncapped); clamps both LIMITS_SET and scmi_top before boot
		 *                         raise (restored in quiesce()).
		 */
		PE_parse_boot_argn("scmi_max", &scmi_max, sizeof(scmi_max));
		PE_parse_boot_argn("scmi_prime_max", &prime_max, sizeof(prime_max));
		for (unsigned domain = 0; domain < scmi_domains; domain++) {
			bool is_prime = (scmi_domains >= 2 && domain == scmi_domains - 1);
			uint32_t req_max = is_prime ? prime_max : scmi_max;

			if (req_max > 0) {
				uint32_t cap = MAX(req_max, scmi_min[domain]);

				if (cap < scmi_limit_top[domain]) {
					int lrc = scmi_apply_limits(domain, cap);

					hakios_say("scmi-perf: %sdomain %u cap via LIMITS_SET to %u..%u: status %d\n",
					    is_prime ? "prime " : "", domain, scmi_min[domain], cap, lrc);
					scmi_top[domain] = MIN(scmi_top[domain], cap);
					if (cap < scmi_found[domain]) {
						scmi_floor[domain] = MIN(scmi_floor[domain], scmi_top[domain]);
					}
					if (scmi_sustained[domain] > scmi_top[domain] &&
					    scmi_limit_top[domain] > scmi_min[domain]) {
						uint32_t old_span = scmi_limit_top[domain] - scmi_min[domain];
						uint32_t new_span = scmi_top[domain] - scmi_min[domain];

						scmi_sustained_khz[domain] = (uint32_t)((uint64_t)scmi_sustained_khz[domain] *
						    new_span / old_span);
					}
				}
			}
			uint32_t orig_top = scmi_top[domain];

			/* Query (and map when scmi_fc!=0) firmware-advertised fastchannels before setting levels. */
			if (scmi_fast[domain]) {
				static const uint32_t msgs[2] = { SCMI_PERF_LEVEL_SET, SCMI_PERF_LEVEL_GET };

				for (unsigned m = 0; m < 2; m++) {
					uint32_t in[2] = { domain, msgs[m] };
					uint32_t fc[11] = { 0 };
					unsigned fc_words = 0;
					int fc_status;

					lck_mtx_lock(&scmi_lock);
					fc_status = scmi_query(SCMI_PERF_DESCRIBE_FASTCHANNEL, in, 2, fc, 11, &fc_words);
					lck_mtx_unlock(&scmi_lock);
					if (fc_status == 0 && fc_words >= 5) {
						uint64_t addr = ((uint64_t)fc[3] << 32) | fc[2];
						uint64_t db = fc_words >= 7 ? (((uint64_t)fc[6] << 32) | fc[5]) : 0ull;
						uint64_t db_set = fc_words >= 9 ? (((uint64_t)fc[8] << 32) | fc[7]) : 0ull;
						uint64_t db_pres = fc_words >= 11 ? (((uint64_t)fc[10] << 32) | fc[9]) : 0ull;
						uint32_t rate_us = fc[1] & 0xfffffu;
						bool has_db = (fc[0] & 1u) != 0;
						uint32_t db_width = (fc[0] >> 1) & 3u;
						bool db_ok = !has_db ||
						    (fc_words >= 11 && db != 0 && db_width == 2 &&
						     (db_set >> 32) == 0 && (db_pres >> 32) == 0);

						hakios_say("scmi-perf: domain %u fastchannel msg %#x: addr %#llx size %u attr %#x "
						    "rate %u db %#llx set %#llx pres %#llx (%u words)\n", domain, msgs[m], addr,
						    fc[4], fc[0], rate_us, db, db_set, db_pres, fc_words);
						if (fc_enable && fc[4] == 4 && addr != 0) {
							if (msgs[m] == SCMI_PERF_LEVEL_SET && db_ok) {
								vm_offset_t sva = scmi_map_fc_reg(addr, 0, 0);
								vm_offset_t dva = has_db ? scmi_map_fc_reg(db, addr, sva) : 0;

								if (sva != 0 && (!has_db || dva != 0)) {
									scmi_fc_set[domain] = sva;
									scmi_fc_db[domain] = dva;
									scmi_fc_db_set[domain] = (uint32_t)db_set;
									scmi_fc_db_pres[domain] = (uint32_t)db_pres;
									scmi_fc_has_db[domain] = has_db;
									scmi_fc_rate_us[domain] = rate_us;
									if (rate_us != 0) {
										nanoseconds_to_absolutetime((uint64_t)rate_us * NSEC_PER_USEC,
										    &scmi_fc_gap_abs[domain]);
									}
								}
							} else if (msgs[m] == SCMI_PERF_LEVEL_GET) {
								scmi_fc_get[domain] = scmi_map_fc_reg(addr, 0, 0);
							}
						}
					}
				}
			}

			int status = scmi_set(domain, scmi_top[domain]);
			uint32_t level = 0;

			if (scmi_fc_set[domain] != 0) {
				scmi_fc_settle(domain);
			}
			lck_mtx_lock(&scmi_lock);
			if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
				level = UINT32_MAX;
			}
			lck_mtx_unlock(&scmi_lock);
			if (scmi_fc_get[domain] != 0) {
				uint32_t fc_lvl = *(volatile uint32_t *)scmi_fc_get[domain];

				hakios_say("scmi-perf: domain %u asked for level %u%s: status %d, now %d (fc_get %u)\n", domain,
				    scmi_top[domain], scmi_fc_set[domain] != 0 ? " (fc)" : "", status, (int)level, fc_lvl);
				if (level == scmi_found[domain] &&
				    ((fc_lvl > scmi_found[domain] && fc_lvl <= scmi_top[domain]) ||
				     (orig_top < scmi_found[domain] && fc_lvl < scmi_found[domain] && fc_lvl >= scmi_min[domain]))) {
					level = fc_lvl;
				}
			} else {
				hakios_say("scmi-perf: domain %u asked for level %u: status %d, now %d\n", domain,
				    scmi_top[domain], status, (int)level);
			}
			/*
			 * Some Qualcomm PDP firmwares (e.g. SM8850 prime cluster) report a boost ceiling in LIMITS_GET above
			 * the sustained level, accept that level with status 0, yet silently ignore it and stay at the boot level.
			 * When the readback is unchanged, retry at the domain's sustained level and clamp scmi_top to what the
			 * firmware actually applied so thermal=2 steps down from the real ceiling.
			 */
			if (status == 0 && level == scmi_found[domain] &&
			    scmi_sustained[domain] > scmi_found[domain] && scmi_sustained[domain] < scmi_top[domain]) {
				status = scmi_set(domain, scmi_sustained[domain]);
				level = 0;
				if (scmi_fc_set[domain] != 0) {
					scmi_fc_settle(domain);
				}
				lck_mtx_lock(&scmi_lock);
				if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
					level = UINT32_MAX;
				}
				lck_mtx_unlock(&scmi_lock);
				if (scmi_fc_get[domain] != 0) {
					uint32_t fc_lvl = *(volatile uint32_t *)scmi_fc_get[domain];

					hakios_say("scmi-perf: domain %u sustained fallback level %u%s: status %d, now %d (fc_get %u)\n",
					    domain, scmi_sustained[domain], scmi_fc_set[domain] != 0 ? " (fc)" : "", status,
					    (int)level, fc_lvl);
					if (level == scmi_found[domain] && fc_lvl > scmi_found[domain] && fc_lvl <= scmi_sustained[domain]) {
						level = fc_lvl;
					}
				} else {
					hakios_say("scmi-perf: domain %u sustained fallback level %u: status %d, now %d\n", domain,
					    scmi_sustained[domain], status, (int)level);
				}
			}
			/*
			 * Not raised (or clamped below requested top): thermal=2 starts from the top, and its first step down
			 * would ask for the top less one -- above where the domain is, while the phone is hot. Clamp scmi_top
			 * (and scmi_now when readback confirms the level) to what the firmware actually applied, or to found
			 * if the domain never moved. One the firmware took without an answer is put back at the run's end.
			 */
			if (orig_top < scmi_found[domain]) {
				if (status != 0 || level == UINT32_MAX) {
					if (status == 0 && level == UINT32_MAX) {
						scmi_now[domain] = UINT32_MAX;
					}
				} else if (level < scmi_found[domain]) {
					scmi_now[domain] = level;
					if (level < scmi_top[domain]) {
						scmi_top[domain] = level;
					}
					if (scmi_top[domain] > scmi_min[domain]) {
						scmi_can_scale[domain] = true;
						scmi_floor[domain] = scmi_min[domain];
					}
				} else {
					scmi_now[domain] = scmi_found[domain];
				}
			} else if (status != 0 || level == UINT32_MAX) {
				if (status == 0 && level == UINT32_MAX) {
					scmi_now[domain] = UINT32_MAX;  /* SET accepted, readback failed: quiesce still restores found */
				}
				scmi_top[domain] = scmi_found[domain];
			} else if (level <= scmi_found[domain]) {
				scmi_top[domain] = scmi_found[domain];
				scmi_now[domain] = scmi_found[domain];
			} else if (level < scmi_top[domain]) {
				scmi_top[domain] = level;
				scmi_now[domain] = level;
			}
			if (scmi_top[domain] > scmi_found[domain]) {
				scmi_can_scale[domain] = true;
			} else if (!scmi_can_scale[domain] && status == 0 && orig_top == scmi_found[domain] &&
			    scmi_found[domain] > scmi_min[domain]) {
				/*
				 * Domain booted already at its top level (e.g. SM8850 cluster 0 at level 27): probe one
				 * step down and restore to confirm whether the firmware honors downward scaling for idle.
				 */
				uint32_t probe = scmi_found[domain] - 1;
				uint32_t got = UINT32_MAX;

				if (scmi_set_clamped(domain, probe, scmi_min[domain]) == 0) {
					if (scmi_fc_set[domain] != 0) {
						scmi_fc_settle(domain);
					}
					lck_mtx_lock(&scmi_lock);
					if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &got, 1, &words) != 0 || words < 1) {
						got = UINT32_MAX;
					}
					lck_mtx_unlock(&scmi_lock);
					if (scmi_fc_get[domain] != 0) {
						uint32_t fc_got = *(volatile uint32_t *)scmi_fc_get[domain];

						if (got == scmi_found[domain] && fc_got < scmi_found[domain]) {
							got = fc_got;
						}
					}
					int restore_rc = scmi_set_clamped(domain, scmi_found[domain], scmi_min[domain]);

					if (restore_rc == 0 && got != UINT32_MAX && got < scmi_found[domain]) {
						scmi_can_scale[domain] = true;
						scmi_floor[domain] = scmi_min[domain];
						hakios_say("scmi-perf: domain %u scales down (probe %u -> now %u, restored %u)\n",
						    domain, probe, got, scmi_found[domain]);
					} else if (restore_rc != 0) {
						scmi_now[domain] = UINT32_MAX;
						hakios_say("scmi-perf: domain %u downward probe restore to %u failed (%d)\n",
						    domain, scmi_found[domain], restore_rc);
					}
				}
			}
		}
		scmi_handed = scmi_domains;
	}
}

/*
 * At the run's end (osfmk/arm64/loader_return.c; the other processors stopped, interrupts off): each domain asked back to
 * the level it was found at. The loader runs a next kernel without a reset: one left at the top finds it there, takes it for
 * where the firmware left it, and thermal=2 has nothing to hold back from it. No lock is taken -- nobody else runs -- and the
 * channel's waits are bounded (scmi_query()).
 */
void
hakios_scmi_perf_quiesce(void)
{
	unsigned domain, i;
	bool need_limits = false;

	for (domain = 0; domain < scmi_domains; domain++) {
		if (scmi_limit_now[domain] != 0 && scmi_limit_now[domain] != scmi_limit_top[domain]) {
			need_limits = true;
			break;
		}
	}
	for (domain = 0; domain < scmi_domains && scmi_now[domain] == scmi_found[domain]; domain++) {
	}
	if (domain == scmi_domains && !need_limits) {
		return;
	}
	/*
	 * A core stopped in scmi_query() after the channel's free bit was cleared and before the doorbell was rung leaves a
	 * message the firmware was never told of, and the channel busy for good: every level below would be given up on.
	 * The lock held by nobody who will run again says a message is under way; once the firmware has had as long as it
	 * is given to answer one, the doorbell is rung for it, once, and the answer waited for as long again.
	 */
	if (!(*scmi_word(0x4) & 1)) {
		bool held = !lck_mtx_try_lock(&scmi_lock);

		if (!held) {
			lck_mtx_unlock(&scmi_lock);
		}
		for (i = 0; held && i < 5000 && !(*scmi_word(0x4) & 1); i++) {
			delay_for_interval(10, NSEC_PER_USEC);
		}
		if (held && !(*scmi_word(0x4) & 1)) {
			hakios_say("scmi-perf: at the run's end: the channel busy with a message never rung for: rung\n");
			scmi_ring();
			for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
				delay_for_interval(10, NSEC_PER_USEC);
			}
		}
	}
	for (domain = 0; domain < scmi_domains; domain++) {
		if (scmi_limit_now[domain] != 0 && scmi_limit_now[domain] != scmi_limit_top[domain] && (*scmi_word(0x4) & 1)) {
			uint32_t lin[3] = { domain, scmi_limit_top[domain], scmi_min[domain] };
			unsigned lwords;
			int lstatus = scmi_query(SCMI_PERF_LIMITS_SET, lin, 3, NULL, 0, &lwords);

			hakios_say("scmi-perf: at the run's end: domain %u limits back to %u..%u: status %d\n",
			    domain, lin[2], lin[1], lstatus);
			if (lstatus == 0) {
				scmi_limit_now[domain] = scmi_limit_top[domain];
			}
		}
	}
	for (domain = 0; domain < scmi_domains; domain++) {
		uint32_t in[2] = { domain, scmi_found[domain] };
		unsigned words;
		int status;

		if (scmi_now[domain] == scmi_found[domain]) {
			continue;
		}
		if (scmi_fc_set[domain] != 0) {
			scmi_fc_write(domain, scmi_found[domain]);
			scmi_now[domain] = scmi_found[domain];
			hakios_say("scmi-perf: at the run's end: domain %u back at level %u (fc)\n", domain, scmi_found[domain]);
			continue;
		}
		status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
		if (status == 0) {
			scmi_now[domain] = scmi_found[domain];
		}
		hakios_say("scmi-perf: at the run's end: domain %u back at level %u: status %d\n", domain, scmi_found[domain], status);
	}
}

/* A domain's levels for the thermal limiter: 0 when there is no such domain, or none it may set (scmi_perf=1). */
int
hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top)
{
	if (domain >= scmi_handed) {
		return 0;
	}
	*found = MIN(scmi_found[domain], scmi_top[domain]);
	*top = scmi_top[domain];
	return 1;
}

/* Ask for a level of a domain handed on to thermal (clamped to its floor and its top); the SCMI status, 0: done. */
int
hakios_scmi_perf_set(unsigned domain, uint32_t level)
{
	if (domain >= scmi_handed) {
		return -1;
	}
	return scmi_set(domain, level);
}

/* A domain's full range for cpufreq's dynamic governor (down to firmware min, below boot level when idle). */
int
hakios_scmi_perf_gov_domain(unsigned domain, uint32_t *min_level, uint32_t *found, uint32_t *top,
    uint32_t *sustained_khz)
{
	if (domain >= scmi_handed || !scmi_can_scale[domain]) {
		return 0;
	}
	if (min_level != NULL) {
		*min_level = scmi_min[domain];
	}
	if (found != NULL) {
		*found = scmi_found[domain];
	}
	if (top != NULL) {
		*top = scmi_top[domain];
	}
	if (sustained_khz != NULL) {
		*sustained_khz = scmi_sustained_khz[domain];
	}
	return 1;
}

static int
scmi_apply_limits(unsigned domain, uint32_t max_level)
{
	uint32_t in[3];
	unsigned words;
	int status;

	max_level = MIN(MAX(max_level, scmi_min[domain]), scmi_limit_top[domain]);
	in[0] = domain;
	in[1] = max_level;
	in[2] = scmi_min[domain];
	lck_mtx_lock(&scmi_lock);
	status = scmi_query(SCMI_PERF_LIMITS_SET, in, 3, NULL, 0, &words);
	if (status == 0) {
		scmi_limit_now[domain] = max_level;
	}
	lck_mtx_unlock(&scmi_lock);
	return status;
}

/* Narrow or restore a domain's ceiling via SCMI PERFORMANCE_LIMITS_SET (floor kept as firmware min). */
int
hakios_scmi_perf_set_limits(unsigned domain, uint32_t max_level)
{
	if (domain >= scmi_handed) {
		return -1;
	}
	return scmi_apply_limits(domain, max_level);
}

/* Dynamic governor level set (clamped to [scmi_min, thermal-guard-adjusted scmi_top]; no-op when unchanged). */
int
hakios_scmi_perf_gov_set(unsigned domain, uint32_t level)
{
	uint32_t guard;

	if (domain >= scmi_handed) {
		return -1;
	}
	guard = hakios_thermal_guard();
	if (guard != 0 && scmi_top[domain] > scmi_min[domain]) {
		uint64_t span = (uint64_t)(scmi_top[domain] - scmi_min[domain]);
		uint32_t drop = (uint32_t)((span * (uint64_t)MIN(guard, 9u)) / 9u);
		uint32_t cap = scmi_top[domain] - drop;

		if (level > cap) {
			level = cap;
		}
	}
	return scmi_set_clamped(domain, level, scmi_min[domain]);
}

/* Current cached SCMI level for telemetry (UINT32_MAX when unknown or out of range). */
uint32_t
hakios_scmi_perf_now(unsigned domain)
{
	if (domain >= scmi_domains) {
		return UINT32_MAX;
	}
	return scmi_now[domain];
}

static int
scmi_set(unsigned domain, uint32_t level)
{
	return scmi_set_clamped(domain, level, scmi_floor[domain]);
}

static int
scmi_set_clamped(unsigned domain, uint32_t level, uint32_t lower)
{
	uint32_t in[2], was;
	unsigned words;
	int status;

	/* (the top wins over a lower bound above it: a domain not raised has the level found for its top) */
	level = MIN(MAX(level, lower), scmi_top[domain]);
	in[0] = domain;
	in[1] = level;
	lck_mtx_lock(&scmi_lock);
	was = scmi_now[domain];
	if (lower == scmi_min[domain] && was == level) {
		lck_mtx_unlock(&scmi_lock);
		return 0;
	}
	if (scmi_fc_set[domain] != 0) {
		uint64_t now = mach_absolute_time();

		if (lower == scmi_min[domain] && scmi_fc_gap_abs[domain] != 0 && scmi_fc_last_abs[domain] != 0 &&
		    now - scmi_fc_last_abs[domain] < scmi_fc_gap_abs[domain]) {
			lck_mtx_unlock(&scmi_lock);
			return -1;
		}
		/*
		 * Mark unknown before writing so if another core stops us in loader_return() mid-write,
		 * hakios_scmi_perf_quiesce() still restores the domain to scmi_found[domain].
		 */
		scmi_now[domain] = UINT32_MAX;
		hakios_barrier();
		scmi_fc_write(domain, level);
		scmi_fc_last_abs[domain] = mach_absolute_time();
		scmi_now[domain] = level;
		lck_mtx_unlock(&scmi_lock);
		return 0;
	}
	/*
	 * (not known from before the doorbell is rung until the answer is read: a core stopped in between -- the way back to
	 * the loader -- leaves the quiesce to put the domain back whatever it is, not take it for the level it was)
	 */
	scmi_now[domain] = UINT32_MAX;
	status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
	if (status == 0) {
		scmi_now[domain] = level;
	} else if (status >= -100) {
		/* (nothing sent, or refused by the firmware: where it was) */
		scmi_now[domain] = was;
	}
	/* (-101 and below: the doorbell was rung and no answer can be read: the firmware may have taken the level, unknown) */
	lck_mtx_unlock(&scmi_lock);
	return status;
}
