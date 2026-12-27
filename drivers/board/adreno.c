/*
 * The GPU: an Adreno of the A660 family (642, 642L, 643), woken step by step up to a picture that
 * it fills and the panel shows. Where its blocks are is the SoC file's adreno { }, what differs
 * from one GPU to the next the board's gpu { }; nothing here is touched unless a boot-arg asks for it.
 *
 * Boot-arg gpu=1, on the phone and with the GPU's firmware in the small image: the GPU is
 * started while the system starts and kept for the window server to draw with (the service
 * HakiosGPU; "the GPU kept on" below). Should a step fail, one line says which, and the system
 * draws in software as it does without the boot-arg.
 *
 * The steps are how this was found out, and they stay for looking: how much of the GPU a kernel
 * under Qualcomm's hypervisor may reach was not known, and an access the hypervisor does not
 * like ends the run, at once or a quarter of a minute later, and often without a word. adreno=N
 * performs steps 1 to N and stops; a step says what it is about to touch before it touches it
 * and what it found after, reads come before writes, and a step that does not find what it
 * needs ends the sequence instead of going on blind.
 *
 *   1  reads   what feeds the GPU from outside: its clocks in the global clock controller, and
 *              the names RPMh knows its supplies by
 *   2  reads   the fuses that say which GPU this is
 *   3  reads   the GPU's own clock controller, as the boot loader left it
 *   4  writes  the "CX" power switch on: the half of the GPU block that is not the 3D core --
 *              the power management processor ("GMU"), the bus interface, the GPU's SMMU
 *   5  writes  the clocks of that half on, and measures with the SoC's frequency counter whether
 *              they run: the control register of one of them does not say
 *   6  reads   the first words from the GPU block itself: registers of the GMU (among them a
 *              counter that should be seen counting) and of the bus interface
 *   7  reads   the GMU's own channel to RPMh
 *   8  reads   the SMMU in front of the GPU: its ID registers, and which stream goes where
 *   9  reads   that SMMU's first translation context
 *  10  writes  two words into the GMU's memory and reads them back: the way its firmware goes
 *  11  asks    TrustZone questions that pass no memory: whether it takes calls from this kernel,
 *              and which firmware images it says it authenticates
 *  12  asks    TrustZone to check the signature of the GPU's "zap shader", the signed image
 *              without which the 3D core stays locked in secure mode: its header goes from the
 *              small image (fw/a660_zap.mdt) into memory of ours that TrustZone is pointed at
 *  13  writes  page tables for the memory the GMU's firmware asks for, and the SMMU: a
 *              translation context with those tables, and the GMU's requests sent through it
 *  14  writes  the GMU's firmware (fw/a660_gmu.bin) into its own memory and into that memory
 *  15  writes  the GMU's configuration, and lets its processor out of reset: the firmware runs
 *  16  writes  the GMU's connection to RPMh; starts its message queues ("HFI")
 *  17  talks   to the GMU: the tables it needs, and the request to power the 3D core, whose
 *              registers are then read
 *  18  writes  the 3D core's translation context, with its ring and its microcode
 *              (fw/a660_sqe.fw) in it
 *  19  asks    TrustZone to load the zap shader (and first to give up the one a kernel before
 *              this one may have left; the stop at the end of a run asks for that too)
 *  20  writes  the 3D core's registers; starts its command processor and gives it its first
 *              command
 *  21  commands the 3D core out of secure mode, and to write a word into a page of ours
 *  22  commands a picture filled with three colours, and shows it on the panel
 * When the steps are over, what they started is stopped again, in reverse, and the CX half
 * switched off: nothing of the GPU block outlives the run (its SMMU contexts point into this
 * kernel's memory), and the next one starts from what the phone's own start leaves.
 *
 * The firmware is the phone's own, from /vendor/firmware of its Android. There is no register that holds the chip ID (0x06030500,
 * "qcom,chipid" in the device tree): the fuses of step 2 are all the hardware says about
 * itself, and the GMU's version is a property of its firmware.
 *
 * More boot-args:
 *   adreno_only=K      step K alone (what steps 6 to 10 need, they check for themselves: within
 *                      one session of the loader, power and clocks stay as an earlier run left them)
 *   adreno_skip=MASK   leave out the steps whose bits are set (bit 2 = step 2)
 *   adreno_pause=MS    how long the newest step waits after announcing a group of accesses
 *                      (default 2200). The loader, watching from another core (bootcpu=N), writes
 *                      the end of our log to storage every two seconds, and after a silent reset
 *                      that note is all there is.
 *   adreno_fine=1      the newest step waits like that before every single access
 *   adreno_keep=1      with adreno=21: the GPU is not stopped again but kept for the system to draw
 *                      with, through the service HakiosGPU (see "the GPU kept on" below); it is
 *                      given back when the run ends (adreno_dirty=1: left as a panic leaves it)
 *   adreno_speed=N     step 17 asks the GMU for the 3D core's Nth speed: 1 315 MHz, 2 450 MHz,
 *                      3 550 MHz (the default: the most this phone's GPU is rated for)
 *   adreno_blind=1     step 20 starts the command processor with its microcode nowhere, and
 *   adreno_stream1=N   step 18 leaves the core's second stream out (0) or gives it an empty
 *                      context of its own (2): what the SMMU then records shows what the core
 *                      asks for. With 0 and the microcode in place the phone resets.
 *   adreno_watch=S     after the last step, say once a second for S seconds (default 20) that
 *                      the machine is still alive, and what was written last
 *   adreno_return=1    when all is over, go back to the loader instead of starting the system
 *   display_probe=1    before any step: read what the firmware left the display controller
 *                      doing (display_probe() below; two clocks are turned on, nothing else written)
 * The system does not go on starting until all of this is over, so that the end of the log is
 * ours; the touch screen driver's start would talk across it (leave touchscreen=1 out).
 *
 * Addresses are from the phone's own device tree ("dt:" below; the nodes qcom,kgsl-3d0@3d00000,
 * qcom,gmu@3d69000, clock-controller@3d90000, qcom,gdsc@3d9106c, kgsl-smmu@3da0000,
 * qfprom@780000), register layouts from Linux, where SC7280 is this SoC: drivers/clk/qcom/
 * {gcc,gpucc}-sc7280.c, gdsc.c, clk-rcg2.c, drivers/gpu/drm/msm/adreno/a6xx_gmu.c with
 * registers/adreno/a6xx{,_gmu}.xml, drivers/iommu/arm/arm-smmu/arm-smmu.h, drivers/soc/qcom/
 * cmd-db.c, drivers/firmware/qcom/qcom_scm{,-smc}.c, drivers/soc/qcom/mdt_loader.c. The phone's
 * vendor kernel agrees on every offset used here, and is the only source for the frequency counter.
 */
#include "adreno_internal.h"

const struct adreno_board_profile *adreno_gpu_profile;

static uint32_t last_step, skip_steps, pause_ms = 2200, fine, watch_seconds = 20;
uint32_t adreno_step;                   /* the one being performed */
uint32_t adreno_speed_bin;              /* which of the GPUs of this kind the fuses say this is (step 2) */
uint32_t adreno_newest_step;            /* the highest one asked for: the one that has not been seen to work */
char adreno_last_write[96] = "nothing written";
bool adreno_quiet;                      /* repeating accesses that have been announced and seen to work: say nothing */

/*
 * The kernel's log reaches the loader when a run is over, and a run that ends in a reset
 * without a word leaves none. The loader also reads a log of the kernel's from another core
 * while it runs (loader_return.c; bench keeps it with BENCH_FOLLOW): every line said here goes
 * there as well, before the next register is touched.
 */
int __printflike(1, 2)
adreno_say(const char *format, ...)
{
	va_list list;
	int length;

	va_start(list, format);
	length = hakios_vsay(true, format, list);
	va_end(list);
	return length;
}

/* ---- register access ------------------------------------------------------------------------------- */

#if defined(HAKIOS_MMIO_TEST)
/* (a test's model of the registers answers by words: a byte is taken out of the word it lies in) */
static uint32_t
rd8(vm_offset_t address)
{
	return hakios_test_rd(address & ~(vm_offset_t)3) >> 8 * (address & 3) & 0xff;
}
#else
static uint32_t __attribute__((noinline))
rd8(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldrb %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}
#endif

void
adreno_need(struct block *b)
{
	if (b->base == 0) {
		printf("adreno: %s is at %#x\n", b->name, b->phys);
		b->base = ml_io_map(b->phys, b->size);
	}
}

/* Time for the loader to note what has just been said, where it is not yet known to be harmless. */
void
adreno_hold(bool single_access)
{
	if (adreno_step == adreno_newest_step && pause_ms && (!single_access || fine)) {
		sleep_ms(pause_ms);
	}
}

/* What a step is about to do, in a line. */
void
adreno_announce(const char *what)
{
	printf("adreno: step %u: %s\n", adreno_step, what);
	adreno_hold(false);
}

/*
 * A register whose block has no clock does not answer: the load waits for ever and its core with it (on this SoC a
 * read of a display pipe the firmware left idle, its clock gated by the hardware itself: 202436-run.log, 204350-run.log),
 * while the other cores go on. So every read and write of get() and put() is watched from another core: one that has
 * not come back after WATCH_MS is said in the log ("THE BUS HUNG"), where the host's run sees it and has the loader --
 * which still answers from its own core -- restart the phone at once, not minutes later by the watchdog.
 */
#define WATCH_MS        300
static volatile uint64_t watch_since;          /* mach_absolute_time() an access began, 0: none under way */
static volatile uint32_t watch_phys;
static const char *volatile watch_name;
static thread_call_t watch_call;

static void
watch_again(void)
{
	uint64_t interval;

	nanoseconds_to_absolutetime((uint64_t)WATCH_MS / 2 * NSEC_PER_MSEC, &interval);
	thread_call_enter_delayed(watch_call, mach_absolute_time() + interval);
}

static void
watch_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	static uint32_t told_phys;
	const uint64_t since = watch_since, now = mach_absolute_time();
	uint64_t ns = 0;

	if (since != 0 && now > since) {
		absolutetime_to_nanoseconds(now - since, &ns);
		if (ns >= (uint64_t)WATCH_MS * NSEC_PER_MSEC && told_phys != watch_phys) {
			told_phys = watch_phys;
			printf("adreno: THE BUS HUNG: the access to %s at %#x has not come back in %llu ms (its block's clock is off?)\n",
			    watch_name != NULL ? watch_name : "?", watch_phys, ns / NSEC_PER_MSEC);
		}
	}
	watch_again();
}

/* an access to PHYS about to begin (NAME saying what), or (PHYS 0) the last one back; for the display driver too
 * (hakios_mmio_watch) */
static void watch(const char *name, uint32_t phys);
void hakios_mmio_watch(const char *name, uint32_t phys);
void
hakios_mmio_watch(const char *name, uint32_t phys)
{
	watch(name, phys);
}

static void
watch(const char *name, uint32_t phys)
{
	if (watch_call == NULL) {
		watch_call = thread_call_allocate_with_options(watch_tick, NULL, THREAD_CALL_PRIORITY_KERNEL, 0);
		if (watch_call != NULL) {
			watch_again();
		}
	}
	if (phys == 0) {
		watch_since = 0;
		return;
	}
	watch_name = name;
	watch_phys = phys;
	watch_since = mach_absolute_time();
}

uint32_t
adreno_get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	adreno_need(b);
	if (adreno_quiet) {
		watch(b->name, b->phys + offset);
		value = rd(b->base + offset);
		watch(NULL, 0);
		return value;
	}
	if (adreno_step == adreno_newest_step) {
		printf("adreno: %u: about to read %s %s at %#x\n", adreno_step, b->name, name, b->phys + offset);
		adreno_hold(true);
	}
	watch(b->name, b->phys + offset);
	value = rd(b->base + offset);
	watch(NULL, 0);
	printf("adreno: %u: %s %s (%#x) = %#x\n", adreno_step, b->name, name, b->phys + offset, value);
	return value;
}

void
adreno_put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	adreno_need(b);
	if (!adreno_quiet) {
		printf("adreno: %u: about to write %s %s at %#x: %#x\n", adreno_step, b->name, name, b->phys + offset, value);
		snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u wrote %#x to %s %s at %#x", adreno_step, value, b->name, name,
		    b->phys + offset);
		adreno_hold(true);
	}
	watch(b->name, b->phys + offset);
	wr(b->base + offset, value);
	watch(NULL, 0);
}

/* Set bits of a register unless they are set. Returns what the register holds afterwards. */
uint32_t
adreno_set(struct block *b, const char *name, uint32_t offset, uint32_t bits)
{
	uint32_t was = adreno_get(b, name, offset);

	if ((was & bits) == bits) {
		return was;
	}
	adreno_put(b, name, offset, was | bits);
	return adreno_get(b, name, offset);
}

/* Look at a register that has been read before until the masked bits have the value, for so many milliseconds. */
bool
adreno_wait_for(struct block *b, uint32_t offset, uint32_t mask, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if ((rd(b->base + offset) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	return (rd(b->base + offset) & mask) == value;
}

/* ---- step 1: the clocks from outside, and RPMh's names ------------------------------------------------ */

/*
 * dt: clock-controller@100000 (qcom,yupik-gcc). The GPU's clocks there, by the names the GPU's
 * nodes give them: gcc_gpu_memnoc_gfx and gcc_gpu_snoc_dvm_gfx (its two bus connections),
 * "axi_clk" = gcc_ddrss_gpu_axi (memory), gcc_gpu_cfg_ahb (the registers of its clock controller);
 * and the two taps of the 600 MHz PLL that its clock controller takes as inputs. None of them is
 * among that node's protected-clocks, the ones the hypervisor keeps to itself. Offsets:
 * gcc-sc7280.c. The touch screen driver uses this controller too.
 */
struct block adreno_gcc = { "gcc", 0, 0x80000 };                               /* soc: clocks { } gcc */
#define GCC_GPU_CFG_AHB_CBCR    0x71004
#define GCC_GPU_MEMNOC_GFX_CBCR 0x7100c
#define GCC_GPU_SNOC_DVM_GFX_CBCR 0x71018
#define GCC_DDRSS_GPU_AXI_CBCR  0x71154

/* dt: the reserved memory "qcom,cmd-db": the boot loader's list of what RPMh can switch (cmd-db.c);
 * where it is and how long, the SoC file's rpmh { } */
#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)

#include "cmd_db.h"


static const struct cmd_db_header *cmd_db;

/*
 * Where RPMh has a resource (0: nowhere) and, for a supply rail, the levels it knows: the GMU's
 * firmware is told the levels by their position in this list.
 */
uint32_t
adreno_rpmh_resource(const char *name, uint16_t *levels, unsigned *level_count)
{
	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);       /* memory, not registers */
	}
	return hakios_cmd_db_levels(cmd_db, CMD_DB_SIZE, name, levels, ARC_LEVELS_MAX, level_count);
}

bool
adreno_rpmh_bcm(const char *name, uint32_t *address, uint32_t *unit, uint16_t *width, uint8_t *vcd)
{
	const struct cmd_db_entry *entry;
	const uint8_t *aux;
	unsigned slave = 0, len = 0;

	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	entry = hakios_cmd_db_find(cmd_db, CMD_DB_SIZE, name, CMD_DB_BCM, &slave);
	if (entry == NULL) {
		entry = hakios_cmd_db_find(cmd_db, CMD_DB_SIZE, name, CMD_DB_ANY, &slave);
	}
	if (entry == NULL || entry->address == 0) {
		return false;
	}
	aux = hakios_cmd_db_data(cmd_db, CMD_DB_SIZE, slave, entry, &len);
	if (aux == NULL || len < 7u) {
		return false;
	}
	*address = entry->address;
	*unit = (uint32_t)aux[0] | ((uint32_t)aux[1] << 8) | ((uint32_t)aux[2] << 16) | ((uint32_t)aux[3] << 24);
	*width = (uint16_t)((uint16_t)aux[4] | ((uint16_t)aux[5] << 8));
	*vcd = aux[6];
	return true;
}

void
adreno_show_rpmh_resource(const char *name)
{
	uint16_t level[ARC_LEVELS_MAX];
	unsigned count = 0;
	uint32_t address = adreno_rpmh_resource(name, level, &count);
	char levels[256];
	int at = 0;

	if (address == 0) {
		printf("adreno: %u: RPMh has no \"%s\"\n", adreno_step, name);
		return;
	}
	levels[0] = 0;
	for (unsigned l = 0; l < count && at < (int)sizeof(levels) - 8; l++) {
		at += snprintf(levels + at, sizeof(levels) - (size_t)at, " %u", level[l]);
	}
	printf("adreno: %u: RPMh has \"%s\" at %#x; levels:%s\n", adreno_step, name, address, levels);
}

static bool
step_outside(void)
{
	adreno_announce("read the GPU's clocks in the global clock controller (registers the touch screen driver uses too)");
	adreno_get(&adreno_gcc, "pll votes", GCC_PLL_VOTE);
	if (is_gen8()) {
		return gen8_step_outside();
	}
	adreno_get(&adreno_gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR);
	adreno_get(&adreno_gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR);
	adreno_get(&adreno_gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR);
	adreno_get(&adreno_gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR);

	adreno_announce("look up the GPU's supply rails in the boot loader's list of RPMh resources (the command database)");
	adreno_show_rpmh_resource("gfx.lvl");          /* the 3D core's own rail (dt: VDD_GFX_LEVEL, PM8350C S7) */
	adreno_show_rpmh_resource("cx.lvl");           /* the rail of the CX half, shared with most of the SoC */
	adreno_show_rpmh_resource("mx.lvl");           /* memories */
	return true;
}

/* ---- step 2: the fuses ------------------------------------------------------------------------------- */

/*
 * dt: qfprom@780000 with gpu_speed_bin@1e9 (two bytes, 8 bits from bit 5) and gpu_gaming_bin@1f5
 * (bit 5). Linux has the same cell 0x4000 further on, in the error-corrected copy of the fuses
 * (sc7280.dtsi: efuse@784000), and that is the copy it reads under this hypervisor on sibling
 * boards; so that one first.
 */
struct block adreno_qfprom = { "qfprom", 0, 0x7000 };                   /* soc: adreno { } qfprom */
#define QFPROM_CORRECTED        0x4000
#define QFPROM_GPU_SPEED_BIN    (adreno_gpu_profile ? adreno_gpu_profile->speed_fuse : 0x1e9)
#define QFPROM_GPU_GAMING_BIN   (adreno_gpu_profile ? adreno_gpu_profile->gaming_fuse : 0x1f5)

static uint32_t
get8(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	adreno_need(b);
	if (adreno_step == adreno_newest_step) {
		printf("adreno: %u: about to read %s %s at %#x (a byte)\n", adreno_step, b->name, name, b->phys + offset);
		adreno_hold(true);
	}
	value = rd8(b->base + offset);
	printf("adreno: %u: %s %s (%#x) = %#x\n", adreno_step, b->name, name, b->phys + offset, value);
	return value;
}

static bool
step_fuses(void)
{
	uint32_t bin, gaming;

	if (is_gen8()) {
		return gen8_step_fuses();
	}

	adreno_announce("read the GPU's fuses in the error-corrected copy (0x784000), which Linux reads");
	bin = get8(&adreno_qfprom, "speed bin, low", QFPROM_CORRECTED + QFPROM_GPU_SPEED_BIN);
	bin |= get8(&adreno_qfprom, "speed bin, high", QFPROM_CORRECTED + QFPROM_GPU_SPEED_BIN + 1) << 8;
	bin = bin >> 5 & 0xff;
	adreno_speed_bin = bin;
	gaming = get8(&adreno_qfprom, "gaming bin", QFPROM_CORRECTED + QFPROM_GPU_GAMING_BIN) >> 5 & 1;
	/* dt: qcom,gpu-models: some speed bins are sold under another name (gpu { } alt-model, alt-bins: on the first phone 0xac and 0xbe as the 643) */
	printf("adreno: %u: speed bin %u: %s; gaming bin %u\n", adreno_step, bin,
	    adreno_gpu_profile == NULL ? "unknown" :
	    adreno_gpu_profile->alt_model != NULL && (bin == adreno_gpu_profile->alt_bins[0] || bin == adreno_gpu_profile->alt_bins[1]) ?
	    adreno_gpu_profile->alt_model : adreno_gpu_profile->model,
	    gaming);

	adreno_announce("read the same fuses where the phone's device tree has them (0x780000)");
	bin = get8(&adreno_qfprom, "raw speed bin, low", QFPROM_GPU_SPEED_BIN);
	bin |= get8(&adreno_qfprom, "raw speed bin, high", QFPROM_GPU_SPEED_BIN + 1) << 8;
	printf("adreno: %u: raw speed bin %u\n", adreno_step, bin >> 5 & 0xff);
	return true;
}

/* ---- step 3: the GPU's clock controller ----------------------------------------------------------------- */

/*
 * dt: clock-controller@3d90000 (qcom,yupik-gpucc), 0x9000 long; offsets: gpucc-sc7280.c. Its
 * registers answer only while gcc_gpu_cfg_ahb runs, which Linux turns on for good when it
 * starts (gcc-sc7280.c, the end of the probe function).
 */
struct block adreno_gpucc = { "gpucc", 0, 0x9000 };                     /* soc: adreno { } gpucc */
#define GPUCC_PLL0_MODE         0x0000          /* the 3D core's PLL: bit 31 locked, bit 0 output on; +4: times 19.2 MHz */
#define GPUCC_PLL1_MODE         0x0100          /* a 500 MHz PLL, an alternative source for the GMU's clock */
#define GPUCC_CXO_AON_CBCR      0x1004
#define GPUCC_GX_SW_RESET       0x1008          /* dt: gpu_gx_sw_reset */
#define GPUCC_GX_GDSCR          0x100c          /* dt: gpu_gx_gdsc, the 3D core's power switch: the GMU's to operate */
#define GPUCC_GX_GMU_CBCR       0x1064
#define GPUCC_CX_GDSCR          0x106c          /* dt: gpu_cx_gdsc */
#define GPUCC_AHB_CBCR          0x1078          /* gpu_cc_ahb_clk: the register bus inside the GPU block */
#define GPUCC_CX_GMU_CBCR       0x1098          /* gpu_cc_cx_gmu_clk: the GMU */
#define GPUCC_CXO_CBCR          0x109c          /* gpu_cc_cxo_clk: the crystal, for the GMU's timers */
#define GPUCC_GMU_RCGR          0x1120          /* gpu_cc_gmu_clk_src: +0 command, +4 source and divider */
#define GPUCC_CB_CBCR           0x1170          /* gpu_cc_cb_clk: Linux keeps it on always */
#define GPUCC_HUB_AON_CBCR      0x1178          /* gpu_cc_hub_aon_clk */
#define GPUCC_HUB_RCGR          0x117c          /* gpu_cc_hub_clk_src */
#define GPUCC_HUB_CX_INT_CBCR   0x1204          /* gpu_cc_hub_cx_int_clk */
#define GPUCC_CX_HW_CTRL        0x1540          /* dt: gpu_cx_hw_ctrl: bit 31 is where the vendor's driver sees CX come on */
#define GPUCC_GX_DOMAIN_MISC    0x158c          /* dt: gpu_gx_domain_addr */
#define GPUCC_SMMU_VOTE_CBCR    0x5000          /* gpu_cc_hlos1_vote_gpu_smmu_clk: our vote for the SMMU's clock */

static bool
step_gpucc(void)
{
	if (is_gen8()) {
		return gen8_step_gpucc();
	}
	adreno_announce("make sure the clock of the GPU clock controller's registers runs (gcc_gpu_cfg_ahb)");
	if ((adreno_set(&adreno_gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, CBCR_ENABLE) & CBCR_OFF) &&
	    !adreno_wait_for(&adreno_gcc, GCC_GPU_CFG_AHB_CBCR, CBCR_OFF, 0, 10)) {
		printf("adreno: %u: it stays off (%#x): the GPU's clock controller would not answer\n", adreno_step,
		    rd(adreno_gcc.base + GCC_GPU_CFG_AHB_CBCR));
		return false;
	}

	adreno_announce("read the GPU's clock controller as it is: the first access to the GPU's part of the SoC");
	adreno_get(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	adreno_get(&adreno_gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	adreno_get(&adreno_gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	adreno_get(&adreno_gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	adreno_get(&adreno_gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	adreno_get(&adreno_gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	adreno_get(&adreno_gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	adreno_get(&adreno_gpucc, "gmu_clk_src command", GPUCC_GMU_RCGR);
	adreno_get(&adreno_gpucc, "gmu_clk_src source", GPUCC_GMU_RCGR + 4);
	adreno_get(&adreno_gpucc, "hub_clk_src command", GPUCC_HUB_RCGR);
	adreno_get(&adreno_gpucc, "hub_clk_src source", GPUCC_HUB_RCGR + 4);
	adreno_get(&adreno_gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR);
	adreno_get(&adreno_gpucc, "gx_gmu", GPUCC_GX_GMU_CBCR);
	adreno_get(&adreno_gpucc, "ahb", GPUCC_AHB_CBCR);
	adreno_get(&adreno_gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR);
	adreno_get(&adreno_gpucc, "cxo", GPUCC_CXO_CBCR);
	adreno_get(&adreno_gpucc, "cb", GPUCC_CB_CBCR);
	adreno_get(&adreno_gpucc, "hub_aon", GPUCC_HUB_AON_CBCR);
	adreno_get(&adreno_gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR);
	adreno_get(&adreno_gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR);
	return true;
}

/* ---- step 4: CX power --------------------------------------------------------------------------------- */

/* Not to touch the GPU's clock controller without the clock of its registers: where step 3 has not been. */
bool
adreno_gpucc_answers(void)
{
	adreno_need(&adreno_gcc);
	adreno_need(&adreno_gpucc);
	if (is_gen8()) {
		uint32_t cfg = rd(adreno_gcc.base + G8_GCC_GPU_CFG_AHB_CBCR);
		uint32_t qmip = rd(adreno_gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR);

		if (!(cfg & CBCR_ENABLE) || ((cfg & CBCR_OFF) && !(cfg & CBCR_HWCG)) ||
		    !(qmip & CBCR_ENABLE) || ((qmip & CBCR_OFF) && !(qmip & CBCR_HWCG))) {
			printf("adreno: %u: SM8850 gpucc has no clock (gpu_cfg_ahb %#x, qmip_gpu_ahb %#x): step 3\n", adreno_step, cfg,
			    qmip);
			return false;
		}
		return true;
	}
	if (rd(adreno_gcc.base + GCC_GPU_CFG_AHB_CBCR) & CBCR_OFF) {
		printf("adreno: %u: the GPU clock controller's registers have no clock (gcc gpu_cfg_ahb %#x): step 3\n", adreno_step,
		    rd(adreno_gcc.base + GCC_GPU_CFG_AHB_CBCR));
		return false;
	}
	return true;
}

bool
adreno_cx_is_on(void)
{
	if (is_gen8()) {
		return ((rd(adreno_gpucc.base + G8_GPUCC_CX_GDSCR) | rd(adreno_gpucc.base + G8_GPUCC_CX_HW_CTRL)) & GDSC_POWER_ON) != 0;
	}
	return (rd(adreno_gpucc.base + GPUCC_CX_GDSCR) | rd(adreno_gpucc.base + GPUCC_CX_HW_CTRL)) & GDSC_POWER_ON;
}

static bool stale_stop(void);
bool adreno_cx_ours;                    /* step 4 switched CX on: gpu_block_stop() switches it off if a step failed */

/*
 * The switch hangs on the rail "cx.lvl", which is up for as long as the SoC runs at all; the
 * vendor's driver (gdsc-regulator.c) clears the collapse bit and waits for bit 31 of the register
 * the device tree calls hw-ctrl-addr, Linux for bit 31 of the control register itself.
 */
static bool
step_cx_power(void)
{
	uint32_t gdscr;
	const uint32_t cx_gdscr = is_gen8() ? G8_GPUCC_CX_GDSCR : GPUCC_CX_GDSCR;
	const uint32_t cx_hw_ctrl = is_gen8() ? G8_GPUCC_CX_HW_CTRL : GPUCC_CX_HW_CTRL;

	if (!adreno_gpucc_answers()) {
		return false;
	}
	adreno_announce("switch the CX half of the GPU block on (gpu_cx_gdsc): clear the collapse bit of its power switch");
	gdscr = adreno_get(&adreno_gpucc, "cx_gdscr", cx_gdscr);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", cx_hw_ctrl);
	if (adreno_cx_is_on()) {
		/*
		 * A kernel that kept the GPU for the system to use (adreno_keep) leaves it running when
		 * its run ends. What it left -- the GMU's processor, the 3D core's power, the GMU's
		 * votes in RPMh, the SMMU's contexts pointing into memory that is somebody else's now --
		 * is taken down as gpu_block_stop() would have, and the start is from nothing.
		 */
		printf("adreno: %u: CX is on already: an earlier kernel left the GPU block running; stopping it first\n", adreno_step);
		if (!stale_stop()) {
			printf("adreno: %u: stale GPU block could not be stopped safely; refusing to proceed\n", adreno_step);
			return false;
		}
		if (adreno_cx_is_on()) {
			printf("adreno: %u: CX stays on: going on with it as it is\n", adreno_step);
			return true;
		}
		gdscr = rd(adreno_gpucc.base + cx_gdscr);
	}
	if (gdscr & GDSC_HW_CONTROL) {
		printf("adreno: %u: the switch is under hardware control: not ours to operate\n", adreno_step);
		return false;
	}
	adreno_put(&adreno_gpucc, "cx_gdscr", cx_gdscr, gdscr & ~GDSC_SW_COLLAPSE);
	adreno_cx_ours = true;
	for (int i = 0; i < 500 && !adreno_cx_is_on(); i++) {
		sleep_us(100);
	}
	adreno_get(&adreno_gpucc, "cx_gdscr", cx_gdscr);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", cx_hw_ctrl);
	if (!adreno_cx_is_on()) {
		printf("adreno: %u: CX does not come on\n", adreno_step);
		return false;
	}
	printf("adreno: %u: CX is on\n", adreno_step);
	if (!is_gen8() && (rd(adreno_gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON)) {
		/*
		 * The 3D core kept its power while the rest of the block lost it: an ending that went
		 * wrong (a GMU that did not answer, before gpu_block_stop() switched the core off
		 * itself). Such a core is where it was, in the middle of things, and does not take the
		 * steps' commands (seen: step 21); switching it off from here has hung the whole phone
		 * (seen once). Left alone: no GPU until the phone has been restarted.
		 */
		printf("adreno: %u: THE 3D CORE HAS POWER ALREADY, left on by an earlier kernel: not usable until the phone is "
		    "restarted\n", adreno_step);
		return false;
	}
	return true;
}

/* ---- step 5: clocks ------------------------------------------------------------------------------------ */

/* Turn a clock on and see it run. Not every clock's status can be believed (halt_check in Linux): `must` says which. */
bool
adreno_clock_on(struct block *b, const char *name, uint32_t cbcr, bool must)
{
	if (!(adreno_set(b, name, cbcr, CBCR_ENABLE) & CBCR_OFF) || adreno_wait_for(b, cbcr, CBCR_OFF, 0, 10)) {
		return true;
	}
	printf("adreno: %u: %s %s stays off (%#x)%s\n", adreno_step, b->name, name, rd(b->base + cbcr),
	    must ? "" : "; its status bit is not one to rely on, going on");
	return !must;
}

bool
adreno_clock_source(const char *name, uint32_t rcgr, uint32_t source)
{
	uint32_t was = adreno_get(&adreno_gpucc, name, rcgr + 4);

	if ((was & RCG_SOURCE_MASK) == source) {
		return true;
	}
	adreno_put(&adreno_gpucc, name, rcgr + 4, (was & ~RCG_SOURCE_MASK) | source);
	adreno_put(&adreno_gpucc, name, rcgr, rd(adreno_gpucc.base + rcgr) | RCG_UPDATE);
	if (!adreno_wait_for(&adreno_gpucc, rcgr, RCG_UPDATE, 0, 10)) {
		printf("adreno: %u: %s does not take its new source (command %#x)\n", adreno_step, name, rd(adreno_gpucc.base + rcgr));
		return false;
	}
	adreno_get(&adreno_gpucc, name, rcgr + 4);
	return true;
}

static bool measure_clocks(void);

/*
 * What of the global clock controller step 5 turned on itself (it was off when the phone started): given back by
 * gpu_block_stop() once CX is off, so the memory interconnect is not kept from its low power after the run.
 */
struct adreno_gcc_ours adreno_gcc_ours;

/*
 * The clocks the device tree gives the GMU and the SMMU, at the rates both the vendor's driver
 * and Linux bring the GMU up with: 200 MHz for the GMU, 150 MHz for the "hub" (a6xx_gmu_resume).
 * Both come from the 300 MHz tap of the global 600 MHz PLL, which runs anyway: no PLL of the
 * GPU's own has to be started.
 */
static bool
step_clocks(void)
{
	if (!adreno_gpucc_answers()) {
		return false;
	}
	if (!adreno_cx_is_on()) {
		printf("adreno: %u: CX is off: step 4\n", adreno_step);
		return false;
	}
	if (is_gen8()) {
		return gen8_step_clocks();
	}
	adreno_announce("in the global clock controller: ask for the 300 MHz tap for the GPU; the GPU's bus and memory clocks on");
	adreno_gcc_ours.pll_vote = adreno_gcc_ours.pll_vote || !(rd(adreno_gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_DIV);
	adreno_gcc_ours.memnoc = adreno_gcc_ours.memnoc || !(rd(adreno_gcc.base + GCC_GPU_MEMNOC_GFX_CBCR) & CBCR_ENABLE);
	adreno_gcc_ours.snoc = adreno_gcc_ours.snoc || !(rd(adreno_gcc.base + GCC_GPU_SNOC_DVM_GFX_CBCR) & CBCR_ENABLE);
	adreno_gcc_ours.ddrss = adreno_gcc_ours.ddrss || !(rd(adreno_gcc.base + GCC_DDRSS_GPU_AXI_CBCR) & CBCR_ENABLE);
	adreno_set(&adreno_gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_DIV);
	if (!adreno_clock_on(&adreno_gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR, false) ||
	    !adreno_clock_on(&adreno_gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR, true) ||
	    !adreno_clock_on(&adreno_gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR, false)) {
		return false;
	}

	adreno_announce("in the GPU's clock controller: the GMU's clock to 200 MHz, the hub's to 150 MHz");
	if (!adreno_clock_source("gmu_clk_src", GPUCC_GMU_RCGR, RCG_GPLL0_DIV(3)) ||       /* 300 MHz / 1.5 */
	    !adreno_clock_source("hub_clk_src", GPUCC_HUB_RCGR, RCG_GPLL0_DIV(4))) {       /* 300 MHz / 2 */
		return false;
	}

	adreno_announce("in the GPU's clock controller: the clocks of the GMU and of the SMMU on");
	if (!adreno_clock_on(&adreno_gpucc, "cb", GPUCC_CB_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "cxo", GPUCC_CXO_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "ahb", GPUCC_AHB_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "hub_aon", GPUCC_HUB_AON_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR, false)) {
		return false;
	}
	return measure_clocks();
}

/*
 * Whether a clock runs is not always to be had from its control register: the one of the register
 * bus inside the GPU block, gpu_cc_ahb, reads 0 on this phone before and after its enable bit is
 * written (Linux, for which it has "no bit to check", writes the bit and waits 10 us). The SoC can
 * measure instead: a clock controller can put any of its clocks on a debug output, and the global
 * controller counts what it is given there against the crystal. The vendor's kernel shows the
 * result as "clk_measure"; registers, selections and procedure are its debugcc-yupik.c and
 * clk-debug.c (mainline Linux has no counterpart).
 */
#define GCC_DEBUG_MUX           0x62000         /* [9:0] which clock goes to the counter */
#define GCC_DEBUG_MUX_GPUCC     (adreno_gpu_profile ? adreno_gpu_profile->gcc_debug_gpucc : 0x146)
#define GCC_DEBUG_DIV           0x62004         /* [3:0] divider - 1; both controllers divide by 2 */
#define GCC_DEBUG_CBCR          0x62008
#define GCC_XO_DIV4_CBCR        0x6200c         /* the counter's time base: the crystal / 4, 4.8 MHz */
#define GCC_MEASURE_CTL         0x62038         /* [19:0] how many ticks of the time base to count for */
#define MEASURE_RUN             (1u << 20)
#define MEASURE_CLEAR           (1u << 21)
#define GCC_MEASURE_STATUS      0x6203c         /* [24:0] the count */
#define MEASURE_DONE            (1u << 25)
#define MEASURE_BRIEF           0x1000          /* ticks: a millisecond */
#define MEASURE_FULL            0x20000         /* 27 ms */
#define MEASURE_FAILED          0xffffffffu
#define GPUCC_DEBUG_DIV         0x10fc
#define GPUCC_DEBUG_CBCR        0x1100
#define GPUCC_DEBUG_MUX         0x1568          /* [7:0] which of the GPU's clocks */
#define GPUCC_DEBUG_CXO_AON     0x0b
#define GPUCC_DEBUG_GX_GFX3D    0x0d            /* the 3D core's own clock */
#define GPUCC_DEBUG_GX_GMU      0x11
#define GPUCC_DEBUG_AHB         0x12
#define GPUCC_DEBUG_CX_GMU      0x1a
#define GPUCC_DEBUG_CXO         0x1b
#define GPUCC_DEBUG_HUB_CX_INT  0x1c
#define GPUCC_DEBUG_CB          0x26
#define GPUCC_DEBUG_HUB_AON     0x27

/* Let the counter run for so many ticks of its time base; what it counted of the clock on its input. */
static uint32_t
count_clock(uint32_t ticks)
{
	uint32_t control = adreno_get(&adreno_gcc, "measure control", GCC_MEASURE_CTL) & ~(MEASURE_RUN | MEASURE_CLEAR | 0xfffffu);
	uint32_t status = 0;

	adreno_put(&adreno_gcc, "measure control", GCC_MEASURE_CTL, control | MEASURE_CLEAR);
	sleep_us(10);
	adreno_put(&adreno_gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	adreno_put(&adreno_gcc, "measure control", GCC_MEASURE_CTL, control | ticks | MEASURE_RUN);
	for (int i = 0; i < 2000 && !(status & MEASURE_DONE); i++) {
		sleep_us(100);
		status = rd(adreno_gcc.base + GCC_MEASURE_STATUS);
	}
	adreno_put(&adreno_gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	return status & MEASURE_DONE ? adreno_get(&adreno_gcc, "measure status", GCC_MEASURE_STATUS) & 0x1ffffff : MEASURE_FAILED;
}

/*
 * The rate in Hz of one of the GPU clock controller's clocks; 0 if it does not run, MEASURE_FAILED
 * if the counter does not finish. Everything that is changed for it is put back.
 */
static LCK_GRP_DECLARE(measure_lck_grp, "hakios-adreno-measure");
static LCK_MTX_DECLARE(measure_lock, &measure_lck_grp);   /* one user of the debug muxes at a time: bring-up, recovery, the thermal lines */

static uint32_t measure_locked(uint32_t select);

static uint32_t
measure(uint32_t select)
{
	uint32_t hz;

	lck_mtx_lock(&measure_lock);
	hz = measure_locked(select);
	lck_mtx_unlock(&measure_lock);
	return hz;
}

static uint32_t
measure_locked(uint32_t select)
{
	uint32_t gpu_mux = adreno_get(&adreno_gpucc, "debug mux", GPUCC_DEBUG_MUX), gpu_div = adreno_get(&adreno_gpucc, "debug divider", GPUCC_DEBUG_DIV);
	uint32_t gpu_cbcr = adreno_get(&adreno_gpucc, "debug output", GPUCC_DEBUG_CBCR), mux = adreno_get(&adreno_gcc, "debug mux", GCC_DEBUG_MUX);
	uint32_t div = adreno_get(&adreno_gcc, "debug divider", GCC_DEBUG_DIV), cbcr = adreno_get(&adreno_gcc, "debug input", GCC_DEBUG_CBCR);
	uint32_t base = adreno_get(&adreno_gcc, "crystal/4", GCC_XO_DIV4_CBCR), control = adreno_get(&adreno_gcc, "measure control", GCC_MEASURE_CTL);
	uint32_t brief, full;

	adreno_put(&adreno_gpucc, "debug mux", GPUCC_DEBUG_MUX, (gpu_mux & ~0xffu) | select);
	adreno_put(&adreno_gpucc, "debug divider", GPUCC_DEBUG_DIV, (gpu_div & ~0xfu) | 1);
	adreno_put(&adreno_gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr | CBCR_ENABLE);
	adreno_put(&adreno_gcc, "debug mux", GCC_DEBUG_MUX, (mux & ~0x3ffu) | GCC_DEBUG_MUX_GPUCC);
	adreno_put(&adreno_gcc, "debug divider", GCC_DEBUG_DIV, (div & ~0xfu) | 1);
	adreno_put(&adreno_gcc, "debug input", GCC_DEBUG_CBCR, cbcr | CBCR_ENABLE);
	adreno_put(&adreno_gcc, "crystal/4", GCC_XO_DIV4_CBCR, base | CBCR_ENABLE);
	/* a counter whose input stands still keeps its last count: the two counts differ only if the clock runs */
	brief = count_clock(MEASURE_BRIEF);
	full = brief == MEASURE_FAILED ? MEASURE_FAILED : count_clock(MEASURE_FULL);
	adreno_put(&adreno_gcc, "measure control", GCC_MEASURE_CTL, control);
	adreno_put(&adreno_gcc, "crystal/4", GCC_XO_DIV4_CBCR, base);
	adreno_put(&adreno_gcc, "debug input", GCC_DEBUG_CBCR, cbcr);
	adreno_put(&adreno_gcc, "debug divider", GCC_DEBUG_DIV, div);
	adreno_put(&adreno_gcc, "debug mux", GCC_DEBUG_MUX, mux);
	adreno_put(&adreno_gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr);
	adreno_put(&adreno_gpucc, "debug divider", GPUCC_DEBUG_DIV, gpu_div);
	adreno_put(&adreno_gpucc, "debug mux", GPUCC_DEBUG_MUX, gpu_mux);

	if (full == MEASURE_FAILED) {
		return MEASURE_FAILED;
	}
	if (full == brief) {
		return 0;
	}
	/* the vendor's formula; times 4 for the two dividers on the way to the counter */
	return (uint32_t)(((uint64_t)full * 10 + 15) * 4800000 / ((uint64_t)MEASURE_FULL * 10 + 35) * 4);
}

static uint32_t
measure_quietly(uint32_t select)
{
	uint32_t hz;

	adreno_quiet = true;
	hz = measure(select);
	adreno_quiet = false;
	return hz;
}

/*
 * Measure the clocks step 5 has turned on. The crystal's comes first and aloud: its rate is known,
 * so it shows whether the counter can be believed; one that is off (the 3D core's) comes last.
 */
static bool
measure_clocks(void)
{
	static const struct {
		const char *name;
		uint32_t select;
	} clocks[] = {
		{ "cx_gmu (200 MHz was asked for)", GPUCC_DEBUG_CX_GMU }, { "hub_cx_int (from 150 MHz)", GPUCC_DEBUG_HUB_CX_INT },
		{ "hub_aon", GPUCC_DEBUG_HUB_AON }, { "cb", GPUCC_DEBUG_CB }, { "cxo_aon", GPUCC_DEBUG_CXO_AON },
		{ "gx_gmu (should be off)", GPUCC_DEBUG_GX_GMU }, { "ahb, THE ONE IN QUESTION,", GPUCC_DEBUG_AHB },
	};
	uint32_t hz, ahb_hz = MEASURE_FAILED;

	adreno_announce("measure the GPU block's clocks with the SoC's frequency counter (the debug registers of gcc and of "
	    "gpucc)");
	hz = measure(GPUCC_DEBUG_CXO);
	if (hz == MEASURE_FAILED) {
		printf("adreno: %u: the counter did not finish: it cannot be used as it is set up here\n", adreno_step);
		return false;
	}
	printf("adreno: %u: measured: cxo runs at %u Hz (the crystal: 19200000)\n", adreno_step, hz);
	if (hz < 18600000 || hz > 19800000) {
		printf("adreno: %u: the counter does not show the crystal's rate: nothing it says can be used\n", adreno_step);
		return false;
	}
	for (unsigned i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		hz = measure_quietly(clocks[i].select);
		if (hz == MEASURE_FAILED) {
			printf("adreno: %u: measured: %s: the counter did not finish\n", adreno_step, clocks[i].name);
		} else {
			printf("adreno: %u: measured: %s runs at %u Hz\n", adreno_step, clocks[i].name, hz);
		}
		if (clocks[i].select == GPUCC_DEBUG_AHB) {
			ahb_hz = hz;
		}
	}
	if (ahb_hz != MEASURE_FAILED && ahb_hz >= 1000000) {
		printf("adreno: %u: THE REGISTER BUS OF THE GPU BLOCK HAS ITS CLOCK, whatever its control register says\n", adreno_step);
		return true;
	}
	/* for study: what else is there in the clock controller that could be its switch */
	printf("adreno: %u: the register bus of the GPU block has no clock; what is not 0 in gpucc 0x1000..0x15fc:\n", adreno_step);
	for (uint32_t offset = 0x1000; offset < 0x1600; offset += 16) {
		uint32_t row[4] = { rd(adreno_gpucc.base + offset), rd(adreno_gpucc.base + offset + 4), rd(adreno_gpucc.base + offset + 8),
			            rd(adreno_gpucc.base + offset + 12) };

		if (row[0] | row[1] | row[2] | row[3]) {
			printf("adreno: %u: gpucc %#x: %#x %#x %#x %#x\n", adreno_step, adreno_gpucc.phys + offset, row[0], row[1], row[2],
			    row[3]);
		}
	}
	return false;
}

/* A clock of the GPU block running: its control register says on, and the clock is not said to be off */
bool
adreno_gpucc_running(uint32_t cbcr)
{
	return (rd(adreno_gpucc.base + cbcr) & (CBCR_ENABLE | CBCR_OFF)) == CBCR_ENABLE;
}

/* A GPUCC branch enabled (and either running or hardware-clock-gated, as votable/HWCG branches report). */
bool
adreno_gpucc_cbcr_on(uint32_t cbcr)
{
	uint32_t v = rd(adreno_gpucc.base + cbcr);

	return (v & CBCR_ENABLE) != 0 && (!(v & CBCR_OFF) || (v & CBCR_HWCG));
}

/* SM8850 AON/AHB CBCRs (ahb 0x90bc, hub_aon 0x93ec, cxo_aon 0x9008) read back CBCR_ENABLE=0 even when unhalted (CBCR_OFF=0). */
bool
adreno_gpucc_unhalted(uint32_t cbcr)
{
	return (rd(adreno_gpucc.base + cbcr) & CBCR_OFF) == 0;
}

/*
 * What every later step stands on: CX powered, the GMU's clock running by its control register,
 * and the register bus's clock running by measurement (see above).
 */
static bool
cx_ready(void)
{
	uint32_t gmu_clock, ahb_hz;

	if (!adreno_gpucc_answers()) {
		return false;
	}
	if (is_gen8()) {
		uint32_t hub_cx = rd(adreno_gpucc.base + G8_GPUCC_HUB_CX_INT_CBCR);
		uint32_t hub_aon = rd(adreno_gpucc.base + G8_GPUCC_HUB_AON_CBCR);
		uint32_t ahb_clock = rd(adreno_gpucc.base + G8_GPUCC_AHB_CBCR);
		uint32_t smmu_vote = rd(adreno_gpucc.base + G8_GPUCC_SMMU_VOTE_CBCR);

		gmu_clock = rd(adreno_gpucc.base + G8_GPUCC_CX_GMU_CBCR);
		if (!adreno_cx_is_on() || !adreno_gpucc_running(G8_GPUCC_CX_GMU_CBCR) || !adreno_gpucc_running(G8_GPUCC_HUB_CX_INT_CBCR) ||
		    !adreno_gpucc_unhalted(G8_GPUCC_HUB_AON_CBCR) || !adreno_gpucc_unhalted(G8_GPUCC_AHB_CBCR) ||
		    !adreno_gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
			printf("adreno: %u: Gen8 needs CX on (%s), cx_gmu (%#x), hub_cx_int (%#x), hub_aon (%#x), ahb (%#x), smmu_vote (%#x): steps 4 and 5\n",
			    adreno_step, adreno_cx_is_on() ? "on" : "off", gmu_clock, hub_cx, hub_aon, ahb_clock, smmu_vote);
			return false;
		}
		return true;
	}
	gmu_clock = rd(adreno_gpucc.base + GPUCC_CX_GMU_CBCR);
	if (!adreno_cx_is_on() || (gmu_clock & (CBCR_ENABLE | CBCR_OFF)) != CBCR_ENABLE) {
		printf("adreno: %u: needs CX on (it is %s) and the GMU's clock running (cx_gmu %#x): steps 4 and 5\n", adreno_step,
		    adreno_cx_is_on() ? "on" : "off", gmu_clock);
		return false;
	}
	ahb_hz = measure_quietly(GPUCC_DEBUG_AHB);
	if (ahb_hz == MEASURE_FAILED) {
		printf("adreno: %u: the frequency counter did not finish (step 5 shows whether it works)\n", adreno_step);
	} else {
		printf("adreno: %u: the GPU block's register bus clock (ahb) measures %u Hz\n", adreno_step, ahb_hz);
	}
	if (ahb_hz == MEASURE_FAILED || ahb_hz < 1000000) {
		printf("adreno: %u: without that clock a register of the GPU block would not answer: not touching it\n", adreno_step);
		return false;
	}
	return true;
}

/* ---- step 6: the first words from the GPU block ------------------------------------------------------- */

/*
 * dt: qcom,gmu "kgsl_gmu_reg" at 0x3d6a000, 0x34000 long. Offsets in a6xx_gmu.xml are in words.
 */
struct block adreno_gmu = { "gmu", 0, 0x34000 };                        /* soc: adreno { } gmu */
#define GMU_WORD(n)             (4u * (n))
#define GMU_DTCM                GMU_WORD(0x1c00)        /* the processor's 16K of data memory (its code: 0x0c00) */
#define GMU_DTCM_VERSIONS       GMU_WORD(0x1c00 + 0xff8) /* five words where loaded firmware carries its versions */
#define GMU_CM3_SYSRESET        GMU_WORD(0x5000)        /* 1: the processor is held in reset */
#define GMU_CM3_BOOT_CONFIG     GMU_WORD(0x5001)
#define GMU_CM3_FW_INIT_RESULT  GMU_WORD(0x501c)        /* 0xbabeface once firmware has started */
#define GMU_CM3_CFG             GMU_WORD(0x502d)
#define GMU_ALWAYS_ON_COUNTER_L GMU_WORD(0x5088)        /* counts the 19.2 MHz crystal */
#define GMU_ALWAYS_ON_COUNTER_H GMU_WORD(0x5089)
#define GMU_SPTPRAC_PWR_CLK_STATUS GMU_WORD(0x50d0)     /* bit 6: the 3D core has no power, bit 7: no clock */
#define GMU_RPMH_POWER_STATE    GMU_WORD(0x50ec)
#define GMU_HFI_CTRL_STATUS     GMU_WORD(0x5180)
#define GMU_HFI_VERSION_INFO    GMU_WORD(0x5181)
#define GMU_GENERAL_7           GMU_WORD(0x51cc)
#define GMU_AO_HOST_INTERRUPT_STATUS GMU_WORD(0x9305)
#define GMU_RSCC_CONTROL_ACK    GMU_WORD(0x9308)
#define GMU_AO_GPU_CX_BUSY_STATUS GMU_WORD(0x930c)
#define GMU_AHB_FENCE_STATUS    GMU_WORD(0x9313)

/*
 * dt: qcom,kgsl-3d0 "kgsl_3d0_reg_memory" at 0x3d00000 is the 3D core, and without power (the GMU
 * gives it) not to be touched -- except its bus interface ("GBIF", words 0x3c00 on in a6xx.xml),
 * which is in the CX half: the vendor's driver writes GBIF_HALT before it starts the GMU.
 * "cx_misc" at 0x3d9e000 is a page of odds and ends in the CX half.
 */
struct block adreno_gbif = { "gbif", 0, 0x1000 };                       /* the 3D core's block + 4 * 0x3c00 */
struct block adreno_cx_misc = { "cx_misc", 0, 0x1000 };                 /* soc: adreno { } cx_misc */
#define CX_MISC_SYSTEM_CACHE_CNTL_0 (4 * 1)
#define CX_MISC_SYSTEM_CACHE_CNTL_1 (4 * 2)

static bool
step_first_words(void)
{
	uint64_t start, nanos;
	uint32_t before, hz;

	if (!cx_ready()) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_first_words();
	}
	adreno_announce("read registers of the GMU: the first words from the GPU block itself");
	adreno_get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	adreno_get(&adreno_gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG);
	adreno_get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	adreno_get(&adreno_gmu, "cm3_cfg", GMU_CM3_CFG);
	adreno_get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	adreno_get(&adreno_gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	adreno_get(&adreno_gmu, "general_7", GMU_GENERAL_7);
	adreno_get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	adreno_get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	adreno_get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	adreno_get(&adreno_gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
	adreno_get(&adreno_gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
	adreno_get(&adreno_gmu, "always_on_counter_h", GMU_ALWAYS_ON_COUNTER_H);
	adreno_get(&adreno_gmu, "always_on_counter_l", GMU_ALWAYS_ON_COUNTER_L);
	start = mach_absolute_time();
	before = rd(adreno_gmu.base + GMU_ALWAYS_ON_COUNTER_L);
	sleep_ms(10);
	hz = rd(adreno_gmu.base + GMU_ALWAYS_ON_COUNTER_L) - before;
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	hz = nanos ? (uint32_t)((uint64_t)hz * NSEC_PER_SEC / nanos) : 0;
	printf("adreno: %u: the GMU's counter counts at %u Hz: %s\n", adreno_step, hz, hz > 18000000 && hz < 20500000 ?
	    "the 19.2 MHz crystal: THE GPU BLOCK IS ALIVE" : "not the crystal's 19.2 MHz (firmware may start it): see the rest");
	for (uint32_t i = 0; i < 5; i++) {
		adreno_get(&adreno_gmu, "dtcm, where firmware has its versions", GMU_DTCM_VERSIONS + 4 * i);
	}

	adreno_announce("read the GPU's bus interface and the CX odds and ends");
	adreno_get(&adreno_gbif, "scache_cntl0", GBIF_SCACHE_CNTL0);
	adreno_get(&adreno_gbif, "halt", GBIF_HALT);
	adreno_get(&adreno_gbif, "halt_ack", GBIF_HALT_ACK);
	adreno_get(&adreno_cx_misc, "system_cache_cntl_0", CX_MISC_SYSTEM_CACHE_CNTL_0);
	adreno_get(&adreno_cx_misc, "system_cache_cntl_1", CX_MISC_SYSTEM_CACHE_CNTL_1);
	return true;
}

/* ---- step 7: the GMU's channel to RPMh ----------------------------------------------------------------- */

/*
 * dt: qcom,kgsl-3d0 "rscc" at 0x3de0000: the same kind of command slots through which this
 * kernel asks RPMh for the touch screen's supply, but the GMU's own; through them its firmware
 * raises the 3D core's rail. Offsets in words: a6xx_gmu.xml, domain A6XX_RSCC.
 */
struct block adreno_rscc = { "rscc", 0, 0x2000 };                       /* soc: adreno { } rscc */
#define RSCC_RSC_STATUS0_DRV0   (4 * 0x004)
#define RSCC_PDC_SLAVE_ID_DRV0  (4 * 0x00b)
#define RSCC_SEQ_BUSY_DRV0      (4 * 0x101)
#define RSCC_SEQ_MEM_0_DRV0     (4 * 0x180)
#define RSCC_TCS0_DRV0_STATUS   (4 * 0x346)
#define RSCC_ASLEEP             (1u << 16)      /* of rsc_status0: handed over to the always-on sequencer */
#define RSCC_DRV_CONFIG         0x00c
#define RSCC_SLOTS              0xd00           /* +0 interrupts enabled, +4 pending */
#define RSCC_SLOT_SIZE          0x2a0

/*
 * The channel's state and its four command slots (Linux's rpmh-rsc.c: slot n at 0xd00 + 0x2a0 n:
 * +0x10 commands whose completion is waited for, +0x14 control, +0x18 idle, +0x1c commands
 * enabled, then 20 bytes a command from +0x30: number, address, data, status).
 */
static void
rscc_show(void)
{
	adreno_get(&adreno_rscc, "drv config", RSCC_DRV_CONFIG);
	adreno_get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	adreno_get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	adreno_get(&adreno_rscc, "slots' interrupts enabled", RSCC_SLOTS);
	adreno_get(&adreno_rscc, "slots' interrupts pending", RSCC_SLOTS + 4);
	for (uint32_t slot = 0; slot < 4; slot++) {
		vm_offset_t at = adreno_rscc.base + RSCC_SLOTS + RSCC_SLOT_SIZE * slot;

		printf("adreno: %u: rscc slot %u: wait %#x, control %#x, idle %#x, enabled %#x; commands (number, address, data, "
		    "status):\n", adreno_step, slot, rd(at + 0x10), rd(at + 0x14), rd(at + 0x18), rd(at + 0x1c));
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", adreno_step,
		    rd(at + 0x30), rd(at + 0x34), rd(at + 0x38), rd(at + 0x3c), rd(at + 0x44), rd(at + 0x48), rd(at + 0x4c),
		    rd(at + 0x50), rd(at + 0x58), rd(at + 0x5c), rd(at + 0x60), rd(at + 0x64), rd(at + 0x6c), rd(at + 0x70),
		    rd(at + 0x74), rd(at + 0x78));
	}
}

static bool
step_rscc(void)
{
	if (!cx_ready()) {
		return false;
	}
	adreno_announce("read the GMU's RPMh channel");
	if (is_gen8()) {
		return gen8_step_rscc();
	}
	adreno_get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	adreno_get(&adreno_rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0);
	adreno_get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	adreno_get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
	adreno_get(&adreno_rscc, "tcs0_drv0_status", RSCC_TCS0_DRV0_STATUS);
	adreno_get(&adreno_gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
	return true;
}

/* ---- steps 8 and 9: the SMMU --------------------------------------------------------------------------- */

/*
 * dt: kgsl-smmu@3da0000 (qcom,qsmmu-v500: an Arm MMU-500), 0x20000 long, with "qcom,skip-init":
 * the vendor's driver leaves its stream table as it finds it. Its streams (dt: qcom,kgsl-iommu
 * and qcom,gmu, "iommus"): 0 the GPU, 1 its low-priority twin, 2 secure content, 5 the GMU.
 * The global registers here are the ones the hypervisor imitates; offsets: arm-smmu.h.
 */
struct block adreno_smmu = { "smmu", 0, 0x20000 };                      /* soc: adreno { } smmu */
#define SMMU_IDR7               0x03c

uint32_t adreno_smmu_page, adreno_smmu_pages, adreno_smmu_contexts, adreno_smmu_matches;

/* The layout of the SMMU's register space from its ID registers; false if it is not what the device tree says. */
bool
adreno_smmu_layout(void)
{
	uint32_t idr0, idr1;

	if (is_gen8() && (!adreno_gpucc_answers() || !adreno_cx_is_on() || !adreno_gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR))) {
		printf("adreno: %u: Gen8 SMMU vote clock or CX is off: refusing SMMU register reads\n", adreno_step);
		return false;
	}
	idr0 = adreno_get(&adreno_smmu, "idr0", SMMU_IDR0);
	idr1 = adreno_get(&adreno_smmu, "idr1", SMMU_IDR1);

	adreno_smmu_page = idr1 >> 31 ? 0x10000 : 0x1000;
	adreno_smmu_pages = 2u << (idr1 >> 28 & 7);
	adreno_smmu_contexts = idr1 & 0xff;
	adreno_smmu_matches = idr0 & 0xff;
	printf("adreno: %u: SMMU: %u stream match registers, %u contexts, %u pages of %#x before the contexts' own\n", adreno_step,
	    adreno_smmu_matches, adreno_smmu_contexts, adreno_smmu_pages, adreno_smmu_page);
	if (is_gen8()) {
		if (adreno_smmu_pages == 0 || adreno_smmu_page == 0 || (uint64_t)2u * adreno_smmu_pages * adreno_smmu_page > adreno_smmu.size) {
			printf("adreno: %u: that makes %#llx of registers, exceeding %#x: not reading further\n", adreno_step,
			    (unsigned long long)2u * adreno_smmu_pages * adreno_smmu_page, adreno_smmu.size);
			return false;
		}
		return true;
	}
	if (2 * adreno_smmu_pages * adreno_smmu_page != adreno_smmu.size) {
		printf("adreno: %u: that makes %#x of registers, the device tree says %#x: not reading further\n", adreno_step,
		    2 * adreno_smmu_pages * adreno_smmu_page, adreno_smmu.size);
		return false;
	}
	return true;
}

static bool
step_smmu(void)
{
	if (!cx_ready()) {
		return false;
	}
	adreno_announce("read the ID registers of the GPU's SMMU: global registers, which the hypervisor answers for");
	if (!adreno_smmu_layout()) {
		return false;
	}
	adreno_get(&adreno_smmu, "idr2", SMMU_IDR2);
	adreno_get(&adreno_smmu, "idr7", SMMU_IDR7);
	adreno_get(&adreno_smmu, "scr0", SMMU_SCR0);
	adreno_get(&adreno_smmu, "sgfsr", SMMU_SGFSR);

	adreno_announce("read the SMMU's stream table and the kinds of its contexts, as the boot loader and hypervisor left them");
	for (uint32_t i = 0; i < adreno_smmu_matches && i < 16; i++) {
		adreno_get(&adreno_smmu, "smr", SMMU_SMR(i));
		adreno_get(&adreno_smmu, "s2cr", SMMU_S2CR(i));
	}
	for (uint32_t i = 0; i < adreno_smmu_contexts && i < 16; i++) {
		adreno_get(&adreno_smmu, "cbar", adreno_smmu_page + SMMU_CBAR(i));
	}
	return true;
}

/*
 * Only context 0, the one both the vendor's driver and Linux give the GPU itself: of the others
 * at least one belongs to TrustZone (secure content), and not all can be expected to answer.
 */
static bool
step_smmu_context(void)
{
	uint32_t context;

	if (!cx_ready()) {
		return false;
	}
	adreno_announce("read translation context 0 of the SMMU: registers of the hardware itself, not the hypervisor's");
	if (!adreno_smmu_layout()) {
		return false;
	}
	context = adreno_smmu_pages * adreno_smmu_page;
	adreno_get(&adreno_smmu, "cb0 sctlr", context + SMMU_CB_SCTLR);
	adreno_get(&adreno_smmu, "cb0 ttbr0, low", context + SMMU_CB_TTBR0);
	adreno_get(&adreno_smmu, "cb0 ttbr0, high", context + SMMU_CB_TTBR0 + 4);
	adreno_get(&adreno_smmu, "cb0 tcr", context + SMMU_CB_TCR);
	adreno_get(&adreno_smmu, "cb0 fsr", context + SMMU_CB_FSR);
	return true;
}

/* ---- step 10: the GMU's memory -------------------------------------------------------------------------- */

/*
 * Firmware is loaded by writing it through these registers into the processor's memory while
 * the processor is held in reset (a6xx_gmu_fw_load). Two words of data memory go there and back,
 * and what was there is put back.
 */
static bool
step_gmu_memory(void)
{
	static const uint32_t pattern[2] = { 0x600d0001, 0x0a110002 };
	uint32_t was[2], back[2];

	if (!cx_ready()) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_gmu_memory();
	}
	adreno_announce("hold the GMU's processor in reset, write two words into its data memory (the GMU's block + 0x7000), read them back");
	if (adreno_get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT) == 0xbabeface) {
		printf("adreno: %u: firmware is running in the GMU: leaving its memory alone\n", adreno_step);
		return false;
	}
	adreno_put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	adreno_get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	for (int i = 0; i < 2; i++) {
		was[i] = adreno_get(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		adreno_put(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i, pattern[i]);
	}
	for (int i = 0; i < 2; i++) {
		back[i] = adreno_get(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		adreno_put(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i, was[i]);
	}
	printf("adreno: %u: the GMU's memory %s\n", adreno_step, back[0] == pattern[0] && back[1] == pattern[1] ?
	    "TAKES WHAT IS WRITTEN: its firmware can be loaded" : "does not hold what was written");
	return back[0] == pattern[0] && back[1] == pattern[1];
}

/* ---- memory the GPU block reaches ------------------------------------------------------------------- */

/*
 * Whatever in the GPU block reads or writes memory -- the GMU's processor, later the 3D core --
 * does it through the SMMU, which makes of the address it uses ("the GPU's address" below) a
 * physical one by walking page tables of ours, as a processor's MMU does: here always three
 * levels of 4K pages, 39 bits of address (dt: qcom,use-3-lvl-tables). The SMMU has seven such
 * translations ("contexts") and a table of which stream of requests -- 0 is the 3D core, 5 the
 * GMU (dt: iommus) -- goes through which. Formats and the order of programming: Linux
 * drivers/iommu/io-pgtable-arm.c and arm-smmu.c.
 */
static inline uint32_t
smmu_stream_mask(void)
{
	return is_gen8() ? 0u : SMMU_STREAM_MASK;
}

/* Push what this processor has written to a stretch of memory out of its cache, and forget it: the GPU block reads memory. */
void
adreno_to_memory(vm_offset_t start, vm_size_t size)
{
	hakios_cache_flush(start, start + size);
	hakios_barrier();
}

static inline void
space_init_lists(struct gpu_space *space)
{
	if (!space->lists_inited) {
		space->free_head = -1;
		space->retire_head = -1;
		space->lists_inited = true;
	}
}

uint64_t *
adreno_space_new_table(struct gpu_space *space)
{
	static vm_offset_t spare;
	static unsigned spare_left;
	uint64_t *table;

	space_init_lists(space);
	if (space->free_head >= 0) {
		int16_t idx = space->free_head;

		space->free_head = space->tables[idx].next_free;
		space->tables[idx].next_free = -1;
		space->tables[idx].live = 0;
		space->tables[idx].changed = true;
		return space->tables[idx].table;
	}
	if (space->table_count == SPACE_TABLES) {
		return NULL;
	}
	if (spare_left == 0) {
		if (kmem_alloc(kernel_map, &spare, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			return NULL;
		}
		spare_left = PAGE_SIZE / 4096;
	}
	table = (uint64_t *)(spare + PAGE_SIZE - 4096 * spare_left--);
	space->tables[space->table_count].phys = kvtophys((vm_offset_t)table);
	/*
	 * (zeroed in this processor's cache: memory under it holds whatever was there before. Once an entry leads here
	 * the SMMU reads that, so it goes out with the next commit even if nothing is ever written into it -- a mapping
	 * that fails at the level below leaves it so)
	 */
	space->tables[space->table_count].changed = true;
	space->tables[space->table_count].live = 0;
	space->tables[space->table_count].next_free = -1;
	space->tables[space->table_count++].table = table;
	return table;
}

static int32_t
space_find_table(const struct gpu_space *space, const uint64_t *table)
{
	if (space->table_count > 0 && space->last_changed < space->table_count &&
	    space->tables[space->last_changed].table == table) {
		return (int32_t)space->last_changed;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if (space->tables[i].table == table) {
			return (int32_t)i;
		}
	}
	return -1;
}

/* Reclaim retired L3 tables ONLY after SMMU TLBIASID + TLBSYNC has completed (or SMMU context is off). */
static void
space_reclaim_retired(struct gpu_space *space)
{
	space_init_lists(space);
	while (space->retire_head >= 0) {
		int16_t idx = space->retire_head;

		space->retire_head = space->tables[idx].next_free;
		bzero(space->tables[idx].table, 4096);
		adreno_to_memory((vm_offset_t)space->tables[idx].table, 4096);
		space->tables[idx].changed = false;
		space->tables[idx].live = 0;
		space->tables[idx].next_free = space->free_head;
		space->free_head = idx;
	}
}

/* The table an entry of a higher table leads to; made if the entry is empty. */
/* An entry of one of the tables has been written: that table is to go out to memory. */
static void
space_changed(struct gpu_space *space, const uint64_t *entry)
{
	if ((uintptr_t)entry - (uintptr_t)space->tables[space->last_changed].table < 4096) {
		space->tables[space->last_changed].changed = true;      /* page after page of one buffer */
		return;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if ((uintptr_t)entry - (uintptr_t)space->tables[i].table < 4096) {
			space->tables[i].changed = true;
			space->last_changed = i;
			return;
		}
	}
}

/* The SMMU reads the tables from memory, not from this processor's cache. */
static void
space_commit(struct gpu_space *space)
{
	for (uint32_t i = 0; i < space->table_count; i++) {
		if (space->tables[i].changed) {
			adreno_to_memory((vm_offset_t)space->tables[i].table, 4096);
			space->tables[i].changed = false;
		}
	}
}

static uint64_t *
space_next(struct gpu_space *space, uint64_t *entry, bool make)
{
	uint64_t *table;

	if (*entry & 1) {
		for (uint32_t i = 0; i < space->table_count; i++) {
			if (space->tables[i].phys == (*entry & PTE_ADDRESS)) {
				return space->tables[i].table;
			}
		}
		return NULL;
	}
	if (!make) {
		return NULL;
	}
	table = adreno_space_new_table(space);
	if (table != NULL) {
		*entry = kvtophys((vm_offset_t)table) | PTE_TABLE;
		space_changed(space, entry);
	}
	return table;
}

/* One 4K page; with phys and attributes 0, none there any more (an address without tables had none: none are made for it). */
static bool
space_map(struct gpu_space *space, uint64_t address, uint64_t phys, uint64_t attributes)
{
	bool unmap = phys == 0 && attributes == 0;
	uint64_t *level2, *level3, *l2_entry, *l3_pte;
	uint64_t old_pte, new_pte;
	int32_t l3_idx;

	if (address >> 39) {
		return false;
	}
	space_init_lists(space);
	if (space->root == NULL && (unmap || (space->root = adreno_space_new_table(space)) == NULL)) {
		return unmap;
	}
	level2 = space_next(space, &space->root[address >> 30 & 0x1ff], !unmap);
	if (level2 == NULL) {
		return unmap;
	}
	l2_entry = &level2[address >> 21 & 0x1ff];
	if (space->last_entry == l2_entry) {
		level3 = space->last_table;             /* page after page of one buffer: the same table */
	} else {
		level3 = space_next(space, l2_entry, !unmap);
		space->last_entry = l2_entry;
		space->last_table = level3;
	}
	if (level3 == NULL) {
		space->last_entry = NULL;
		return unmap;
	}
	l3_pte = &level3[address >> 12 & 0x1ff];
	old_pte = *l3_pte;
	new_pte = unmap ? 0 : phys | attributes | PTE_PAGE;
	*l3_pte = new_pte;
	space_changed(space, level3);
	l3_idx = space_find_table(space, level3);
	if (l3_idx >= 0) {
		if (old_pte == 0 && new_pte != 0) {
			space->tables[l3_idx].live++;
		} else if (old_pte != 0 && new_pte == 0) {
			if (space->tables[l3_idx].live > 0) {
				space->tables[l3_idx].live--;
			}
			if (space->tables[l3_idx].live == 0) {
				*l2_entry = 0;
				space_changed(space, l2_entry);
				if (space->last_entry == l2_entry || space->last_table == level3) {
					space->last_entry = NULL;
					space->last_table = NULL;
				}
				space->tables[l3_idx].next_free = space->retire_head;
				space->retire_head = (int16_t)l3_idx;
			}
		}
	}
	return true;
}

bool
adreno_block_new(struct gpu_space *space, struct gpu_block *block, uint64_t address, uint32_t size, uint64_t attributes)
{
	block->address = address;
	block->size = (size + 4095) & ~4095u;
	if (kmem_alloc(kernel_map, &block->memory, round_page(block->size), KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		block->memory = 0;
		block->size = 0;
		block->address = 0;
		return false;
	}
	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (!space_map(space, address + offset, kvtophys(block->memory + offset), attributes)) {
			for (uint32_t undo = 0; undo < offset; undo += 4096) {
				(void)space_map(space, address + undo, 0, 0);
			}
			space_commit(space);
			kmem_free(kernel_map, block->memory, round_page(block->size));
			block->memory = 0;
			block->size = 0;
			block->address = 0;
			return false;
		}
	}
	adreno_to_memory(block->memory, block->size);
	printf("adreno: %u: %s sees %#llx..%#llx in memory of ours (%#llx)\n", adreno_step, space->name, address,
	    address + block->size - 1, kvtophys(block->memory));
	return true;
}

void
adreno_block_free(struct gpu_space *space, struct gpu_block *block)
{
	if (block->memory == 0) {
		block->size = 0;
		block->address = 0;
		return;
	}
	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		(void)space_map(space, block->address + offset, 0, 0);
	}
	space_commit(space);
	kmem_free(kernel_map, block->memory, round_page(block->size));
	block->memory = 0;
	block->size = 0;
	block->address = 0;
}

/*
 * A second view of a block without this processor's cache in between, for memory that both
 * sides write a word at a time. Only blocks of one page of ours: those are in one piece.
 */
static vm_offset_t
block_uncached(const struct gpu_block *block)
{
	uint64_t phys = kvtophys(block->memory);

	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (kvtophys(block->memory + offset) != phys + offset) {
			return 0;
		}
	}
	return ml_io_map_wcomb(phys, block->size);
}

uint32_t
adreno_smmu_context(const struct gpu_space *space)
{
	return (adreno_smmu_pages + space->context) * adreno_smmu_page;
}

/* What a context has recorded of a request it could not serve. */
bool
adreno_space_faulted(const struct gpu_space *space)
{
	uint32_t context = adreno_smmu_context(space), status = rd(adreno_smmu.base + context + SMMU_CB_FSR);

	if ((status & SMMU_FSR_ALL) == 0) {             /* bits 10:9 only tell the format of the syndrome */
		return false;
	}
	printf("adreno: %u: THE SMMU REFUSED %s: status %#x, address %#llx, syndrome %#x\n", adreno_step, space->name, status,
	    (uint64_t)rd(adreno_smmu.base + context + SMMU_CB_FAR + 4) << 32 | rd(adreno_smmu.base + context + SMMU_CB_FAR),
	    rd(adreno_smmu.base + context + SMMU_CB_FSYNR0));
	return true;
}

/*
 * One more stream through a context that is on. A match is taken only as the device tree has
 * it, a stream and the mask 0x400: one entry for streams 0 and 1 (mask 0x401) reads back 0.
 */
bool
adreno_space_stream(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	const uint32_t smr = SMMU_SMR_VALID | (smmu_stream_mask() << 16) | stream;

	adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(match), space->context);
	adreno_put(&adreno_smmu, "smr", SMMU_SMR(match), smr);
	if (adreno_get(&adreno_smmu, "smr", SMMU_SMR(match)) != smr ||
	    (adreno_get(&adreno_smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", adreno_step,
		    stream, space->context);
		return false;
	}
	return true;
}

/* Give a context our tables and send a stream through it; `match` is the entry of the stream table to use. */
bool
adreno_space_on(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	uint32_t context = adreno_smmu_context(space);
	uint64_t root = space->tables[0].phys | (uint64_t)space->context << 48;        /* tagged with the context's number */
	const uint32_t smr = SMMU_SMR_VALID | (smmu_stream_mask() << 16) | stream;
	const uint32_t tcr2 = is_gen8() ? SMMU_TCR2_PA((rd(adreno_smmu.base + SMMU_IDR2) >> 4) & 7u) : SMMU_TCR2;

	for (uint32_t i = 0; i < space->table_count; i++) {
		adreno_to_memory((vm_offset_t)space->tables[i].table, 4096);
	}
	adreno_put(&adreno_smmu, "cb sctlr", context + SMMU_CB_SCTLR, 0);
	adreno_put(&adreno_smmu, "cba2r", adreno_smmu_page + SMMU_CBA2R(space->context), SMMU_CBA2R_64_BIT);
	adreno_put(&adreno_smmu, "cbar", adreno_smmu_page + SMMU_CBAR(space->context), SMMU_CBAR_STAGE_1);
	if (is_gen8()) {
		adreno_put(&adreno_smmu, "cb actlr", context + SMMU_CB_ACTLR, SMMU_ACTLR_QSMMU500_GPU);
	}
	adreno_put(&adreno_smmu, "cb tcr2", context + SMMU_CB_TCR2, tcr2);
	adreno_put(&adreno_smmu, "cb tcr", context + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	adreno_put(&adreno_smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0, (uint32_t)root);
	adreno_put(&adreno_smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4, (uint32_t)(root >> 32));
	adreno_put(&adreno_smmu, "cb ttbr1, low", context + SMMU_CB_TTBR1, 0);
	adreno_put(&adreno_smmu, "cb ttbr1, high", context + SMMU_CB_TTBR1 + 4, 0);
	adreno_put(&adreno_smmu, "cb mair0", context + SMMU_CB_MAIR0, SMMU_MAIR0);
	adreno_put(&adreno_smmu, "cb mair1", context + SMMU_CB_MAIR1, 0);
	adreno_put(&adreno_smmu, "cb fsr", context + SMMU_CB_FSR, SMMU_FSR_ALL);
	adreno_put(&adreno_smmu, "cb tlbiasid", context + SMMU_CB_TLBIASID, space->context);
	adreno_put(&adreno_smmu, "cb tlbsync", context + SMMU_CB_TLBSYNC, 1);
	if (!adreno_wait_for(&adreno_smmu, context + SMMU_CB_TLBSTATUS, 1, 0, 100)) {
		printf("adreno: %u: the SMMU does not finish forgetting old translations (%#x)\n", adreno_step,
		    rd(adreno_smmu.base + context + SMMU_CB_TLBSTATUS));
		return false;
	}
	adreno_put(&adreno_smmu, "cb sctlr", context + SMMU_CB_SCTLR, SMMU_SCTLR_ON | space->control);
	adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(match), space->context);
	adreno_put(&adreno_smmu, "smr", SMMU_SMR(match), smr);

	/* the global ones are the hypervisor's to grant: see what it made of them */
	if (adreno_get(&adreno_smmu, "smr", SMMU_SMR(match)) != smr ||
	    (adreno_get(&adreno_smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context ||
	    (adreno_get(&adreno_smmu, "cbar", adreno_smmu_page + SMMU_CBAR(space->context)) & 0x30000) != (SMMU_CBAR_STAGE_1 & 0x30000) ||
	    !(adreno_get(&adreno_smmu, "cb sctlr", context + SMMU_CB_SCTLR) & 1) ||
	    adreno_get(&adreno_smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0) != (uint32_t)root ||
	    adreno_get(&adreno_smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4) != (uint32_t)(root >> 32)) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", adreno_step,
		    stream, space->context);
		return false;
	}
	adreno_get(&adreno_smmu, "cb tcr", context + SMMU_CB_TCR);
	adreno_get(&adreno_smmu, "cba2r", adreno_smmu_page + SMMU_CBA2R(space->context));
	adreno_get(&adreno_smmu, "cb tcr2", context + SMMU_CB_TCR2);
	adreno_get(&adreno_smmu, "cb fsr", context + SMMU_CB_FSR);
	adreno_get(&adreno_smmu, "sgfsr", SMMU_SGFSR);
	return true;
}

/* A stream goes nowhere again, and its context translates nothing. */
void
adreno_space_off(struct gpu_space *space, uint32_t match)
{
	adreno_put(&adreno_smmu, "smr", SMMU_SMR(match), 0);
	adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
	adreno_put(&adreno_smmu, "cb sctlr", adreno_smmu_context(space) + SMMU_CB_SCTLR, 0);
}

/* ---- step 11: TrustZone -------------------------------------------------------------------------------- */

/*
 * The 3D core comes out of reset in "secure" mode, and on a phone only TrustZone lets it out: it
 * does when handed the vendor's signed zap shader to authenticate (a6xx_gpu.c: a6xx_hw_init;
 * qcom_scm.c: qcom_scm_pas_*; the GPU is image 13). Whether it will do that for this kernel
 * decides whether there can be a GPU at all. Questions that pass no memory show whether it
 * listens: the one Linux asks before anything else (is the call "is this call available"
 * available), whether the calls that authenticate an image are, and which images it says it
 * "supports". The last is asked of the GPU's and, for comparison, of images this phone is known
 * to start that way (dt: qcom,pas-id of the audio, modem and video firmware): no GPU driver asks
 * it, Linux's or the vendor's, so what the answer for the GPU means is not known beforehand.
 * A call is an SMC, which the hypervisor passes on; convention: qcom_scm-smc.c.
 */
int32_t
adreno_scm4(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t fourth, uint64_t *answer)
{
	int result;

	printf("adreno: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx, %#llx\n", adreno_step, what, function,
	    first, second, third, fourth);
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", adreno_step, function, first, second);
	adreno_hold(true);
	result = hakios_scm_call4(function, arguments, first, second, third, fourth, answer);
	if (result == SCM_GAVE_UP) {
		printf("adreno: %u: TrustZone keeps saying the call was interrupted\n", adreno_step);
		return -1;
	}
	printf("adreno: %u: TrustZone returns %d, answer %#llx\n", adreno_step, result, *answer);
	return result;
}

/* One call. What TrustZone returns: 0 or an error of its own, and a word of answer. */
int32_t
adreno_scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t *answer)
{
	int result;

	printf("adreno: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx\n", adreno_step, what, function, first,
	    second, third);
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", adreno_step, function, first, second);
	adreno_hold(true);
	result = hakios_scm_call(function, arguments, first, second, third, answer);
	if (result == SCM_GAVE_UP) {
		printf("adreno: %u: TrustZone keeps saying the call was interrupted\n", adreno_step);
		return -1;
	}
	printf("adreno: %u: TrustZone returns %d, answer %#llx\n", adreno_step, result, *answer);
	return result;
}

static bool
step_trustzone(void)
{
	static const struct {
		const char *name;
		uint32_t id;
	} images[] = { { "audio", 1 }, { "modem", 4 }, { "video", 9 }, { "GPU zap shader", PAS_GPU } };
	uint64_t answer = 0, how = SCM_FAST | SCM_64 | SCM_SIP;
	uint32_t fast[4] = { 0 }, slow[4] = { 0 };

	adreno_announce("ask TrustZone what Linux asks it first: is the call \"is this call available\" available");
	if (adreno_scm("whether it can be asked", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE, 0,
	    0, &answer) != 0 || answer != 1) {
		how = SCM_FAST | SCM_SIP;       /* the same with 32-bit arguments, Linux's second try */
		if (adreno_scm("the same, the 32-bit way", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE,
		    0, 0, &answer) != 0 || answer != 1) {
			printf("adreno: %u: TrustZone does not answer the way it answers Linux\n", adreno_step);
			return false;
		}
	}

	adreno_announce("ask TrustZone whether it has the calls that authenticate a firmware image");
	adreno_scm("for the call that takes an image's signature", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_INIT_IMAGE, 0, 0, &answer);
	adreno_scm("for the call that authenticates and starts an image", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_AUTH_AND_RESET, 0, 0, &answer);

	adreno_announce("ask TrustZone which images it \"supports\": three this phone starts through it, and the GPU's; each asked "
	    "both ways, at once and (as Linux does) as a call that may be preempted");
	for (unsigned i = 0; i < 4; i++) {
		answer = 0;
		fast[i] = adreno_scm(images[i].name, how | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0, 0, &answer) == 0 && answer;
		answer = 0;
		slow[i] = adreno_scm(images[i].name, (how & ~SCM_FAST) | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0,
		    0, &answer) == 0 && answer;
	}
	printf("adreno: %u: \"supported\", asked at once / as Linux asks: audio %u/%u, modem %u/%u, video %u/%u, GPU %u/%u\n",
	    adreno_step, fast[0], slow[0], fast[1], slow[1], fast[2], slow[2], fast[3], slow[3]);
	printf("adreno: %u: %s\n", adreno_step, fast[3] || slow[3] ? "TrustZone lists the GPU's zap shader" :
	    fast[0] || slow[0] || fast[1] || slow[1] || fast[2] || slow[2] ?
	    "TrustZone lists others but not the GPU's: step 12 will show whether that matters" :
	    "TrustZone lists none, not even those the phone starts: this question tells nothing here");
	return true;
}

/* ---- step 12: the zap shader's signature ----------------------------------------------------------------- */

/*
 * A file of the small image that travels with the kernel -- userland/build.sh puts what is in
 * fw-gpu/ into its directory fw/ -- found in the memory of the RAM disk itself: at this point of
 * the start that image is the root if there is no system image, and not mounted at all if there
 * is one (it is /dev/md1 then; see userland/src/stage0.c).
 */
static bool image_asked_quietly;        /* image_file() says nothing: is the file there at all */

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
const uint8_t *
adreno_image_file(const char *directory, const char *name, uint64_t *size)
{
	int disk = -1;
	const uint8_t *data = hakios_image_file(directory, name, size, &disk);  /* (board/image.c) */

	if (data != NULL) {
		if (!image_asked_quietly) {
			printf("adreno: %u: %s/%s: %llu bytes in the image of /dev/md%d\n", adreno_step, directory, name, *size, disk);
		}
		return data;
	}
	if (!image_asked_quietly) {
		printf("adreno: %u: no %s/%s in the small image: put the phone's /vendor/firmware/%s into fw-gpu/ and run "
		    "userland/build.sh\n", adreno_step, directory, name, name);
	}
	return NULL;
}

/*
 * The first of the three calls with which Linux has a zap shader loaded (mdt_loader.c:
 * qcom_mdt_pas_init, qcom_scm.c: qcom_scm_pas_init_image): TrustZone is given the image's header --
 * the ELF header and the block of hashes and certificates, which is all of the file a660_zap.mdt
 * -- and checks the signature. Nothing of the GPU is involved, so it can be asked now. The other
 * two (where the image will be, and "authenticate and start") need the 3D core powered.
 *
 * The header goes in memory of ours, page-aligned and in one piece. Qualcomm's note at that
 * call says that for these calls the hypervisor itself arranges TrustZone's access to the memory
 * ("creates SHM bridges on behalf of Linux"), and that TrustZone protects the memory while it
 * works: so it is not touched again here, and never freed.
 */
/* The zap shader's header in a page of ours, as TrustZone wants it; where that page is in physical memory. */
static bool
zap_header(uint64_t *phys)
{
	const uint8_t *header;
	vm_offset_t page = 0;
	uint64_t size = 0;
	uint32_t segments, hashes;

	if (is_gen8()) {
		header = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", "gen80200_zap.mbn", &size);
		if (header == NULL) {
			return false;
		}
		return gen8_zap_parse(header, size, phys, NULL, NULL);
	}

	header = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", "a660_zap.mdt", &size);
	if (header == NULL) {
		return false;
	}
	/* a 32-bit ELF: the count of segments at 44, the table of them at 52, 32 bytes each, the file size of one at +16 */
	if (size < 52 + 2 * 32 || size > PAGE_SIZE) {
		printf("adreno: %u: that is not such a header (%llu bytes)\n", adreno_step, size);
		return false;
	}
	segments = header[44] | header[45] << 8;
	if (memcmp(header, "\177ELF\1", 5) != 0 || segments < 2) {
		printf("adreno: %u: that is not such a header (%02x %02x %02x %02x, %u segments)\n", adreno_step, header[0], header[1],
		    header[2], header[3], segments);
		return false;
	}
	memcpy(&hashes, header + 52 + 32 + 16, sizeof(hashes));
	printf("adreno: %u: an ELF header of %u segments, %u bytes with its table, then %llu bytes; by the table, %u of hashes\n",
	    adreno_step, segments, 52 + 32 * segments, size - (52 + 32 * segments), hashes);
	if (52 + 32 * segments + (uint64_t)hashes != size) {
		printf("adreno: %u: the file is not the header followed by the hashes alone: not what TrustZone takes\n", adreno_step);
		return false;
	}
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("adreno: %u: no memory\n", adreno_step);
		return false;
	}
	memcpy((void *)page, header, size);
	adreno_to_memory(page, PAGE_SIZE);             /* TrustZone reads memory, not this processor's cache */
	*phys = kvtophys(page);
	return true;
}

static bool
step_zap_signature(void)
{
	uint64_t header = 0, answer = ~0ull;
	int32_t result;

	adreno_announce("find the zap shader's header, fw/a660_zap.mdt, in the small image that came with the kernel");
	if (!zap_header(&header)) {
		return false;
	}
	adreno_announce("hand the header to TrustZone to check its signature (image 13); a call that may be preempted, as Linux's is");
	result = adreno_scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer);
	if (result == 0 && answer == 0) {
		printf("adreno: %u: TRUSTZONE ACCEPTS THE ZAP SHADER'S SIGNATURE FROM THIS KERNEL\n", adreno_step);
		return true;
	}
	printf("adreno: %u: TrustZone does not take it: the call returns %d, its answer is %#llx\n", adreno_step, result, answer);
	return false;
}

/* ---- step 13: memory for the GMU ------------------------------------------------------------------------ */

/*
 * The GMU is a Cortex-M3 with 16K of code memory and 16K of data memory of its own (written
 * through registers, step 10); the rest of its firmware and everything it shares with us it
 * reaches through the SMMU, at addresses the firmware file names: a file of blocks, each "this
 * goes at address A" or, with no data, "I need N bytes at address A" (vendor's
 * adreno_a6xx_gmu.c: a6xx_gmu_parse_fw, a6xx_gmu_load_fw). Besides those, where the vendor's
 * driver puts them: 16K for the firmware's log and a page for the table and queues of the
 * message protocol ("HFI").
 */
#define GMU_LOG_ADDRESS         0x60002000u     /* after the two pages the firmware asks for at 0x60000000 */
#define GMU_LOG_SIZE            0x4000u
#define GMU_HFI_ADDRESS         0x60006000u

struct gpu_space adreno_gmu_space = { .name = "the GMU", .context = 1, .free_head = -1, .retire_head = -1, .lists_inited = true };
struct gpu_block adreno_gmu_blocks[12], adreno_gmu_log, adreno_gmu_hfi, adreno_gmu_vrb;
unsigned adreno_gmu_block_count;
const uint8_t *adreno_gmu_firmware;
uint64_t adreno_gmu_firmware_size;
bool adreno_gmu_space_is_on, adreno_gmu_runs, adreno_gmu_talks, adreno_core_is_on, adreno_rsc_awake, adreno_cx_off;

bool
adreno_in_tcm(uint32_t address)
{
	return address - GMU_ITCM_ADDRESS < GMU_TCM_SIZE || address - GMU_DTCM_ADDRESS < GMU_TCM_SIZE;
}

static bool
ranges_overlap(uint64_t a, uint64_t asz, uint64_t b, uint64_t bsz)
{
	return a < b + bsz && b < a + asz;
}

static bool
step_gmu_space(void)
{
	const char *fw_name = is_gen8() ? "gen80200_gmu.bin" : "a660_gmu.bin";

	if (!cx_ready()) {
		return false;
	}
	adreno_announce("find the GMU's firmware in the small image, and make the memory it asks for");
	adreno_gmu_firmware = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", fw_name, &adreno_gmu_firmware_size);
	if (adreno_gmu_firmware == NULL) {
		return false;
	}
	adreno_gmu_block_count = 0;
	for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= adreno_gmu_firmware_size;) {
		struct gmu_firmware_block block;

		memcpy(&block, adreno_gmu_firmware + at, sizeof(block));
		if ((uint64_t)block.size > adreno_gmu_firmware_size - at - sizeof(block)) {
			printf("adreno: %u: the file ends inside a block\n", adreno_step);
			return false;
		}
		at += sizeof(block) + block.size;
		if (block.size != 0 || (block.type != GMU_FIRMWARE_NEEDS && block.type != GMU_FIRMWARE_NEEDS_KEPT) ||
		    adreno_in_tcm(block.address)) {
			continue;
		}
		if (is_gen8()) {
			uint64_t aligned = ((uint64_t)block.value + 4095ull) & ~4095ull;

			if (block.value == 0 || block.value > 0x100000u || (block.address & 4095u) != 0 ||
			    (uint64_t)block.address + aligned > 0x100000000ull) {
				printf("adreno: %u: invalid Gen8 GMU prealloc %#x bytes at %#x\n", adreno_step, block.value, block.address);
				return false;
			}
			if (ranges_overlap(block.address, aligned, GMU_HFI_ADDRESS_GEN8, GMU_HFI_SIZE_GEN8) ||
			    ranges_overlap(block.address, aligned, GMU_LOG_ADDRESS_GEN8, GMU_LOG_SIZE_GEN8) ||
			    ranges_overlap(block.address, aligned, GMU_VRB_ADDRESS_GEN8, GMU_VRB_SIZE_GEN8)) {
				printf("adreno: %u: Gen8 GMU prealloc %#x+%#llx overlaps HFI/log/VRB\n", adreno_step, block.address, aligned);
				return false;
			}
			for (unsigned i = 0; i < adreno_gmu_block_count; i++) {
				if (ranges_overlap(block.address, aligned, adreno_gmu_blocks[i].address, adreno_gmu_blocks[i].size)) {
					printf("adreno: %u: Gen8 GMU prealloc %#x+%#llx overlaps block %u\n", adreno_step, block.address,
					    aligned, i);
					return false;
				}
			}
		}
		if (adreno_gmu_block_count == sizeof(adreno_gmu_blocks) / sizeof(adreno_gmu_blocks[0]) || (block.address & 4095) ||
		    block.value > 0x100000 || !adreno_block_new(&adreno_gmu_space, &adreno_gmu_blocks[adreno_gmu_block_count++], block.address, block.value,
		    adreno_pte_gmu())) {
			printf("adreno: %u: cannot make %#x bytes at %#x for the firmware\n", adreno_step, block.value, block.address);
			return false;
		}
	}
	if (is_gen8()) {
		if (!adreno_block_new(&adreno_gmu_space, &adreno_gmu_hfi, GMU_HFI_ADDRESS_GEN8, GMU_HFI_SIZE_GEN8, adreno_pte_gmu()) ||
		    !adreno_block_new(&adreno_gmu_space, &adreno_gmu_log, GMU_LOG_ADDRESS_GEN8, GMU_LOG_SIZE_GEN8, adreno_pte_gmu()) ||
		    !adreno_block_new(&adreno_gmu_space, &adreno_gmu_vrb, GMU_VRB_ADDRESS_GEN8, GMU_VRB_SIZE_GEN8, adreno_pte_gmu())) {
			return false;
		}
	} else {
		if (!adreno_block_new(&adreno_gmu_space, &adreno_gmu_log, GMU_LOG_ADDRESS, GMU_LOG_SIZE, PTE_GMU) ||
		    !adreno_block_new(&adreno_gmu_space, &adreno_gmu_hfi, GMU_HFI_ADDRESS, PAGE_SIZE, PTE_GMU)) {
			return false;
		}
	}

	adreno_announce("give the SMMU's context 1 these tables and send the GMU's requests (stream 5) through it: the first "
	    "writes to the SMMU, the global ones (cbar, cba2r, s2cr, smr) through the hypervisor");
	if (!adreno_smmu_layout()) {
		return false;
	}
	adreno_gmu_space_is_on = true;         /* whatever of it has been written by the time something fails is taken back */
	return adreno_space_on(&adreno_gmu_space, GMU_MATCH, GMU_STREAM);
}

/* ---- step 14: the GMU's firmware ----------------------------------------------------------------------- */

#define GMU_ITCM                GMU_WORD(0x0c00)

static bool
step_gmu_firmware(void)
{
	uint32_t wrong = 0;

	if (!cx_ready() || adreno_gmu_firmware == NULL) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_gmu_firmware();
	}
	adreno_announce("load the GMU's firmware: its first 16K of code and of data through the GMU's registers (its block "
	    "+ 0x3000 and + 0x7000), the rest into the memory just made");
	adreno_put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	for (int pass = 0; pass < 2; pass++) {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= adreno_gmu_firmware_size;) {
			struct gmu_firmware_block block;
			const uint8_t *data = adreno_gmu_firmware + at + sizeof(block);

			memcpy(&block, adreno_gmu_firmware + at, sizeof(block));
			at += sizeof(block) + block.size;
			if (block.size == 0) {
				continue;
			}
			/* the end is worked out in 64 bits: a block whose address and size wrap past 4 GB is not "inside the TCM" and is not written */
			if (adreno_in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
			    adreno_in_tcm(block.address + block.size - 1)) {
				uint32_t registers = block.address < GMU_DTCM_ADDRESS ? GMU_ITCM + block.address - GMU_ITCM_ADDRESS :
				    GMU_DTCM + block.address - GMU_DTCM_ADDRESS;

				for (uint32_t offset = 0; offset + 4 <= block.size; offset += 4) {
					uint32_t word;

					memcpy(&word, data + offset, sizeof(word));
					if (pass == 0) {
						wr(adreno_gmu.base + registers + offset, word);
					} else if (rd(adreno_gmu.base + registers + offset) != word) {
						wrong++;
					}
				}
				if (pass == 1) {
					printf("adreno: %u: %#x bytes at the GMU's %#x, through its registers\n", adreno_step, block.size,
					    block.address);
				}
				continue;
			}
			for (unsigned i = 0; pass == 0 && i <= adreno_gmu_block_count; i++) {
				if (i == adreno_gmu_block_count) {
					printf("adreno: %u: the firmware has %#x bytes for %#x, where it asked for no memory\n", adreno_step,
					    block.size, block.address);
					return false;
				}
				/* (64-bit sum: with 32 bits a block that wraps would pass and the copy would run past the block's memory) */
				if (block.address >= adreno_gmu_blocks[i].address &&
				    (uint64_t)block.address + block.size <= adreno_gmu_blocks[i].address + adreno_gmu_blocks[i].size) {
					memcpy((void *)(adreno_gmu_blocks[i].memory + (block.address - adreno_gmu_blocks[i].address)), data, block.size);
					adreno_to_memory(adreno_gmu_blocks[i].memory, adreno_gmu_blocks[i].size);
					printf("adreno: %u: %#x bytes at the GMU's %#x, in memory\n", adreno_step, block.size, block.address);
					break;
				}
			}
		}
	}
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u wrote the GMU's firmware into its code and data memory", adreno_step);
	if (wrong) {
		printf("adreno: %u: %u words of the GMU's own memory do not read back as written\n", adreno_step, wrong);
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE IS LOADED; its versions, read back from the GMU: core %#x, power %#x, HFI %#x\n",
	    adreno_step, rd(adreno_gmu.base + GMU_DTCM_VERSIONS), rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 8), rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 16));
	return true;
}

/* ---- step 15: start the GMU ---------------------------------------------------------------------------- */

#define GMU_ICACHE_CONFIG       GMU_WORD(0x4c00)
#define GMU_DCACHE_CONFIG       GMU_WORD(0x4c01)
#define GMU_SYS_BUS_CONFIG      GMU_WORD(0x4c0f)
#define GMU_PWR_COL_INTER_FRAME_CTRL GMU_WORD(0x50c0)
#define GMU_RPMH_CTRL           GMU_WORD(0x50e8)
#define GMU_RPMH_CTRL_ALL       0xf11           /* the RPMh interface, and every vote the firmware may cast */
#define GMU_CX_FAL_INTF         GMU_WORD(0x50f0)
#define GMU_CX_FALNEXT_INTF     GMU_WORD(0x50f1)
#define GMU_PWR_COL_CP_MSG      GMU_WORD(0x5100)        /* at start: where the log is, and its pages - 1 */
#define GMU_PWR_COL_CP_RESP     GMU_WORD(0x5101)        /* ... and how far it was written before */
#define GMU_HFI_SFR_ADDR        GMU_WORD(0x5182)        /* at start: which GPU this is */
#define GMU_HFI_QTBL_INFO       GMU_WORD(0x5184)
#define GMU_HFI_QTBL_ADDR       GMU_WORD(0x5185)
#define GMU_HFI_CTRL_INIT       GMU_WORD(0x5186)
#define GMU_GMU2HOST_INTR_CLR   GMU_WORD(0x5191)
#define GMU_GMU2HOST_INTR_INFO  GMU_WORD(0x5192)        /* bit 0: a message for us; bit 31: the 3D core is ours */
#define GMU_HOST2GMU_INTR_SET   GMU_WORD(0x5194)        /* bit 0: a message for the GMU; bit 30, 31: see step 17 */
#define GMU_RSCC_CONTROL_REQ    GMU_WORD(0x9307)
#define GMU_AO_AHB_FENCE_CTRL   GMU_WORD(0x9310)
#define GMU_AHB_FENCE_RANGE_0   GMU_WORD(0x9311)
#define GMU_CHIP                (adreno_gpu_profile ? adreno642_gmu_chip_id(adreno_gpu_profile->chip_id) : 0x06035000)
volatile struct hfi_table *adreno_hfi;  /* the uncached view */

/*
 * Everything the vendor's driver writes before it lets the processor go (a6xx_gmu_register_config,
 * a6xx_gmu_power_config), in its order; then out of reset (a6xx_gmu_device_start).
 */
static bool
step_gmu_start(void)
{
	static const uint8_t priority[HFI_QUEUES] = { 10, 10, 40 };
	const uint32_t hfi_addr = is_gen8() ? GMU_HFI_ADDRESS_GEN8 : GMU_HFI_ADDRESS;
	uint32_t result = 0;

	if (!cx_ready() || !adreno_gmu_space_is_on) {
		return false;
	}
	adreno_hfi = (volatile struct hfi_table *)block_uncached(&adreno_gmu_hfi);
	if (adreno_hfi == NULL) {
		printf("adreno: %u: the page for the messages is not in one piece\n", adreno_step);
		return false;
	}
	adreno_hfi->words = sizeof(struct hfi_table) / 4;
	adreno_hfi->first_queue = 6;
	adreno_hfi->queue_words = sizeof(struct hfi_queue) / 4;
	adreno_hfi->queues = adreno_hfi->active_queues = HFI_QUEUES;
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].start = hfi_addr + HFI_QUEUE_AT(i);
		adreno_hfi->queue[i].type = i | (uint32_t)priority[i] << 8;
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
		adreno_hfi->queue[i].status = 1;
	}
	hakios_barrier();

	if (is_gen8()) {
		return gen8_step_gmu_start();
	}
	adreno_announce("tell the GMU where things are, by its registers: the message table, the log, which GPU this is; its "
	    "caches and its use of RPMh; then let its processor out of reset");
	if (adreno_get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET) != 1) {
		printf("adreno: %u: the GMU's processor is not held in reset: not configuring it while it runs\n", adreno_step);
		return false;
	}
	/*
	 * Our own leaving (gpu_block_stop) hands the GMU's RPMh channel to the always-on sequencer, and
	 * until it is taken back nothing the GMU asks of RPMh gets there: the vendor's
	 * a6xx_rscc_wakeup_sequence, before the firmware starts.
	 */
	rscc_show();
	if (rd(adreno_rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP) {
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
		if (!adreno_wait_for(&adreno_gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100) || !adreno_wait_for(&adreno_rscc, RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not wake\n", adreno_step);
		}
		adreno_get(&adreno_gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
		adreno_get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		adreno_get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	}
	adreno_rsc_awake = true;
	adreno_put(&adreno_gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF, 1);
	adreno_put(&adreno_gmu, "cx_fal_intf", GMU_CX_FAL_INTF, 1);
	adreno_put(&adreno_gmu, "general_7", GMU_GENERAL_7, 1);
	adreno_put(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT, 0);
	adreno_put(&adreno_gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG, 2);
	adreno_put(&adreno_gmu, "hfi_qtbl_addr", GMU_HFI_QTBL_ADDR, GMU_HFI_ADDRESS);
	adreno_put(&adreno_gmu, "hfi_qtbl_info", GMU_HFI_QTBL_INFO, 1);
	adreno_put(&adreno_gmu, "ahb_fence_range_0", GMU_AHB_FENCE_RANGE_0, 1u << 31 | (0xa << 2) << 18 | 0x8a0);
	adreno_put(&adreno_gmu, "cm3_cfg", GMU_CM3_CFG, 0x4052);
	adreno_put(&adreno_gbif, "halt", GBIF_HALT, 0);
	adreno_put(&adreno_gmu, "pwr_col_cp_resp", GMU_PWR_COL_CP_RESP, 0);
	adreno_put(&adreno_gmu, "hfi_sfr_addr", GMU_HFI_SFR_ADDR, GMU_CHIP);
	adreno_put(&adreno_gmu, "pwr_col_cp_msg", GMU_PWR_COL_CP_MSG, GMU_LOG_ADDRESS | (GMU_LOG_SIZE / 4096 - 1));
	adreno_put(&adreno_gmu, "sys_bus_config", GMU_SYS_BUS_CONFIG, 1);
	adreno_put(&adreno_gmu, "icache_config", GMU_ICACHE_CONFIG, 1);
	adreno_put(&adreno_gmu, "dcache_config", GMU_DCACHE_CONFIG, 1);
	adreno_put(&adreno_gmu, "pwr_col_inter_frame_ctrl", GMU_PWR_COL_INTER_FRAME_CTRL, 0x9c40400);
	adreno_set(&adreno_gmu, "rpmh_ctrl", GMU_RPMH_CTRL, GMU_RPMH_CTRL_ALL);
	adreno_put(&adreno_gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, 0xffffffff);

	adreno_gmu_runs = true;
	adreno_put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 0);
	for (int i = 0; i < 5000 && (result & GMU_STARTED_MASK) != GMU_STARTED && !(result & GMU_FAILED); i++) {
		sleep_us(100);
		result = rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT);
	}
	adreno_get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	adreno_get(&adreno_gmu, "gmu2host_intr_info", GMU_GMU2HOST_INTR_INFO);
	adreno_get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	adreno_get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	if (adreno_space_faulted(&adreno_gmu_space) || (result & GMU_STARTED_MASK) != GMU_STARTED) {
		printf("adreno: %u: the GMU's firmware does not come up\n", adreno_step);
		adreno_gmu_post_mortem();
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE RUNS\n", adreno_step);
	return true;
}

/* ---- step 16: the GMU's way to RPMh, and its message queues ------------------------------------------------ */

/*
 * The GMU raises and drops the 3D core's supply by itself, through command slots of its own
 * (step 7) and a sequencer in the always-on part of the SoC, "PDC". On this SoC the always-on
 * processor programs the PDC; left to us are its two enabling registers and the GMU side's
 * little program (vendor's a6xx_load_pdc_ucode with pdc_in_aop, a6xx_load_rsc_ucode: after the
 * firmware has started and before the message queues are).
 */
static struct block pdc = { "pdc", 0, 0x10000 };        /* soc: adreno { } pdc (dt: qcom,gmu "kgsl_gmu_pdc_cfg") */
#define PDC_GPU_ENABLE          (4 * 0x1140)
#define PDC_GPU_SEQ_START_ADDR  (4 * 0x1148)
#define RSCC_PDC_SEQ_START_ADDR (4 * 0x008)
#define RSCC_PDC_MATCH_VALUE_LO (4 * 0x009)
#define RSCC_PDC_MATCH_VALUE_HI (4 * 0x00a)
#define RSCC_HIDDEN_TCS_CMD0_ADDR (4 * 0x00d)
#define RSCC_HIDDEN_TCS_CMD0_DATA (4 * 0x00e)
#define RSCC_OVERRIDE_START_ADDR (4 * 0x100)

static bool
step_gmu_queues(void)
{
	static const uint32_t program[5] = { 0xeaaae5a0, 0xe1a1ebab, 0xa2e0a581, 0xecac82e2, 0x0020edad };

	if (!cx_ready() || !adreno_gmu_runs) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_gmu_queues();
	}
	adreno_announce("enable the GPU's part of the always-on sequencer (pdc: a part of the SoC not "
	    "touched before)");
	adreno_get(&pdc, "gpu_enable", PDC_GPU_ENABLE);
	adreno_get(&pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR);
	adreno_put(&pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR, 0);
	adreno_put(&pdc, "gpu_enable", PDC_GPU_ENABLE, 0x80000001);
	adreno_get(&pdc, "gpu_enable", PDC_GPU_ENABLE);

	adreno_announce("give the GMU's RPMh channel its sleep and wake program (rscc), unless it has it");
	if (adreno_get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0) == program[0] &&
	    adreno_get(&adreno_rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4) == 0x80000021) {
		goto programmed;
	}
	adreno_put(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0, 1u << 24);
	adreno_put(&adreno_rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0, 1);
	adreno_put(&adreno_rscc, "hidden_tcs_cmd0_data", RSCC_HIDDEN_TCS_CMD0_DATA, 0);
	adreno_put(&adreno_rscc, "hidden_tcs_cmd0_addr", RSCC_HIDDEN_TCS_CMD0_ADDR, 0);
	adreno_put(&adreno_rscc, "hidden_tcs_cmd1_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 2, 0);
	adreno_put(&adreno_rscc, "hidden_tcs_cmd1_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 2, 0);
	adreno_put(&adreno_rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4, 0x80000021);    /* a650 and later */
	adreno_put(&adreno_rscc, "hidden_tcs_cmd2_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 4, 0);
	adreno_put(&adreno_rscc, "override_start_addr", RSCC_OVERRIDE_START_ADDR, 0);
	adreno_put(&adreno_rscc, "pdc_seq_start_addr", RSCC_PDC_SEQ_START_ADDR, 0x4520);
	adreno_put(&adreno_rscc, "pdc_match_value_lo", RSCC_PDC_MATCH_VALUE_LO, 0x4510);
	adreno_put(&adreno_rscc, "pdc_match_value_hi", RSCC_PDC_MATCH_VALUE_HI, 0x4514);
	for (unsigned i = 0; i < 5; i++) {
		adreno_put(&adreno_rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i, program[i]);
	}
	adreno_get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);

programmed:
	adreno_announce("ask the GMU to start its message queues");
	adreno_put(&adreno_gmu, "hfi_ctrl_init", GMU_HFI_CTRL_INIT, 1);
	if (!adreno_wait_for(&adreno_gmu, GMU_HFI_CTRL_STATUS, 1, 1, 500)) {
		adreno_get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
		adreno_get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
		adreno_space_faulted(&adreno_gmu_space);
		printf("adreno: %u: the GMU does not start its message queues\n", adreno_step);
		return false;
	}
	adreno_get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	adreno_get(&adreno_gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	adreno_gmu_talks = true;
	printf("adreno: %u: THE GMU'S MESSAGE QUEUES ARE UP\n", adreno_step);
	return !adreno_space_faulted(&adreno_gmu_space);
}

/* ---- step 17: talk to the GMU; the 3D core powered ---------------------------------------------------------- */

/*
 * A message is words: the first says which (bits 7:0), how many words (15:8), a request or an
 * answer (19:16), and a number (31:20) that the answer repeats in its second word; the third word
 * of an answer is the GMU's verdict, 0 for done. Vendor's adreno_a6xx_hfi.c, Linux a6xx_hfi.c.
 */
struct hfi_perf_table {
	uint32_t header, gpu_levels, gmu_levels;
	struct {
		uint32_t vote, acd, khz;
	} gpu[16];
	struct {
		uint32_t vote, khz;
	} gmu[4];
};
_Static_assert(HAKIOS_GPU_SPEEDS_A660 + 1 <= 16, "A660 HFI_PERF_TABLE holds 16 GPU entries (OFF + 15 speeds)");

uint32_t adreno_hfi_number;
static bool post_mortem_done;

/* Everything waiting in a queue of the GMU's; matches either seqnum (A660) or header masking bit 19 (Gen8). */
bool
adreno_hfi_receive_match_ex(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict,
    uint32_t *reply_out, uint32_t *reply_words_out)
{
	volatile struct hfi_queue *queue = &adreno_hfi->queue[which];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(which));
	bool answered = false;

	/*
	 * (at most as many messages as the queue holds: the write index is the GMU's, in memory it writes, and one that is not
	 * where a message ends -- of firmware that does not round to four words, or of a GMU that has gone wrong -- would
	 * never be reached)
	 */
	for (unsigned taken = 0; queue->read != queue->write; taken++) {
		uint32_t message[8] = { 0 }, at = queue->read % HFI_QUEUE_WORDS, words = data[at] >> 8 & 0xff;
		bool matched;

		if (taken >= HFI_QUEUE_WORDS / 4) {
			printf("adreno: %u: the GMU's queue %u does not end where it says (read %u, written %u): no more read of it\n",
			    adreno_step, which, queue->read, queue->write);
			break;
		}

		for (uint32_t i = 0; i < words; i++) {
			if (i < 8) {
				message[i] = data[at];
			}
			at = (at + 1) % HFI_QUEUE_WORDS;
		}
		queue->read = (at + 3) / 4 * 4 % HFI_QUEUE_WORDS;
		matched = (message[0] >> 16 & 0xf) == HFI_ANSWER && (match_hdr ?
		    ((message[1] & 0xfff7ffffu) == (sent_hdr & 0xfff7ffffu)) :
		    ((message[1] >> 20) == number));
		if (matched) {
			/* (fewer than three words hold no verdict: the 0 in its place would be ours, not the GMU's yes) */
			*verdict = words >= 3 ? message[2] : ~0u;
			if (reply_out != NULL) {
				memcpy(reply_out, message, sizeof(message));
			}
			if (reply_words_out != NULL) {
				*reply_words_out = words;
			}
			answered = true;
		} else {
			if ((message[0] & 0xff) == HFI_ERROR) {         /* vendor's adreno_a6xx_receive_err_req */
				/* (the GMU's bytes, not text of ours: what is not printable goes into the log as '?') */
				const uint8_t *bytes = (const uint8_t *)&message[2];
				char text[21];
				unsigned n;

				for (n = 0; n < sizeof(text) - 1 && bytes[n] != 0; n++) {
					text[n] = bytes[n] >= 0x20 && bytes[n] <= 0x7e ? (char)bytes[n] : '?';
				}
				text[n] = 0;
				printf("adreno: %u: THE GMU REPORTS AN ERROR: %u, %u, \"%s\"\n", adreno_step, message[1] >> 16,
				    message[1] & 0xffff, text);
			} else {
				printf("adreno: %u: the GMU says (queue %u, %u words): %#x %#x %#x %#x %#x %#x\n", adreno_step, which, words,
				    message[0], message[1], message[2], message[3], message[4], message[5]);
			}
		}
		if (words == 0) {
			break;
		}
	}
	return answered;
}

bool
adreno_hfi_receive_match(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict)
{
	return adreno_hfi_receive_match_ex(which, number, sent_hdr, match_hdr, verdict, NULL, NULL);
}

static bool
hfi_receive(unsigned which, uint32_t number, uint32_t *verdict)
{
	return adreno_hfi_receive_match(which, number, 0, false, verdict);
}

/* A word of the GMU's own data, by the GMU's address for it; only what lies in memory of ours. */
static uint32_t
gmu_data(uint32_t address)
{
	for (unsigned i = 0; i < adreno_gmu_block_count; i++) {
		if (address - (uint32_t)adreno_gmu_blocks[i].address < adreno_gmu_blocks[i].size - 3) {
			vm_offset_t at = adreno_gmu_blocks[i].memory + (address - (uint32_t)adreno_gmu_blocks[i].address);

			adreno_to_memory(at, 4);               /* what the GMU wrote, not what our cache remembers */
			return *(volatile uint32_t *)at;
		}
	}
	return 0xdeadbeef;
}

/*
 * What can be seen of a GMU that has stopped answering: the tail of its log (16 bytes an event:
 * which, the crystal's counter, two values; the firmware's function at 0x1a98; where it writes
 * next is in pwr_col_cp_resp), its record of what it was asked for and what it has (firmware
 * 1.8's data at 0x108454: +0x28 is what is in flight, +0x40.. what is in force), its RPMh
 * channel, and the 3D core's switch and PLLs, which only the GMU's firmware writes.
 */
#define GMU_STATE_ADDRESS       0x108454

void
adreno_gmu_post_mortem(void)
{
	if (is_gen8()) {
		printf("adreno: %u: Gen8 GMU post-mortem: init %#x, pwr_clk %#x, gmu2host %#x, ao_intr %#x, cx_busy %#x, "
		    "fence %#x, rscc0 %#x, rscc_busy %#x\n", adreno_step, g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W),
		    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W), g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W),
		    g8_gmu_rd(G8_GMU_AO_HOST_INTR_STATUS_W), g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W),
		    g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W), rd(adreno_rscc.base + G8_RSCC_STATUS0_DRV0),
		    rd(adreno_rscc.base + G8_RSCC_SEQ_BUSY_DRV0));
		return;
	}
	uint32_t next = rd(adreno_gmu.base + GMU_PWR_COL_CP_RESP) & 0xffff, entries = GMU_LOG_SIZE / 16;
	const volatile uint32_t *log = (const volatile uint32_t *)adreno_gmu_log.memory;

	adreno_to_memory(adreno_gmu_log.memory, GMU_LOG_SIZE);
	printf("adreno: %u: the GMU's log (event, time, two values), %u events in, the last 40:\n", adreno_step, next);
	for (uint32_t i = next > 40 ? next - 40 : 0; i < next && i + 4 <= entries; i += 4) {
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", adreno_step,
		    log[4 * i], log[4 * i + 1], log[4 * i + 2], log[4 * i + 3],
		    log[4 * i + 4], log[4 * i + 5], log[4 * i + 6], log[4 * i + 7],
		    log[4 * i + 8], log[4 * i + 9], log[4 * i + 10], log[4 * i + 11],
		    log[4 * i + 12], log[4 * i + 13], log[4 * i + 14], log[4 * i + 15]);
	}
	for (uint32_t i = 0; i < 24; i += 8) {
		printf("adreno: %u: the GMU's state +%#x: %x %x %x %x %x %x %x %x\n", adreno_step, 4 * i,
		    gmu_data(GMU_STATE_ADDRESS + 4 * i), gmu_data(GMU_STATE_ADDRESS + 4 * i + 4),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 8), gmu_data(GMU_STATE_ADDRESS + 4 * i + 12),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 16), gmu_data(GMU_STATE_ADDRESS + 4 * i + 20),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 24), gmu_data(GMU_STATE_ADDRESS + 4 * i + 28));
	}
	rscc_show();
	adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	adreno_get(&adreno_gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	adreno_get(&adreno_gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	adreno_get(&adreno_gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	adreno_get(&adreno_gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	adreno_get(&adreno_gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	adreno_get(&adreno_gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	adreno_get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	adreno_get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	adreno_get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	adreno_get(&adreno_gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
}

static LCK_GRP_DECLARE(adreno_hfi_lock_group, "hakios-adreno-hfi");
LCK_MTX_DECLARE(adreno_hfi_lock, &adreno_hfi_lock_group);
uint64_t adreno_gpu_total_ticks;
uint64_t adreno_gpu_last_submit_at;
uint32_t adreno_gpu_submit_seq;

/* Quiet runtime HFI send (used by Gen8 GPU DVFS governor after boot, serialized with adreno_hfi_lock). */
bool
adreno_hfi_send_quiet(uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue = &adreno_hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++adreno_hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	for (uint32_t i = 0; i < (words + 3) / 4 * 4; i++) {
		data[at] = i < words ? message[i] : 0xfafafafa;
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	hakios_barrier();
	g8_gmu_wr(G8_GMU_HOST2GMU_INTR_SET_W, 1);
	for (int i = 0; i < 2000 && !answered; i++) {
		sleep_us(50);
		waiting = g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W);
		if (waiting & 1) {
			g8_gmu_wr(G8_GMU_GMU2HOST_INTR_CLR_W, 1);
		}
		if ((waiting & 1) || adreno_hfi->queue[1].read != adreno_hfi->queue[1].write) {
			hakios_barrier();
			answered = adreno_hfi_receive_match(1, number, message[0], true, &verdict);
		}
		if (g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) & GMU_FAILED) {
			break;
		}
	}
	return answered && verdict == 0;
}

/* Send a message whose first word is yet to be made and wait for the GMU's verdict on it. */
bool
adreno_hfi_send(const char *what, uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue = &adreno_hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++adreno_hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	printf("adreno: %u: about to send the GMU %s: message %u, %u words, number %u\n", adreno_step, what, id, words, number);
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u sent the GMU message %u (%s)", adreno_step, id, what);
	adreno_hold(true);
	for (uint32_t i = 0; i < (words + 3) / 4 * 4; i++) {
		data[at] = i < words ? message[i] : 0xfafafafa;
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	hakios_barrier();
	if (is_gen8()) {
		g8_gmu_wr(G8_GMU_HOST2GMU_INTR_SET_W, 1);
	} else {
		wr(adreno_gmu.base + GMU_HOST2GMU_INTR_SET, 1);
	}
	for (int i = 0; i < 10000 && !answered; i++) {
		sleep_us(100);
		waiting = is_gen8() ? g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W) : rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO);
		if (is_gen8()) {
			if (waiting & 1) {
				g8_gmu_wr(G8_GMU_GMU2HOST_INTR_CLR_W, 1);
			}
			/* Gen8 masks MSGQ bit 0 in GMU2HOST_INTR_MASK (0xffff7ff9), so poll Q1 read/write directly too. */
			if ((waiting & 1) || adreno_hfi->queue[1].read != adreno_hfi->queue[1].write) {
				hakios_barrier();
				answered = adreno_hfi_receive_match(1, number, message[0], true, &verdict);
			}
		} else if (waiting & 1) {
			wr(adreno_gmu.base + GMU_GMU2HOST_INTR_CLR, 1);
			answered = hfi_receive(1, number, &verdict);
		}
		if ((is_gen8() ? g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) : rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT)) & GMU_FAILED) {
			break;
		}
	}
	hfi_receive(2, ~0u, &waiting);
	if (!answered || verdict != 0) {
		printf("adreno: %u: the GMU %s (%#x) to %s; fw_init_result %#x, gmu2host_intr_info %#x\n", adreno_step,
		    answered ? "says no" : "does not answer", verdict, what,
		    is_gen8() ? g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) : rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT),
		    is_gen8() ? g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W) : rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO));
		adreno_space_faulted(&adreno_gmu_space);
		if (!post_mortem_done) {
			post_mortem_done = true;
			adreno_gmu_post_mortem();
		}
		return false;
	}
	printf("adreno: %u: the GMU accepts %s\n", adreno_step, what);
	return true;
}

/*
 * A vote for a level of a supply: the level, its place in RPMh's list for the rail, and the place
 * of the level the memories' rail must have with it (vendor's setup_volt_dependency_tbl).
 */
static bool
rail_vote(uint32_t level, const uint16_t *rail, unsigned rail_levels, const uint16_t *mx, unsigned mx_levels, uint32_t *vote)
{
	unsigned at, with = 0;

	for (at = 0; at < rail_levels && rail[at] < level; at++) {
	}
	if (at == rail_levels || mx_levels == 0) {
		return false;
	}
	while (with + 1 < mx_levels && mx[with] < rail[at]) {
		with++;
	}
	*vote = (uint32_t)rail[at] << 16 | with << 8 | at;
	return true;
}

/* dt: kgsl_3d0_reg_memory: the 3D core's registers; a6xx.xml counts in words */
struct block adreno_gpu = { "gpu", 0, 0x40000 };                        /* soc: adreno { } gpu */
#define RBBM_INT_0_STATUS       GPU_WORD(0x0201)
#define RBBM_STATUS             GPU_WORD(0x0210)
#define RBBM_CLOCK_CNTL         GPU_WORD(0x00ae)
#define CP_RB_BASE              GPU_WORD(0x0800)
#define GMU_CORE_REQUEST        (1u << 30)      /* of host2gmu_intr_set: keep the 3D core up for us; bit 31: no more */
#define GMU_CORE_GRANTED        (1u << 31)      /* of gmu2host_intr_info */

uint32_t adreno_core_khz;               /* the 3D core's speed, as asked of the GMU */

/*
 * What the vendor's driver sends at this point (a6xx_hfi_start; Linux the same with fewer
 * levels): the table of speeds of the 3D core with the supply level each needs -- the phone's
 * three lowest (dt: qcom,gpu-pwrlevels: 315, 450, 550 MHz at "levels" 64, 128, 192) -- and of the
 * GMU itself; the table of bus bandwidth votes, of which Linux gets by with the one for "off"
 * (a6xx_hfi.c: adreno_7c3_build_bw_table); "start"; and the speed wanted now. Then the request
 * to keep the 3D core powered while we use it (a6xx_gmu_oob_set), and its registers can be read.
 */
static bool
step_core_power(void)
{
	const struct adreno_speed *speeds;
	static struct hfi_perf_table perf;
	static struct hfi_bw_table bw;
	uint32_t core_start[2] = { 0, 0 }, start[1] = { 0 }, vote[4] = { 0, 1, 3, HFI_NO_INDEX }, granted = 0, speed = 0;
	uint16_t gfx[ARC_LEVELS_MAX], cx[ARC_LEVELS_MAX], mx[ARC_LEVELS_MAX];
	unsigned gfx_levels, cx_levels, mx_levels;

	if (adreno_gpu_profile == NULL) {
		return false;           /* (the driver does not start without one: hakios_adreno_init) */
	}
	speeds = adreno_gpu_profile->speeds;

	if (!cx_ready() || !adreno_gmu_talks) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_core_power();
	}
	if (adreno_gpu_profile->speed_count > sizeof(perf.gpu) / sizeof(perf.gpu[0])) {
		printf("adreno: %u: A660 speed_count %u exceeds HFI_PERF_TABLE capacity (%zu)\n", adreno_step,
		    adreno_gpu_profile->speed_count, sizeof(perf.gpu) / sizeof(perf.gpu[0]));
		return false;
	}
	if (!adreno_rpmh_resource("gfx.lvl", gfx, &gfx_levels) || !adreno_rpmh_resource("cx.lvl", cx, &cx_levels) ||
	    !adreno_rpmh_resource("mx.lvl", mx, &mx_levels)) {
		printf("adreno: %u: RPMh's list lacks one of the rails\n", adreno_step);
		return false;
	}
	perf.gpu_levels = adreno_gpu_profile->speed_count;
	vote[2] = adreno_gpu_profile->default_speed;
	for (unsigned i = 0; i < perf.gpu_levels; i++) {
		perf.gpu[i].khz = speeds[i].khz;
		perf.gpu[i].acd = 0xffffffff;           /* no adaptive clocking */
		if (!rail_vote(speeds[i].level, gfx, gfx_levels, mx, mx_levels, &perf.gpu[i].vote)) {
			printf("adreno: %u: RPMh has no level %u for the 3D core's rail\n", adreno_step, speeds[i].level);
			return false;
		}
	}
	perf.gmu_levels = 2;
	perf.gmu[1].khz = 200000;
	if (!rail_vote(0, cx, cx_levels, mx, mx_levels, &perf.gmu[0].vote) ||
	    !rail_vote(48, cx, cx_levels, mx, mx_levels, &perf.gmu[1].vote)) {  /* "minimum SVS", the vendor's choice */
		return false;
	}
	printf("adreno: %u: votes: 3D core %#x %#x %#x %#x, GMU %#x %#x\n", adreno_step, perf.gpu[0].vote, perf.gpu[1].vote,
	    perf.gpu[2].vote, perf.gpu[3].vote, perf.gmu[0].vote, perf.gmu[1].vote);

	bw.levels = 1;
	bw.ddr_commands = 3;
	bw.ddr_wait = 7;
	bw.ddr_address[0] = adreno_rpmh_resource("SH0", NULL, NULL);
	bw.ddr_address[1] = adreno_rpmh_resource("MC0", NULL, NULL);
	bw.ddr_address[2] = adreno_rpmh_resource("ACV", NULL, NULL);
	bw.ddr_data[0][0] = bw.ddr_data[0][1] = bw.ddr_data[0][2] = 0x40000000;
	bw.cnoc_commands = 1;
	bw.cnoc_wait = 1;
	bw.cnoc_address[0] = adreno_rpmh_resource("CN0", NULL, NULL);
	bw.cnoc_data[0][0] = 0x40000000;
	bw.cnoc_data[1][0] = 0x60000001;
	printf("adreno: %u: RPMh's bus resources: SH0 %#x, MC0 %#x, ACV %#x, CN0 %#x (Linux has 0x50004, 0x50000, 0x50088, "
	    "0x5006c)\n", adreno_step, bw.ddr_address[0], bw.ddr_address[1], bw.ddr_address[2], bw.cnoc_address[0]);
	if (bw.ddr_address[0] == 0 || bw.ddr_address[1] == 0 || bw.ddr_address[2] == 0 || bw.cnoc_address[0] == 0) {
		return false;
	}

	if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 && speed < perf.gpu_levels) {
		vote[2] = speed;
	}
	adreno_core_khz = speeds[vote[2]].khz;
	printf("adreno: %u: the speed wanted: %u MHz\n", adreno_step, adreno_core_khz / 1000);
	adreno_announce("send the GMU its tables (speeds and supply levels, bus votes), \"start\", and the speed wanted; "
	    "from here on it casts votes in RPMh by itself");
	if (!adreno_hfi_send("the table of speeds", HFI_PERF_TABLE, &perf.header, sizeof(perf) / 4) ||
	    !adreno_hfi_send("the table of bus votes", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4) ||
	    !adreno_hfi_send("\"start the core firmware\"", HFI_CORE_FW_START, core_start, 2) ||
	    !adreno_hfi_send("the speed wanted", HFI_GX_BW_PERF_VOTE, vote, 4)) {
		return false;
	}

	adreno_announce("ask the GMU to power the 3D core and keep it powered");
	adreno_get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	adreno_put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, GMU_CORE_REQUEST);
	for (int i = 0; i < 5000 && !(granted & GMU_CORE_GRANTED); i++) {
		sleep_us(100);
		granted = rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO);
	}
	adreno_core_is_on = true;                      /* asked for, at least: to be given back */
	adreno_put(&adreno_gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, GMU_CORE_GRANTED);
	adreno_get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	adreno_get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	if (!(granted & GMU_CORE_GRANTED) || (rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS) & 0xc0) != 0) {
		printf("adreno: %u: the GMU does not power the 3D core (gmu2host_intr_info %#x, fw_init_result %#x)\n", adreno_step,
		    granted, rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT));
		adreno_space_faulted(&adreno_gmu_space);
		return false;
	}
	if (!adreno_hfi_send("\"start\"", HFI_START, start, 1)) {
		return false;
	}
	printf("adreno: %u: measured: the 3D core's clock runs at %u Hz (%u MHz was asked for), the GMU's in it at %u Hz\n", adreno_step,
	    measure_quietly(GPUCC_DEBUG_GX_GFX3D), adreno_core_khz / 1000, measure_quietly(GPUCC_DEBUG_GX_GMU));

	adreno_announce("read registers of the 3D core itself: the first time it has power");
	adreno_get(&adreno_gpu, "rbbm_status", RBBM_STATUS);
	adreno_get(&adreno_gpu, "rbbm_int_0_status", RBBM_INT_0_STATUS);
	adreno_get(&adreno_gpu, "rbbm_clock_cntl", RBBM_CLOCK_CNTL);
	adreno_get(&adreno_gpu, "cp_rb_base", CP_RB_BASE);
	printf("adreno: %u: THE 3D CORE HAS POWER AND ANSWERS\n", adreno_step);
	return !adreno_space_faulted(&adreno_gmu_space);
}

/* ---- step 18: the 3D core's memory and its microcode -------------------------------------------------------- */

/*
 * The 3D core takes its orders as words in a ring of memory, which a small processor inside it
 * ("SQE", with microcode of its own: a660_sqe.fw) reads up to where a register says we have
 * written. Like the GMU it reaches memory through the SMMU: stream 0, to which this gives
 * context 0, with tables of ours that hold the ring, the microcode and later what is drawn into.
 * What is written to the core's registers before its processor is started, and in what order,
 * is Linux's a6xx_gpu.c hw_init for this GPU, less what only matters once it draws (clock gating,
 * the protection of registers against user programs' commands, counters).
 */
#define GBIF_QSB_SIDE0          (4 * 0x03)      /* of the bus interface (step 6) */
#define RBBM_GBIF_CLIENT_QOS_CNTL GPU_WORD(0x0011)
#define RBBM_GBIF_HALT          GPU_WORD(0x0016)
#define RBBM_GBIF_HALT_ACK      GPU_WORD(0x0017)
#define RBBM_INTERFACE_HANG_INT_CNTL GPU_WORD(0x001f)
#define RBBM_PERFCTR_CNTL       GPU_WORD(0x0500)
#define RBBM_PERFCTR_GPU_BUSY_MASKED GPU_WORD(0x050b)
#define CP_RB_CNTL              GPU_WORD(0x0802)
#define CP_RB_RPTR              GPU_WORD(0x0806)
#define CP_RB_WPTR              GPU_WORD(0x0807)
#define CP_SQE_CNTL             GPU_WORD(0x0808)
#define CP_HW_FAULT             GPU_WORD(0x0821)
#define CP_INTERRUPT_STATUS     GPU_WORD(0x0823)
#define CP_PROTECT_STATUS       GPU_WORD(0x0824)
#define CP_SQE_INSTR_BASE       GPU_WORD(0x0830)
#define CP_CHICKEN_DBG          GPU_WORD(0x0841)
#define CP_ADDR_MODE_CNTL       GPU_WORD(0x0842)
#define CP_APRIV_CNTL           GPU_WORD(0x0844)
#define CP_ROQ_THRESHOLDS_1     GPU_WORD(0x08c1)
#define CP_ROQ_THRESHOLDS_2     GPU_WORD(0x08c2)
#define CP_MEM_POOL_SIZE        GPU_WORD(0x08c3)
#define CP_AHB_CNTL             GPU_WORD(0x098d)
#define CP_LPAC_PROG_FIFO_SIZE  GPU_WORD(0x0b34)
#define UCHE_WRITE_RANGE_MAX    GPU_WORD(0x0e05)
#define UCHE_WRITE_THRU_BASE    GPU_WORD(0x0e07)
#define UCHE_TRAP_BASE          GPU_WORD(0x0e09)
#define UCHE_CACHE_WAYS         GPU_WORD(0x0e17)
#define UCHE_FILTER_CNTL        GPU_WORD(0x0e18)
#define UCHE_CLIENT_PF          GPU_WORD(0x0e19)
#define RB_DBG_ECO_CNTL         GPU_WORD(0x8e04)
#define PC_DBG_ECO_CNTL         GPU_WORD(0x9e00)
#define RBBM_SECVID_TSB_TRUSTED_BASE GPU_WORD(0xf800)
#define RBBM_SECVID_TSB_TRUSTED_SIZE GPU_WORD(0xf802)
#define RBBM_SECVID_TSB_CNTL    GPU_WORD(0xf803)
#define RBBM_SECVID_TSB_ADDR_MODE_CNTL GPU_WORD(0xf810)
#define CP_RB_CNTL_VALUE        (12u | 2u << 8 | 1u << 27)      /* 2^12 pairs of words; do not copy the read position to memory */

/*
 * Linux (qcom_adreno_smmu_write_sctlr): after a fault the core's other requests are served, or it
 * hangs. And the core has a second stream, 1 (dt: gfx3d_lpac; Linux's sc7280.dtsi gives the GPU
 * both): once started, the microcode starts a second command processor ("LPAC"), which fetches
 * its own part of the microcode as that stream at once -- seen on the phone as a request for
 * 0x7e60 into the microcode, refused by an empty context given to stream 1 (adreno_stream1=2).
 * With nothing at all set up for stream 1 the phone resets without a word the moment the
 * command processor is started (adreno_stream1=0); a start with the microcode nowhere
 * (adreno_blind=1) does not get that far.
 */
#define SMMU_SCTLR_SERVE_AFTER_FAULT (1u << 8)
struct gpu_space adreno_core_space = {
	.name = "the 3D core", .context = 0, .control = SMMU_SCTLR_SERVE_AFTER_FAULT,
	.free_head = -1, .retire_head = -1, .lists_inited = true,
};
/* adreno_stream1=2: the second stream gets a context of its own with nothing in it, to see what it asks for */
struct gpu_space adreno_second_space = {
	.name = "the 3D core's second stream", .context = 2, .control = SMMU_SCTLR_SERVE_AFTER_FAULT,
	.free_head = -1, .retire_head = -1, .lists_inited = true,
};
bool adreno_second_space_is_on, adreno_second_stream_is_on;
struct gpu_block adreno_core_ring, adreno_core_ring1, adreno_core_sqe, adreno_core_scratch, adreno_core_pwrup;
static struct gpu_block core_target;
bool adreno_core_space_is_on, adreno_core_runs, adreno_zap_is_loaded;
uint32_t adreno_ring_at;                /* where the next word goes: the ring goes round */
uint32_t adreno_ring1_at;               /* ring 1 write pointer (when Gen8 2-ring preemption is active) */
uint32_t adreno_ring_sent;              /* up to where the core has been told to read */
struct gpu_block *adreno_ring_cur_block = &adreno_core_ring;
uint32_t *adreno_ring_cur_pos = &adreno_ring_at;

void
adreno_ring(uint32_t word)
{
	((uint32_t *)adreno_ring_cur_block->memory)[*adreno_ring_cur_pos] = word;
	*adreno_ring_cur_pos = (*adreno_ring_cur_pos + 1) % RING_WORDS;
}

/* The header of a command with so many words after it. */
void
adreno_ring_command(uint32_t command, uint32_t words)
{
	adreno_ring(7u << 28 | words | adreno_odd_parity(words) << 15 | command << 16 | adreno_odd_parity(command) << 23);
}

/* A register of the 3D core (by its word number) written by command, in the order of the other commands. */
void
adreno_ring_register(uint32_t number, uint32_t value)
{
	adreno_ring(4u << 28 | 1 | adreno_odd_parity(1) << 7 | number << 8 | adreno_odd_parity(number) << 27);
	adreno_ring(value);
}

/* What has been written to the ring since the last time: out to memory, and the core told how far to read. */
static bool
ring_send(void)
{
	if (adreno_ring_at >= adreno_ring_sent) {
		adreno_to_memory(adreno_core_ring.memory + 4 * adreno_ring_sent, 4 * (adreno_ring_at - adreno_ring_sent));
	} else {
		adreno_to_memory(adreno_core_ring.memory + 4 * adreno_ring_sent, 4 * (RING_WORDS - adreno_ring_sent));
		adreno_to_memory(adreno_core_ring.memory, 4 * adreno_ring_at);
	}
	if (is_gen8()) {
		if (!g8_fenced_write(G8_CP_RB_WPTR, adreno_ring_at, G8_AHB_FENCE_WRITEDROPPED0)) {
			return false;
		}
	} else {
		wr(adreno_gpu.base + CP_RB_WPTR, adreno_ring_at);
	}
	adreno_ring_sent = adreno_ring_at;
	return true;
}

/* Let the 3D core have what is in the ring, and wait until it has taken all of it and rests. */
bool
adreno_ring_run(const char *what)
{
	uint32_t taken = ~0u, status = ~0u;
	const uint32_t rptr_reg = is_gen8() ? GPU_WORD(G8_CP_RB_RPTR) : CP_RB_RPTR;
	const uint32_t rbbm_reg = is_gen8() ? GPU_WORD(G8_RBBM_STATUS) : RBBM_STATUS;

	printf("adreno: %u: about to have the 3D core %s: the ring up to word %u\n", adreno_step, what, adreno_ring_at);
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u had the 3D core %s", adreno_step, what);
	adreno_hold(true);
	if (!ring_send()) {
		printf("adreno: %u: Gen8 WPTR fenced write failed while starting %s (ring %u -> %u)\n", adreno_step, what, adreno_ring_sent,
		    adreno_ring_at);
		adreno_ring_at = adreno_ring_sent;
		return false;
	}
	for (int i = 0; i < 20000 && (taken != adreno_ring_at || (status & ~1u)); i++) {
		sleep_us(100);
		taken = rd(adreno_gpu.base + rptr_reg);
		status = rd(adreno_gpu.base + rbbm_reg);
	}
	if (is_gen8()) {
		uint32_t fault, protect;

		g8_aperture(0, 1);
		fault = rd(adreno_gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
		protect = rd(adreno_gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
		g8_aperture_default();
		if (taken == adreno_ring_at && !(status & ~1u) && fault == 0 && !adreno_space_faulted(&adreno_core_space)) {
			printf("adreno: %u: Gen8 3D core done (rptr %u, status %#x)\n", adreno_step, taken, status);
			return true;
		}
		printf("adreno: %u: Gen8 3D core stalled: rptr %u/%u, status %#x, rbbm_int %#x, cp_fault %#x, cp_protect %#x\n",
		    adreno_step, taken, adreno_ring_at, status, rd(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)), fault, protect);
		adreno_space_faulted(&adreno_core_space);
		return false;
	}
	if (taken == adreno_ring_at && !(status & ~1u) && rd(adreno_gpu.base + CP_HW_FAULT) == 0 && !adreno_space_faulted(&adreno_core_space)) {
		printf("adreno: %u: the 3D core has done it (ring read up to %u, status %#x)\n", adreno_step, taken, status);
		return true;
	}
	printf("adreno: %u: the 3D core does not get through: ring read up to %u of %u, status %#x, interrupts %#x, "
	    "command processor: fault %#x, interrupts %#x, protection %#x\n", adreno_step, taken, adreno_ring_at, status,
	    rd(adreno_gpu.base + RBBM_INT_0_STATUS), rd(adreno_gpu.base + CP_HW_FAULT), rd(adreno_gpu.base + CP_INTERRUPT_STATUS),
	    rd(adreno_gpu.base + CP_PROTECT_STATUS));
	adreno_space_faulted(&adreno_core_space);
	return false;
}

void
adreno_put64(struct block *b, const char *name, uint32_t offset, uint64_t value)
{
	adreno_put(b, name, offset, (uint32_t)value);
	adreno_put(b, name, offset + 4, (uint32_t)(value >> 32));
}

static bool
step_core_space(void)
{
	const uint8_t *microcode;
	uint64_t size = 0;
	uint32_t stream1 = 1, private = 0;
	uint64_t kernels;

	if (!cx_ready() || !adreno_core_is_on) {
		return false;
	}
	PE_parse_boot_argn("adreno_stream1", &stream1, sizeof(stream1));
	/*
	 * gpu_private=1: the ring and the page of fences for the core's privileged accesses alone, as Linux maps them
	 * (MSM_BO_MAP_PRIV): CP_APRIV_CNTL makes the ring's own fetches and writes privileged, and a program's command buffer,
	 * run unprivileged, then cannot write into the ring or forge a fence. Off by default until a phone has run with it.
	 */
	PE_parse_boot_argn("gpu_private", &private, sizeof(private));
	kernels = private ? adreno_pte_gmu() : adreno_pte_core();
	if (private) {
		printf("adreno: gpu_private=1: the ring and the fences are the core's privileged accesses' alone\n");
	}
	if (is_gen8()) {
		return gen8_step_core_space(stream1, kernels);
	}
	adreno_announce("make the 3D core's memory: its ring, its microcode (fw/a660_sqe.fw), a page to try writing to");
	microcode = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", "a660_sqe.fw", &size);
	if (microcode == NULL || size < 8 || size > 0x40000 ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, kernels) ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_sqe, CORE_SQE_ADDRESS, (uint32_t)size - 4, PTE_CORE | PTE_READ_ONLY) ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_scratch, CORE_SCRATCH_ADDRESS, 4096, kernels)) {
		return false;
	}
	memcpy((void *)adreno_core_sqe.memory, microcode + 4, size - 4);       /* the file's first word is not microcode */
	adreno_to_memory(adreno_core_sqe.memory, adreno_core_sqe.size);

	adreno_announce("give the SMMU's context 0 these tables and send the 3D core's requests (stream 0) through it");
	adreno_core_space_is_on = true;
	if (!adreno_space_on(&adreno_core_space, CORE_MATCH, CORE_STREAM)) {
		return false;
	}
	if (stream1 == 2) {
		if ((adreno_second_space.root = adreno_space_new_table(&adreno_second_space)) == NULL) {
			return false;
		}
		adreno_second_space_is_on = true;
		if (!adreno_space_on(&adreno_second_space, SECOND_MATCH, 1)) {
			return false;
		}
	} else if (stream1 == 1) {
		adreno_second_stream_is_on = true;
		if (!adreno_space_stream(&adreno_core_space, SECOND_MATCH, 1)) {
			return false;
		}
	}
	adreno_get(&adreno_gpu, "rbbm_status", RBBM_STATUS);
	return !adreno_space_faulted(&adreno_core_space);
}

/* ---- step 19: the zap shader, loaded -------------------------------------------------------------------- */

/*
 * The rest of what Linux does with the zap shader (mdt_loader.c: qcom_mdt_pas_init,
 * qcom_mdt_load; adreno_gpu.c: zap_shader_load_mdt): after the header (step 12), TrustZone is
 * told where the image will be -- the two pages the device tree reserves for it
 * (reserved-memory gpu_micro_code@8b71a000, the zap-shader node's memory-region) --, the image's
 * one segment (the file a660_zap.b02, relocatable: at the start of that memory) is put there,
 * and TrustZone is asked to authenticate it and run it. The vendor's driver does this before it
 * starts the 3D core's command processor (a6xx_rb_start: a6xx_microcode_load), Linux after;
 * this phone's own order is kept. Once that is done the memory is TrustZone's, and nothing
 * here can see whether it is so; to write there again would be the end of the run. Our kernels
 * come and go without the phone restarting, so a kernel leaves no zap shader behind: when it
 * gives the GPU back it has TrustZone take the shader away again (gpu_block_stop(); the
 * vendor's driver does the same when it is unloaded: kgsl_zap_shader_unload), and the next one
 * loads it as if the phone had just started. A kernel that did not end in order cannot have
 * done that. So the same request is made here first: TrustZone answers it with success whether
 * it had a shader or not, and hands the memory back cleared (it then reads as zeroes). Should
 * it ever refuse, and then refuse the header or the place too, that is taken to mean that it
 * has a zap shader from before and keeps it: it is used as it is, and nothing is written.
 * (Step 21 is what tells whether the 3D core gets out of secure mode with it.) There was a
 * boot-arg adreno_zap=0 for the second and later runs of a started phone; nothing reads it now.
 */
#define ZAP_MEMORY              0x8b71a000ull
#define ZAP_MEMORY_SIZE         0x2000u

/* TrustZone is to give the zap shader up, and its memory with it. */
bool
adreno_zap_unload_raw(int32_t *rc_out, uint64_t *answer_out)
{
	uint64_t answer = ~0ull;
	int32_t rc;

	rc = adreno_scm("to give up the zap shader", SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_GPU, 0, 0, &answer);
	if (rc_out != NULL) {
		*rc_out = rc;
	}
	if (answer_out != NULL) {
		*answer_out = answer;
	}
	return rc == 0 && answer == 0;
}

bool
adreno_zap_unload(void)
{
	return adreno_zap_unload_raw(NULL, NULL);
}

static bool
step_zap_load(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;

	if (!cx_ready() || !adreno_core_is_on) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_zap_load();
	}
	adreno_announce("ask TrustZone to give up a zap shader that a kernel before this one may have left");
	printf("adreno: %u: %s\n", adreno_step, adreno_zap_unload() ? "TrustZone has given up what it had (it says so with none, too)" :
	    "TRUSTZONE DOES NOT GIVE IT UP: the next answers tell whether it keeps one");
	segment = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", "a660_zap.b02", &size);
	if (segment == NULL || size == 0 || size > 0x1000) {
		return false;
	}
	adreno_announce("hand the zap shader's header to TrustZone, tell it where the image goes, put the image there, and ask "
	    "TrustZone to authenticate and run it");
	if (!zap_header(&header)) {
		return false;
	}
	if (adreno_scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the signature (%#llx)\n", adreno_step, answer);
		if (adreno_gpu_profile != NULL && adreno_gpu_profile->zap_must_authenticate) {
			printf("adreno: %s: authentication not confirmed; GPU startup stops\n", adreno_gpu_profile->board);
			return false;
		}
		printf("adreno: using the zap shader presumed to remain from before\n");
		adreno_zap_is_loaded = true;
		return true;
	}
	if (adreno_scm("where the image will be", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU, ZAP_MEMORY, 0x1000,
	    &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the place (%#llx)\n", adreno_step, answer);
		if (adreno_gpu_profile != NULL && adreno_gpu_profile->zap_must_authenticate) {
			printf("adreno: %s: zap memory setup not confirmed; GPU startup stops\n", adreno_gpu_profile->board);
			return false;
		}
		printf("adreno: using the zap shader presumed to remain from before\n");
		adreno_zap_is_loaded = true;
		return true;
	}
	/* (the memory is looked at only now: TrustZone has just said that it is not its own) */
	memory = (volatile uint8_t *)ml_io_map_wcomb(ZAP_MEMORY, ZAP_MEMORY_SIZE);
	printf("adreno: %u: the reserved memory begins %02x %02x %02x %02x, the zap shader %02x %02x %02x %02x\n", adreno_step,
	    memory[0], memory[1], memory[2], memory[3], size > 0 ? segment[0] : 0, size > 1 ? segment[1] : 0,
	    size > 2 ? segment[2] : 0, size > 3 ? segment[3] : 0);     /* (a file of fewer than four bytes: not read past) */
	printf("adreno: %u: about to write %llu bytes at %#llx\n", adreno_step, size, ZAP_MEMORY);
	snprintf(adreno_last_write, sizeof(adreno_last_write), "step %u wrote the zap shader into memory at %#llx", adreno_step, ZAP_MEMORY);
	adreno_hold(true);
	for (uint64_t i = 0; i < 0x1000; i++) {
		memory[i] = i < size ? segment[i] : 0;
	}
	hakios_barrier();
	if (adreno_scm("to authenticate the zap shader and run it", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not authenticate the zap shader (%#llx)\n", adreno_step, answer);
		return false;
	}
	printf("adreno: %u: TRUSTZONE HAS AUTHENTICATED AND STARTED THE ZAP SHADER\n", adreno_step);
	adreno_zap_is_loaded = true;
	return true;
}

/* ---- step 20: the 3D core's registers, its command processor started, its first command ------------------- */

/*
 * Which of the GPU's registers the command buffers of programs may write (and read): Linux's a660_protect_regs
 * (a6xx_catalog.c; the 7c+ Gen 3, this GPU's chip ID, has the A660's), written as a6xx_set_cp_protect() writes them:
 * 48 slots, the last range open to the end. The command processor reaches every register of the GPU block with its
 * register writes, the GMU's, the GPU's clock controller and its SMMU among them; unprotected, one stray write --
 * a command buffer read before it was all in memory, a program's mistake -- can switch off a clock or a power switch
 * under the core's bus, which stops the bus and every core of the SoC behind it. Protected, it is a fault of the
 * command processor (cp_protect_status, in the report of a submission that does not come back). Boot-arg
 * adreno_protect=0 leaves the protection off, as before.
 */
#define CP_PROTECT_CNTL         GPU_WORD(0x084f)
#define CP_PROTECT(n)           GPU_WORD(0x0850 + (n))
#define CP_PROTECT_SLOTS        48
#define PROTECT_RDONLY(reg, len) ((((uint32_t)(len) & 0x3fff) << 18) | ((reg) & 0x3ffff))
#define PROTECT_NORDWR(reg, len) (1u << 31 | PROTECT_RDONLY(reg, len))
static const uint32_t cp_protect[] = {
	PROTECT_RDONLY(0x00000, 0x04ff), PROTECT_RDONLY(0x00501, 0x0005), PROTECT_RDONLY(0x0050b, 0x02f4),
	PROTECT_NORDWR(0x0050e, 0x0000), PROTECT_NORDWR(0x00510, 0x0000), PROTECT_NORDWR(0x00534, 0x0000),
	PROTECT_NORDWR(0x00800, 0x0082), PROTECT_NORDWR(0x008a0, 0x0008), PROTECT_NORDWR(0x008ab, 0x0024),
	PROTECT_RDONLY(0x008de, 0x00ae), PROTECT_NORDWR(0x00900, 0x004d), PROTECT_NORDWR(0x0098d, 0x0272),
	PROTECT_NORDWR(0x00e00, 0x0001), PROTECT_NORDWR(0x00e03, 0x000c), PROTECT_NORDWR(0x03c00, 0x00c3),
	PROTECT_RDONLY(0x03cc4, 0x1fff), PROTECT_NORDWR(0x08630, 0x01cf), PROTECT_NORDWR(0x08e00, 0x0000),
	PROTECT_NORDWR(0x08e08, 0x0000), PROTECT_NORDWR(0x08e50, 0x001f), PROTECT_NORDWR(0x08e80, 0x027f),
	PROTECT_NORDWR(0x09624, 0x01db), PROTECT_NORDWR(0x09e60, 0x0011), PROTECT_NORDWR(0x09e78, 0x0187),
	PROTECT_NORDWR(0x0a630, 0x01cf), PROTECT_NORDWR(0x0ae02, 0x0000), PROTECT_NORDWR(0x0ae50, 0x012f),
	PROTECT_NORDWR(0x0b604, 0x0000), PROTECT_NORDWR(0x0b608, 0x0006), PROTECT_NORDWR(0x0be02, 0x0001),
	PROTECT_NORDWR(0x0be20, 0x015f), PROTECT_NORDWR(0x0d000, 0x05ff), PROTECT_NORDWR(0x0f000, 0x0bff),
	PROTECT_RDONLY(0x0fc00, 0x1fff), PROTECT_NORDWR(0x18400, 0x1fff), PROTECT_NORDWR(0x1a400, 0x1fff),
	PROTECT_NORDWR(0x1f400, 0x0443), PROTECT_RDONLY(0x1f844, 0x007b), PROTECT_NORDWR(0x1f860, 0x0000),
	PROTECT_NORDWR(0x1f887, 0x001b),
	PROTECT_NORDWR(0x1f8c0, 0x0000),        /* (the last: to the end, LAST_SPAN_INF_RANGE) */
};

static void
core_protect(void)
{
	const unsigned count = sizeof(cp_protect) / sizeof(cp_protect[0]);
	uint32_t protect = 1;

	PE_parse_boot_argn("adreno_protect", &protect, sizeof(protect));
	if (!protect) {
		return;
	}
	adreno_put(&adreno_gpu, "cp_protect_cntl", CP_PROTECT_CNTL, 1u << 3 | 1u << 1 | 1u << 0);     /* infinite last span, fault, on */
	for (unsigned i = 0; i + 1 < count; i++) {
		adreno_put(&adreno_gpu, "cp_protect", CP_PROTECT(i), cp_protect[i]);
	}
	adreno_put(&adreno_gpu, "cp_protect", CP_PROTECT(CP_PROTECT_SLOTS - 1), cp_protect[count - 1]);
}

static bool
step_core_start(void)
{
	static const uint32_t address_modes[] = { 0x0842, 0x0c01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601, 0x0e00, 0xae01,
		                                  0xb601, 0xf810 };
	uint32_t blind = 0;

	if (!cx_ready() || !adreno_core_is_on || !adreno_core_space_is_on) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_core_start();
	}
	adreno_announce("write the 3D core's registers as Linux does before it starts the command processor: the first writes "
	    "to the core itself");
	adreno_put(&adreno_gbif, "halt", GBIF_HALT, 0);
	adreno_put(&adreno_gpu, "rbbm_gbif_halt", RBBM_GBIF_HALT, 0);
	adreno_put(&adreno_gpu, "rbbm_secvid_tsb_cntl", RBBM_SECVID_TSB_CNTL, 0);
	adreno_put64(&adreno_gpu, "rbbm_secvid_tsb_trusted_base", RBBM_SECVID_TSB_TRUSTED_BASE, 0);
	adreno_put(&adreno_gpu, "rbbm_secvid_tsb_trusted_size", RBBM_SECVID_TSB_TRUSTED_SIZE, 0);
	for (unsigned i = 0; i < sizeof(address_modes) / sizeof(address_modes[0]); i++) {
		adreno_put(&adreno_gpu, "address mode: 64 bits", GPU_WORD(address_modes[i]), 1);
	}
	for (unsigned i = 0; i < 4; i++) {
		adreno_put(&adreno_gbif, "qsb_side", GBIF_QSB_SIDE0 + 4 * i, 0x00071620);
	}
	adreno_put(&adreno_gpu, "rbbm_gbif_client_qos_cntl", RBBM_GBIF_CLIENT_QOS_CNTL, 3);
	adreno_put(&adreno_gpu, "rbbm_perfctr_gpu_busy_masked", RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffff);
	adreno_put64(&adreno_gpu, "uche_write_range_max", UCHE_WRITE_RANGE_MAX, 0x0001ffffffffffc0ull);
	adreno_put64(&adreno_gpu, "uche_trap_base", UCHE_TRAP_BASE, 0x0001fffffffff000ull);
	adreno_put64(&adreno_gpu, "uche_write_thru_base", UCHE_WRITE_THRU_BASE, 0x0001fffffffff000ull);
	adreno_put(&adreno_gpu, "uche_filter_cntl", UCHE_FILTER_CNTL, 0x804);
	adreno_put(&adreno_gpu, "uche_cache_ways", UCHE_CACHE_WAYS, 0x4);
	adreno_put(&adreno_gpu, "cp_roq_thresholds_2", CP_ROQ_THRESHOLDS_2, 0x02000140);
	adreno_put(&adreno_gpu, "cp_roq_thresholds_1", CP_ROQ_THRESHOLDS_1, 0x8040362c);
	adreno_put(&adreno_gpu, "cp_lpac_prog_fifo_size", CP_LPAC_PROG_FIFO_SIZE, 0x20);
	adreno_put(&adreno_gpu, "cp_mem_pool_size", CP_MEM_POOL_SIZE, 128);
	adreno_put(&adreno_gpu, "pc_dbg_eco_cntl", PC_DBG_ECO_CNTL, (adreno_gpu_profile ? adreno_gpu_profile->primitive_fifo : 0x00200000) | 0x200);
	adreno_put(&adreno_gpu, "cp_ahb_cntl", CP_AHB_CNTL, 1);
	/*
	 * How textures in the GPU's own tiled and compressed layouts are laid out in memory (Linux's
	 * a6xx_calc_ubwc_config, a6xx_set_ubwc_config for this GPU: highest bank bit 14, and the
	 * rest as below); Mesa is told the same (hakios_gpu_parameter()).
	 */
	adreno_put(&adreno_gpu, "rb_nc_mode_cntl", GPU_WORD(0x8e08), 1u << 11 | 1u << 4 | 1u << 1);
	adreno_put(&adreno_gpu, "tpl1_nc_mode_cntl", GPU_WORD(0xb604), 1u << 1);
	adreno_put(&adreno_gpu, "sp_nc_mode_cntl", GPU_WORD(0xae02), 2u << 4 | 1u << 1);
	adreno_put(&adreno_gpu, "uche_mode_cntl", GPU_WORD(0x0e01), 1u << 21);
	adreno_put(&adreno_gpu, "rbbm_nc_mode_cntl", GPU_WORD(0x0534), 1);
	adreno_put(&adreno_gpu, "rbbm_perfctr_cntl", RBBM_PERFCTR_CNTL, 1);
	adreno_put(&adreno_gpu, "rbbm_interface_hang_int_cntl", RBBM_INTERFACE_HANG_INT_CNTL, 1u << 30 | (adreno_gpu_profile ? adreno_gpu_profile->hang_cycles : 0x1fffff));
	adreno_put(&adreno_gpu, "uche_client_pf", UCHE_CLIENT_PF, 1u << 7 | 1);
	/* a6xx_start: A642 uses the A660 dual queue / almost-full configuration. */
	if (adreno_gpu_profile != NULL && adreno_gpu_profile->uche_cmdq_config != 0) {
		adreno_put(&adreno_gpu, "uche_cmdq_config", GPU_WORD(0x0e3c), adreno_gpu_profile->uche_cmdq_config);
	}
	core_protect();
	adreno_put(&adreno_gpu, "cp_chicken_dbg", CP_CHICKEN_DBG, 1);
	adreno_put(&adreno_gpu, "rbbm_gbif_client_qos_cntl", RBBM_GBIF_CLIENT_QOS_CNTL, 0);
	adreno_put(&adreno_gpu, "cp_apriv_cntl", CP_APRIV_CNTL, 1u << 6 | 1u << 5 | 1u << 3 | 1u << 2 | 1u << 1);
	adreno_put(&adreno_gpu, "rb_dbg_eco_cntl", RB_DBG_ECO_CNTL, 0x04100000);     /* Mesa's value for this GPU */
	/*
	 * adreno_blind=1: the command processor is started with its microcode at an address where
	 * nothing is. All it can do then is ask the SMMU for it, and the SMMU's record of the refusal
	 * shows that its requests come through context 0 as meant, and what they look like.
	 */
	PE_parse_boot_argn("adreno_blind", &blind, sizeof(blind));
	adreno_put64(&adreno_gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE, blind ? CORE_NOWHERE : CORE_SQE_ADDRESS);
	adreno_put64(&adreno_gpu, "cp_rb_base", CP_RB_BASE, CORE_RING_ADDRESS);
	adreno_put(&adreno_gpu, "cp_rb_cntl", CP_RB_CNTL, CP_RB_CNTL_VALUE);
	adreno_get(&adreno_gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE);
	adreno_get(&adreno_gpu, "cp_rb_base", CP_RB_BASE);
	adreno_get(&adreno_gpu, "cp_rb_cntl", CP_RB_CNTL);
	adreno_get(&adreno_gpu, "cp_apriv_cntl", CP_APRIV_CNTL);
	adreno_get(&adreno_gpu, "rbbm_status", RBBM_STATUS);

	adreno_announce(blind ? "start the 3D core's command processor with its microcode nowhere" :
	    "start the 3D core's command processor");
	adreno_core_runs = true;
	adreno_put(&adreno_gpu, "cp_sqe_cntl", CP_SQE_CNTL, 1);
	sleep_ms(20);
	printf("adreno: %u: alive after it; status %#x, interrupts %#x, command processor: fault %#x, interrupts %#x, "
	    "protection %#x, ring read up to %u\n", adreno_step, rd(adreno_gpu.base + RBBM_STATUS), rd(adreno_gpu.base + RBBM_INT_0_STATUS),
	    rd(adreno_gpu.base + CP_HW_FAULT), rd(adreno_gpu.base + CP_INTERRUPT_STATUS), rd(adreno_gpu.base + CP_PROTECT_STATUS),
	    rd(adreno_gpu.base + CP_RB_RPTR));
	adreno_get(&adreno_smmu, "sgfsr", SMMU_SGFSR);
	adreno_get(&adreno_smmu, "sgfsynr0", SMMU_SGFSR + 8);
	adreno_get(&adreno_smmu, "sgfsynr1", SMMU_SGFSR + 12);
	if (blind) {
		return adreno_space_faulted(&adreno_core_space);
	}
	if (adreno_second_space_is_on) {
		bool second_faulted, core_faulted;

		sleep_ms(200);
		second_faulted = adreno_space_faulted(&adreno_second_space);
		core_faulted = adreno_space_faulted(&adreno_core_space);
		return second_faulted || !core_faulted;
	}
	if (adreno_space_faulted(&adreno_core_space)) {
		return false;
	}

	adreno_announce("give the 3D core its first command, \"initialize\"");
	adreno_ring_command(CP_ME_INIT, 8);            /* a6xx_cp_init */
	adreno_ring(0x0000002f);
	adreno_ring(0x00000003);                       /* several hardware contexts */
	adreno_ring(0x20000000);                       /* error detection */
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(0);
	if (!adreno_ring_run("initialize its command processor")) {
		return false;
	}
	printf("adreno: %u: THE 3D CORE TAKES COMMANDS\n", adreno_step);
	return true;
}

/* ---- step 21: out of secure mode; a word written on command ------------------------------------------------ */

static bool
step_core_commands(void)
{
	volatile uint32_t *scratch = (volatile uint32_t *)adreno_core_scratch.memory;

	if (!cx_ready() || !adreno_core_runs) {
		return false;
	}
	if (is_gen8()) {
		return gen8_step_core_commands();
	}
	adreno_announce("command the 3D core out of secure mode (it asks the zap shader), then to write a word into a page of ours");
	adreno_ring_command(CP_SET_SECURE_MODE, 1);
	adreno_ring(0);
	if (!adreno_ring_run("leave secure mode")) {
		return false;
	}
	adreno_ring_command(CP_MEM_WRITE, 3);
	adreno_ring(CORE_SCRATCH_ADDRESS);
	adreno_ring(0);
	adreno_ring(0x600dc0de);
	if (!adreno_ring_run("write a word to memory")) {
		return false;
	}
	adreno_to_memory(adreno_core_scratch.memory, 64);
	printf("adreno: %u: the page reads %#x: %s\n", adreno_step, scratch[0], scratch[0] == 0x600dc0de ?
	    "THE 3D CORE WRITES OUR MEMORY ON COMMAND" : "not what it was told to write");
	return scratch[0] == 0x600dc0de;
}

/* ---- step 22: a frame filled by the GPU, on the panel ------------------------------------------------------ */

/*
 * The simplest thing the 3D core draws: its 2D engine filling a rectangle with one colour (Mesa's
 * fd6_blitter.cc: fd6_clear_surface; the registers under their older names, as in Linux's
 * a6xx.xml), three times for three bands. The picture is 32-bit pixels in rows of a multiple of
 * 64 bytes, in memory of ours; the framebuffer driver copies it to the panel.
 */
#define RB_CCU_CNTL             0x8e07          /* register numbers: these are written by command */
#define GRAS_2D_BLIT_CNTL       0x8400
#define GRAS_2D_DST_TL          0x8405
#define GRAS_2D_DST_BR          0x8406
#define RB_2D_BLIT_CNTL         0x8c00
#define RB_2D_PIXEL_CNTL        0x8c01
#define RB_2D_DST_INFO          0x8c17
#define RB_2D_DST               0x8c18
#define RB_2D_DST_PITCH         0x8c1a
#define RB_2D_SRC_SOLID_C0      0x8c2c
#define SP_2D_DST_FORMAT        0xacc0
#define FORMAT_8888             0x30
#define BLIT_SOLID_8888         (1u << 7 | FORMAT_8888 << 8 | 0xfu << 20 | 0x10u << 24) /* one colour; all channels; 8-bit */
#define DST_BGRA_LINEAR         (FORMAT_8888 | 1u << 10)        /* rows of pixels, blue first in memory */
#define EVENT_FLUSH_COLOR       0x1d
#define EVENT_CACHE_FLUSH       0x04
#define TARGET_WIDTH            1080
#define TARGET_HEIGHT           2400
#define TARGET_ROW              4352            /* 1088 pixels: the next multiple of 64 bytes */

extern void MiniIOMobileFramebufferShow(const uint8_t *pixels, uint32_t width, uint32_t height, uint32_t row_bytes);

static void
ring_fill(uint32_t top, uint32_t bottom, uint32_t red, uint32_t green, uint32_t blue)
{
	adreno_ring_register(GRAS_2D_DST_TL, top << 16);
	adreno_ring_register(GRAS_2D_DST_BR, (TARGET_WIDTH - 1) | (bottom - 1) << 16);
	adreno_ring_register(RB_2D_SRC_SOLID_C0, red);         /* a register for each part of the colour, 0 to 255 */
	adreno_ring_register(RB_2D_SRC_SOLID_C0 + 1, green);
	adreno_ring_register(RB_2D_SRC_SOLID_C0 + 2, blue);
	adreno_ring_register(RB_2D_SRC_SOLID_C0 + 3, 255);
	adreno_ring_register(RB_2D_BLIT_CNTL, BLIT_SOLID_8888);
	adreno_ring_register(GRAS_2D_BLIT_CNTL, BLIT_SOLID_8888);
	adreno_ring_register(SP_2D_DST_FORMAT, 1 | FORMAT_8888 << 3 | 0xfu << 12);
	adreno_ring_register(RB_2D_PIXEL_CNTL, 0);
	adreno_ring_register(RB_2D_DST_INFO, DST_BGRA_LINEAR);
	adreno_ring_register(RB_2D_DST, CORE_TARGET_ADDRESS);
	adreno_ring_register(RB_2D_DST + 1, 0);
	adreno_ring_register(RB_2D_DST_PITCH, TARGET_ROW >> 6);
	adreno_ring_command(CP_WAIT_FOR_IDLE, 0);
	adreno_ring_command(CP_BLIT, 1);
	adreno_ring(3);                                /* "scale": the 2D engine's one operation */
}

static bool
step_frame(void)
{
	const volatile uint8_t *pixel;

	if (!cx_ready() || !adreno_core_runs) {
		return false;
	}
	if (is_gen8()) {
		printf("adreno: %u: step 22 (A660 2D blit) is not supported on Gen8; stop at step 21 (or use gpu=1)\n", adreno_step);
		return false;
	}
	adreno_announce("make a picture's worth of memory for the 3D core (10 MB) and have it fill three bands of colour");
	if (!adreno_block_new(&adreno_core_space, &core_target, CORE_TARGET_ADDRESS, TARGET_ROW * TARGET_HEIGHT, PTE_CORE)) {
		return false;
	}
	/* tables that the SMMU has in use have grown: it has not seen these addresses, so nothing stale to forget */
	for (uint32_t i = 0; i < adreno_core_space.table_count; i++) {
		adreno_to_memory((vm_offset_t)adreno_core_space.tables[i].table, 4096);
	}
	adreno_ring_command(CP_SET_MARKER, 1);
	adreno_ring(12);                               /* "2D blits follow" */
	adreno_ring_register(RB_CCU_CNTL, 0x10000004); /* Mesa's for this GPU when it draws straight into memory */
	ring_fill(0, 800, 255, 128, 0);         /* orange */
	ring_fill(800, 1600, 255, 255, 255);
	ring_fill(1600, TARGET_HEIGHT, 0, 128, 255);
	/*
	 * What it has drawn out of its caches into memory. Each of the two events is followed by an
	 * address and a word that the core writes there when it is done (Linux's a6xx_submit; Mesa's
	 * tu6_emit_event_write: the events named ..._TS): the core takes those three words whether
	 * they are there or not.
	 */
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(EVENT_FLUSH_COLOR);
	adreno_ring(CORE_SCRATCH_ADDRESS + 32);
	adreno_ring(0);
	adreno_ring(0x0c0c0c0c);
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(EVENT_CACHE_FLUSH);
	adreno_ring(CORE_SCRATCH_ADDRESS + 16);
	adreno_ring(0);
	adreno_ring(0x0d0e0d0e);
	adreno_ring_command(CP_WAIT_FOR_IDLE, 0);
	if (!adreno_ring_run("fill a picture")) {
		return false;
	}
	adreno_to_memory(adreno_core_scratch.memory, 64);
	printf("adreno: %u: the words it writes when its caches are in memory: %#x, %#x (told: 0xc0c0c0c, 0xd0e0d0e)\n", adreno_step,
	    ((volatile uint32_t *)adreno_core_scratch.memory)[8], ((volatile uint32_t *)adreno_core_scratch.memory)[4]);
	adreno_to_memory(core_target.memory, core_target.size);
	pixel = (const volatile uint8_t *)core_target.memory;
	printf("adreno: %u: the picture's first pixel is %02x %02x %02x %02x (blue green red alpha; told: 00 80 ff ff), one in "
	    "the middle %02x %02x %02x %02x, one in the last row %02x %02x %02x %02x\n", adreno_step, pixel[0], pixel[1], pixel[2],
	    pixel[3], pixel[1200 * TARGET_ROW + 2160], pixel[1200 * TARGET_ROW + 2161], pixel[1200 * TARGET_ROW + 2162],
	    pixel[1200 * TARGET_ROW + 2163], pixel[2399 * TARGET_ROW + 4316], pixel[2399 * TARGET_ROW + 4317],
	    pixel[2399 * TARGET_ROW + 4318], pixel[2399 * TARGET_ROW + 4319]);
	if ((pixel[0] | pixel[1] | pixel[2]) == 0 || pixel[1200 * TARGET_ROW + 2160] == 0 || (pixel[2399 * TARGET_ROW + 4316] |
	    pixel[2399 * TARGET_ROW + 4317] | pixel[2399 * TARGET_ROW + 4318]) == 0) {
		printf("adreno: %u: the picture is not what the 3D core was told to draw\n", adreno_step);
		return false;
	}
	MiniIOMobileFramebufferShow((const uint8_t *)core_target.memory, TARGET_WIDTH, TARGET_HEIGHT, TARGET_ROW);
	printf("adreno: %u: A PICTURE DRAWN BY THE GPU IS ON THE PANEL: orange, white, blue from the top\n", adreno_step);
	return true;
}

/* ---- the way back ------------------------------------------------------------------------------------- */

/*
 * Nothing of the GPU block may outlive the kernel that started it: the memory its SMMU context
 * points into is the next kernel's to use. In the order of Linux's a6xx_gmu_shutdown: the 3D
 * core given back, the GMU told to drop its votes ("slumber") and stopped, its RPMh channel put
 * to sleep; then the processor into reset and its stream sent nowhere.
 */
/*
 * The 3D core's own power switch is the GMU's to operate. Where the GMU is gone and has left it
 * on (it is in reset; it did not answer when told to slumber), the switch is turned off from
 * here (vendor's a6xx_gmu_suspend): a core that keeps its power while the rest of the block
 * loses it is found by the next start as the last one left it, in the middle of things.
 */
static void
gx_off(void)
{
	uint32_t gx = adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);

	if (gx & GDSC_POWER_ON) {
		adreno_put(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx | GDSC_SW_COLLAPSE);
		adreno_wait_for(&adreno_gpucc, GPUCC_GX_GDSCR, GDSC_POWER_ON, 0, 100);
		adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	}
}

/* What step 4 does when it finds the GPU block running: see there. Nothing here has been set up by this kernel. */
/* The register bus's clock, whose control register says nothing on this phone: measured, as cx_ready() does */
static bool
ahb_running(void)
{
	uint32_t hz = measure_quietly(GPUCC_DEBUG_AHB);

	return hz != MEASURE_FAILED && hz >= 1000000;
}

static bool
stale_stop(void)
{
	if (is_gen8()) {
		return gen8_stale_stop();
	}
	/*
	 * (the GMU, the RSCC and the SMMU are written only while their clocks run: a kernel that stopped before its step 5,
	 * or failed in it, leaves CX on with them off -- and a register of a block whose clock is off hangs the bus. Then CX
	 * alone is switched off: a GMU without its clock does not run anyway.)
	 */
	if (!adreno_gpucc_running(GPUCC_CX_GMU_CBCR) || !adreno_gpucc_running(GPUCC_HUB_AON_CBCR) || !ahb_running()) {
		printf("adreno: %u: the GMU's clocks are off: the GMU, the RSCC and the SMMU are not touched, CX alone switched off\n",
		    adreno_step);
		adreno_put(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(adreno_gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
			sleep_us(100);
		}
		adreno_get(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
		return true;
	}
	adreno_need(&adreno_gmu);
	adreno_need(&adreno_rscc);
	adreno_put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	gx_off();
	if (rd(adreno_rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0 && !(rd(adreno_rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP)) {
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		adreno_wait_for(&adreno_rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100);
		adreno_get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
	if (adreno_smmu_layout()) {
		for (uint32_t match = 0; match < 3; match++) {
			adreno_put(&adreno_smmu, "smr", SMMU_SMR(match), 0);
			adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
			adreno_put(&adreno_smmu, "cb sctlr", (adreno_smmu_pages + match) * adreno_smmu_page + SMMU_CB_SCTLR, 0);
		}
	}
	adreno_put(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(adreno_gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
	for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
		sleep_us(100);
	}
	adreno_get(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	return true;
}

/*
 * The GPU block's bus interface is told to let what is under way finish and to start nothing
 * more (Linux's a6xx_bus_clear_pending_transactions). (Without it, a core whose SMMU context is
 * taken away under a draw leaves the SMMU waiting for good, and the CX half cannot be switched
 * off any more: only a restart of the phone gets the GPU back.)
 * `for_good`: the 3D core may be in the middle of a frame and nobody will tell it to stop (a
 * panic; a core that does not come to rest): its own side is halted too, and all of it stays
 * halted, so that nothing of it reaches memory after this, whatever becomes of its tables.
 * Otherwise the halt is lifted again at once, as Linux does: the GMU reaches its memory through
 * the same interface, and one that cannot read its messages does not answer "slumber".
 */
bool
adreno_core_bus_halt(bool for_good)
{
	bool acknowledged = true;
	const uint32_t rbbm_halt = is_gen8() ? GPU_WORD(G8_RBBM_GBIF_HALT) : RBBM_GBIF_HALT;
	const uint32_t rbbm_ack = is_gen8() ? GPU_WORD(G8_RBBM_GBIF_HALT_ACK) : RBBM_GBIF_HALT_ACK;

	/* (each acknowledgement waited for 100 ms at most, by the clock -- also with interrupts off, on a run's way back) */
	if (for_good) {
		wr(adreno_gpu.base + rbbm_halt, 1);
		for (int i = 0; i < 10000 && !(rd(adreno_gpu.base + rbbm_ack) & 1); i++) {
			spin_us(10);
		}
		acknowledged &= (rd(adreno_gpu.base + rbbm_ack) & 1) != 0;
	}
	wr(adreno_gbif.base + GBIF_HALT, 1);
	for (int i = 0; i < 10000 && !(rd(adreno_gbif.base + GBIF_HALT_ACK) & 1); i++) {
		spin_us(10);
	}
	wr(adreno_gbif.base + GBIF_HALT, 2);
	for (int i = 0; i < 10000 && !(rd(adreno_gbif.base + GBIF_HALT_ACK) & 2); i++) {
		spin_us(10);
	}
	acknowledged &= (rd(adreno_gbif.base + GBIF_HALT_ACK) & 3) == 3;
	if (!for_good) {
		wr(adreno_gbif.base + GBIF_HALT, 0);
	}
	return acknowledged;
}

bool adreno_core_stuck;                 /* the 3D core has not finished what it was given, and is not waited for */
bool adreno_gpu_gx_lost;                /* the 3D core's half found without power or clock: gx_on() */

static void
gpu_block_stop(void)
{
	uint32_t slumber[3] = { 0, 0, 0 };
	bool power_off = adreno_cx_ours;               /* (also where a step failed before the GMU had its memory: steps 5 to 12) */

	if (is_gen8()) {
		adreno_gpu_irq_teardown(false);
		gen8_gmu_power_off();
		return;
	}

	adreno_step = 0;
	adreno_newest_step = ~0u;
	if (adreno_core_runs && adreno_core_is_on && !adreno_gpu_gx_lost) {
		/* (what the core looks like when it is given back: a GMU that then does not answer may have its reasons here) */
		printf("adreno: %u: the 3D core before it is stopped: status %#x, interrupts %#x, ring read up to %u of %u; the GMU "
		    "sees it busy: %#x\n", adreno_step, rd(adreno_gpu.base + RBBM_STATUS), rd(adreno_gpu.base + RBBM_INT_0_STATUS),
		    rd(adreno_gpu.base + CP_RB_RPTR), adreno_ring_at, rd(adreno_gmu.base + GMU_AO_GPU_CX_BUSY_STATUS));
		adreno_core_bus_halt(adreno_core_stuck);
		printf("adreno: %u: the GPU block's bus has been halted%s (rbbm_gbif_halt_ack %#x, gbif halt_ack %#x)\n", adreno_step,
		    adreno_core_stuck ? ", the 3D core's side too, and stays so" : " and let go again", rd(adreno_gpu.base + RBBM_GBIF_HALT_ACK),
		    rd(adreno_gbif.base + GBIF_HALT_ACK));
	}
	if (adreno_core_is_on) {
		adreno_put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << 31);
		adreno_core_is_on = false;
	}
	if (adreno_gmu_talks) {
		adreno_hfi_send("\"slumber\"", HFI_PREPARE_SLUMBER, slumber, 3);
		if (!adreno_wait_for(&adreno_gmu, GMU_AO_GPU_CX_BUSY_STATUS, 1u << 23, 0, 100)) {
			adreno_get(&adreno_gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
		}
		adreno_get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
		adreno_get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
		adreno_gmu_talks = false;
	}
	if (adreno_gmu_runs) {
		adreno_put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
		adreno_gmu_runs = false;
		gx_off();                               /* (a GMU that has slumbered has done it itself) */
		adreno_core_runs = false;                      /* (no register of the 3D core is to be reached from here on) */
	}
	if (adreno_zap_is_loaded) {
		/* the next kernel loads its own: see step_zap_load() */
		printf("adreno: %u: the zap shader: %s\n", adreno_step, adreno_zap_unload() ? "TrustZone has given it up" :
		    "TRUSTZONE DOES NOT GIVE IT UP; the next kernel will find it there");
		adreno_zap_is_loaded = false;
	}
	/* vendor's a6xx_rscc_sleep_sequence: the GMU's votes in RPMh are dropped, by the always-on sequencer */
	if (adreno_rsc_awake && rd(adreno_rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0) {
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		if (!adreno_wait_for(&adreno_rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not go to sleep\n", adreno_step);
		}
		adreno_get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		adreno_put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
	adreno_rsc_awake = false;
	if (adreno_gmu_space_is_on) {
		adreno_space_faulted(&adreno_gmu_space);
		adreno_space_off(&adreno_gmu_space, GMU_MATCH);
		adreno_gmu_space_is_on = false;
		power_off = true;
	}
	if (adreno_second_space_is_on) {
		adreno_space_faulted(&adreno_second_space);
		adreno_space_off(&adreno_second_space, SECOND_MATCH);
		adreno_second_space_is_on = false;
	}
	if (adreno_second_stream_is_on) {
		adreno_put(&adreno_smmu, "smr", SMMU_SMR(SECOND_MATCH), 0);
		adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		adreno_second_stream_is_on = false;
	}
	if (adreno_core_space_is_on) {
		adreno_space_faulted(&adreno_core_space);
		adreno_space_off(&adreno_core_space, CORE_MATCH);
		adreno_core_space_is_on = adreno_core_runs = false;
	}
	/*
	 * And the CX half off again, as it was when the phone started: the GMU with all it remembers
	 * and the SMMU lose their power, and the next time starts from nothing (vendor's
	 * a6xx_gmu_suspend). The switch takes votes; ours is all this withdraws.
	 */
	if (power_off && adreno_gpucc_answers()) {
		adreno_put(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(adreno_gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
			sleep_us(100);
		}
		adreno_get(&adreno_gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
		adreno_get(&adreno_gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
		adreno_cx_off = !adreno_cx_is_on();
		adreno_cx_ours = false;
	}
	/* (and what step 5 turned on in the global controller, once nothing of the GPU's runs: as the phone's start leaves it) */
	if (adreno_cx_off) {
		if (adreno_gcc_ours.ddrss) {
			adreno_put(&adreno_gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR, rd(adreno_gcc.base + GCC_DDRSS_GPU_AXI_CBCR) & ~CBCR_ENABLE);
		}
		if (adreno_gcc_ours.snoc) {
			adreno_put(&adreno_gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR, rd(adreno_gcc.base + GCC_GPU_SNOC_DVM_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (adreno_gcc_ours.memnoc) {
			adreno_put(&adreno_gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR, rd(adreno_gcc.base + GCC_GPU_MEMNOC_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (adreno_gcc_ours.pll_vote) {
			adreno_put(&adreno_gcc, "pll votes", GCC_PLL_VOTE, rd(adreno_gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_DIV);
		}
		if (adreno_gcc_ours.pll_main_vote) {
			adreno_put(&adreno_gcc, "pll main vote", GCC_PLL_VOTE, rd(adreno_gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_MAIN);
		}
		bzero(&adreno_gcc_ours, sizeof(adreno_gcc_ours));
	}
}

/*
 * The same when there is no time for asking: the kernel is on its way back to the loader (the
 * end of a run, a panic). Only the two writes that keep the GMU out of memory that is no longer
 * its to use.
 */
void
hakios_adreno_quiesce(void)
{
	bool gen8_gbif_tried = false, gen8_gbif_halted = false;

	os_atomic_store(&gpu_gov_stop, 1u, release);
	adreno_gpu_irq_teardown(true);
	if (adreno_cx_off) {
		return;
	}
	if (adreno_gmu_runs) {
		if (is_gen8()) {
			if (adreno_gmu.base != 0) {
				g8_gmu_wr(G8_GMU_CM3_SYSRESET_W, 1);
			}
		} else if (adreno_gmu.base != 0) {
			wr(adreno_gmu.base + GMU_CM3_SYSRESET, 1);
		}
		adreno_gmu_runs = false;
	}
	if (adreno_core_runs) {
		/*
		 * (only while the 3D core has its power: a stop that a panic cut short after gx_off() leaves core_runs set, and a
		 * register of a block whose power is off hangs the bus)
		 */
		if (is_gen8() ? (adreno_gmu.base != 0 && adreno_gpu.base != 0 && adreno_gbif.base != 0 && g8_gx_is_on()) :
		    (adreno_gpucc.base != 0 && adreno_gpu.base != 0 && adreno_gbif.base != 0 && (rd(adreno_gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON) != 0)) {
			gen8_gbif_tried = true;
			gen8_gbif_halted = adreno_core_bus_halt(true);
		}
		adreno_core_runs = false;
	}
	if (is_gen8() && (adreno_gmu_space_is_on || adreno_core_space_is_on || adreno_second_stream_is_on || adreno_second_space_is_on)) {
		/* Honor gen8_gmu_power_off()'s safeguard and verify SMMU clock + GBIF halt before touching SMMU MMIO. */
		if (gen8_smmu_unsafe || adreno_smmu.base == 0 || adreno_smmu_pages == 0 || adreno_smmu_page == 0 || !g8_smmu_clock_on_quiet()) {
			return;
		}
		if (gen8_gbif_tried && !gen8_gbif_halted) {
			return;
		}
		if (!gen8_gbif_tried && (adreno_gbif.base == 0 || !adreno_core_bus_halt(false))) {
			return;
		}
	}
	/*
	 * (each stream's match taken away and its stream sent to fault, as space_off() does: a context with its SCTLR alone
	 * cleared is one whose translation is skipped, and what the core or the GMU still writes would go to the physical
	 * memory its addresses name -- somebody else's after the run)
	 */
	if (adreno_gmu_space_is_on) {
		wr(adreno_smmu.base + SMMU_SMR(GMU_MATCH), 0);
		wr(adreno_smmu.base + SMMU_S2CR(GMU_MATCH), SMMU_S2CR_FAULT);
		wr(adreno_smmu.base + adreno_smmu_context(&adreno_gmu_space) + SMMU_CB_SCTLR, 0);
		adreno_gmu_space_is_on = false;
	}
	/* (the core's second stream goes through context 0 too: sent to fault before that context stops translating) */
	if (adreno_second_stream_is_on) {
		wr(adreno_smmu.base + SMMU_SMR(SECOND_MATCH), 0);
		wr(adreno_smmu.base + SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		adreno_second_stream_is_on = false;
	}
	if (adreno_core_space_is_on) {
		wr(adreno_smmu.base + SMMU_SMR(CORE_MATCH), 0);
		wr(adreno_smmu.base + SMMU_S2CR(CORE_MATCH), SMMU_S2CR_FAULT);
		wr(adreno_smmu.base + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR, 0);
		adreno_core_space_is_on = false;
	}
	if (adreno_second_space_is_on) {
		wr(adreno_smmu.base + SMMU_SMR(SECOND_MATCH), 0);
		wr(adreno_smmu.base + SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		wr(adreno_smmu.base + adreno_smmu_context(&adreno_second_space) + SMMU_CB_SCTLR, 0);
		adreno_second_space_is_on = false;
	}
}

/* ---- the GPU kept on, for the system to draw with --------------------------------------------------- */

/*
 * With boot-arg adreno_keep=1 the steps are not undone: the GPU block stays as step 21 leaves it,
 * the 3D core powered and taking commands, and the service HakiosGPU (iokit/Kernel/BoardGPU.cpp)
 * hands it to programs through the interface of Linux's msm driver, which is what Mesa's
 * freedreno speaks. That file keeps the buffers and the clients; what is the GPU's is here:
 * addresses in the 3D core's SMMU context, the ring, and the word by which the core says how
 * far it has got (a "fence": a submission's number, written by the core when it is through
 * with it). The caller holds one lock around all of these.
 *
 * Boot-arg gpu_recover=1: a submission the core never finishes does not cost the rest of the
 * run. The core's own half is reset and started again, and what was outstanding is given up
 * (hakios_gpu_recover() below, which says what is done and which source says so). Without it
 * such a submission is only reported, and the GPU stays stopped.
 */
#define GPU_CHIP_ID             (adreno_gpu_profile ? (uint64_t)adreno_gpu_profile->chip_id : 0x06030500ull)
#define GPU_ADDRESSES_START     0x20000000ull   /* above everything the steps use; below 4 GB, as Linux keeps them */
#define GPU_ADDRESSES_SIZE      0xe0000000ull
#define GPU_ADDRESSES_SIZE_GEN8 0xd0000000ull   /* leaves [0xf0000000, 0x100000000) reserved for Gen8 secure TSB */

static inline uint64_t
gpu_va_size(void)
{
	return is_gen8() ? GPU_ADDRESSES_SIZE_GEN8 : GPU_ADDRESSES_SIZE;
}
#define CP_ALWAYS_ON_COUNTER    0x0980          /* ticks of the 19.2 MHz crystal, 64 bits: for the core to read itself */
#define CP_SCRATCH_REG2         0x0885
#define CP_IB1_BASE             GPU_WORD(0x0928)
#define CP_IB1_REM_SIZE         GPU_WORD(0x092a)
#define CP_IB2_BASE             GPU_WORD(0x092b)
#define CP_IB2_REM_SIZE         GPU_WORD(0x092d)
/* and, for a core that has stopped answering (gpu_recover=1: hakios_gpu_recover() below) */
#define RBBM_SW_RESET_CMD       GPU_WORD(0x0043)        /* a6xx.xml; 1 holds the 3D core's own half (GX) in reset */
#define RBBM_INT_CLEAR_CMD      GPU_WORD(0x0037)        /* the bits of rbbm_int_0_status written here are forgotten */
#define GMU_PWR_COL_KEEPALIVE   GMU_WORD(0x50c3)        /* a6xx_gmu.xml; 1: the GMU keeps the core powered, whatever it makes of it */
#define GMU_AHB_FENCE_STATUS_CLR GMU_WORD(0x9314)       /* the bits of ahb_fence_status written here are forgotten */
#define GPU_RECOVERIES          64                      /* at most in one run: a program that hangs every submission fills no log with this */

bool adreno_gpu_kept;
uint32_t adreno_gpu_fence;              /* the number of the last submission */
uint32_t adreno_gpu_committed_fence;    /* last committed submission fence (published atomically after ring_send) */
static uint32_t gpu_timed;              /* ... of the last whose times have been added up */
uint64_t adreno_gpu_ticks;              /* how long the core has worked on the submissions added up */
uint32_t adreno_gpu_timed_count;
uint32_t adreno_gpu_timed_by[7];        /* ... how many of them under 0.1, 0.25, 0.5, 1, 2, 4 ms, and longer */
uint32_t adreno_gpu_last_frame_us;
uint32_t adreno_gpu_peak_frame_us;
uint32_t adreno_gpu_exact = 1;          /* boot-arg gpu_exact=0: the core does not wait to be idle before it notes the time */
static uint32_t gpu_recover;            /* boot-arg gpu_recover=1: a core that has stopped answering is reset and given work again */
static uint32_t gpu_recoveries;         /* ... and how many times that has been done in this run */
uint32_t gpu_log;                       /* boot-arg gpu_log=1: a line for every submission and the time the core spent on it */

/*
 * Hardware kgsl_3d0_irq (SM8850 GIC SPI 0x12c = 300, INTID 332) GPU fence completion:
 * boot-arg gpu_irq=1 (default ON on Gen8; gpu_irq=0 falls back cleanly to polling).
 */
uint32_t gpu_irq = 1;
volatile uint32_t adreno_gpu_irq_armed;
int adreno_gpu_fence_wake;
uint64_t adreno_gpu_irq_count, adreno_gpu_irq_wakes, adreno_gpu_fallback_polls;
static uint32_t adreno_gpu_irq_attached;
static uint32_t adreno_gpu_irq_seq;
static uint32_t adreno_gpu_irq_quiesced;
static uint32_t adreno_gpu_irq_lock;

#if !defined(HAKIOS_MMIO_TEST)
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_detach(uint32_t intid);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);
#endif

static inline bool
adreno_gpu_irq_lock_acquire(bool bounded_ms5)
{
	if (!bounded_ms5) {
		while (os_atomic_xchg(&adreno_gpu_irq_lock, 1u, acquire) != 0u) {
			__builtin_arm_yield();
		}
		return true;
	}
	for (unsigned i = 0; i < 500u; i++) {
		if (os_atomic_xchg(&adreno_gpu_irq_lock, 1u, acquire) == 0u) {
			return true;
		}
		spin_us(10);
	}
	return false;
}

static inline void
adreno_gpu_irq_lock_release(void)
{
	os_atomic_store(&adreno_gpu_irq_lock, 0u, release);
}

/*
 * Lock-free, sleep-free, print-free bus safety guard before touching Gen8 RBBM IRQ registers
 * from ISR or teardown/panic quiesce: CX must be powered, GX must not be lost, GPU & GMU
 * blocks must already be mapped, and the GMU AO AHB fence must be open (AHB_FENCE_CTRL == 0).
 */
static inline bool
g8_rbbm_irq_mmio_safe(void)
{
	uint32_t fence_off = 0;

	if (!is_gen8() || adreno_cx_off || adreno_gpu_gx_lost ||
	    adreno_gpu.base == 0 || adreno_gmu.base == 0) {
		return false;
	}
	if (!g8_gmu_off(G8_GMU_AO_AHB_FENCE_CTRL_W, &fence_off)) {
		return false;
	}
	return rd(adreno_gmu.base + fence_off) == 0u;
}

/*
 * Interrupt handler for kgsl_3d0_irq (GIC SPI 300 / INTID 332, level-triggered).
 * Strictly acks ONLY fence-completion bits (CACHE_FLUSH_TS | RB_DONE_TS) without touching GMU
 * interrupts, bumps the wake sequence, and wakes all threads blocked in hakios_gpu_wait_fence().
 * Synchronized with adreno_gpu_irq_setup() and adreno_gpu_irq_teardown() via adreno_gpu_irq_lock
 * + adreno_gpu_irq_quiesced so RBBM MMIO can never race teardown or CX/GX collapse; masks GIC
 * and disarms fail-closed on quiesce, unsafe MMIO, lock contention timeout, or unexpected bit.
 */
void
adreno_gpu_irq_isr(void *context __unused, uint32_t intid)
{
	bool locked = false;
	bool need_wake = false;

	for (unsigned i = 0; i < 1000u; i++) {
		if (os_atomic_load(&adreno_gpu_irq_quiesced, acquire) != 0u ||
		    os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u) {
			gic_v3_spi_mask(intid);
			if (os_atomic_xchg(&adreno_gpu_irq_armed, 0u, acq_rel) != 0u) {
				os_atomic_inc(&adreno_gpu_irq_seq, release);
				thread_wakeup(&adreno_gpu_fence_wake);
			}
			return;
		}
		if (os_atomic_xchg(&adreno_gpu_irq_lock, 1u, acquire) == 0u) {
			locked = true;
			break;
		}
		__builtin_arm_yield();
	}
	if (!locked) {
		gic_v3_spi_mask(intid);
		if (os_atomic_xchg(&adreno_gpu_irq_armed, 0u, acq_rel) != 0u) {
			os_atomic_inc(&adreno_gpu_irq_seq, release);
			thread_wakeup(&adreno_gpu_fence_wake);
		}
		return;
	}

	if (os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u ||
	    os_atomic_load(&adreno_gpu_irq_quiesced, acquire) != 0u) {
		gic_v3_spi_mask(intid);
		if (os_atomic_xchg(&adreno_gpu_irq_armed, 0u, acq_rel) != 0u) {
			os_atomic_inc(&adreno_gpu_irq_seq, release);
			need_wake = true;
		}
	} else if (!g8_rbbm_irq_mmio_safe()) {
		gic_v3_spi_mask(intid);
		os_atomic_store(&adreno_gpu_irq_armed, 0u, release);
		os_atomic_inc(&adreno_gpu_irq_seq, release);
		need_wake = true;
	} else {
		uint32_t status = rd(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS));

		if ((status & G8_RBBM_INT_FENCE_MASK) != 0u) {
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W), status & G8_RBBM_INT_FENCE_MASK);
			hakios_barrier();
			os_atomic_inc(&adreno_gpu_irq_count, relaxed);
			os_atomic_inc(&adreno_gpu_irq_seq, release);
			need_wake = true;
		}
		if ((status & ~G8_RBBM_INT_FENCE_MASK) != 0u) {
			/* Unexpected non-fence bit asserted while only G8_RBBM_INT_FENCE_MASK was enabled: mask to prevent any storm. */
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_MASK_W), 0u);
			hakios_barrier();
			gic_v3_spi_mask(intid);
			os_atomic_store(&adreno_gpu_irq_armed, 0u, release);
			os_atomic_inc(&adreno_gpu_irq_seq, release);
			need_wake = true;
		}
	}

	adreno_gpu_irq_lock_release();
	if (need_wake) {
		thread_wakeup(&adreno_gpu_fence_wake);
	}
}

void
adreno_gpu_irq_setup(void)
{
	uint32_t arg = 1;
	bool attached_here = false;
	bool armed = false;

	/* boot-arg gpu_irq=0/1: enable Gen8 kgsl_3d0_irq hardware fence completion (default 1; 0: polling) */
	PE_parse_boot_argn("gpu_irq", &arg, sizeof(arg));
	gpu_irq = arg;
	if (!is_gen8() || gpu_irq == 0 ||
	    os_atomic_load(&adreno_gpu_irq_quiesced, acquire) != 0u ||
	    os_atomic_load(&gpu_gov_stop, acquire) != 0u ||
	    !g8_rbbm_irq_mmio_safe()) {
		os_atomic_store(&adreno_gpu_irq_armed, 0u, release);
		return;
	}
	/* Attach SPI OUTSIDE adreno_gpu_irq_lock while armed == 0 so any spurious IRQ masks immediately. */
	if (os_atomic_load(&adreno_gpu_irq_attached, acquire) == 0u) {
		if (gic_v3_spi_attach(G8_GPU_IRQ_INTID, false, adreno_gpu_irq_isr, NULL) != KERN_SUCCESS) {
			printf("adreno: gpu_irq: gic_v3_spi_attach(%u) failed; falling back to polling\n", G8_GPU_IRQ_INTID);
			os_atomic_store(&adreno_gpu_irq_armed, 0u, release);
			return;
		}
		os_atomic_store(&adreno_gpu_irq_attached, 1u, release);
		attached_here = true;
		gic_v3_spi_mask(G8_GPU_IRQ_INTID);
	}

	{
#if !defined(HAKIOS_MMIO_TEST)
		boolean_t istate = ml_set_interrupts_enabled(FALSE);
#endif
		adreno_gpu_irq_lock_acquire(false);
		if (os_atomic_load(&adreno_gpu_irq_quiesced, acquire) == 0u &&
		    os_atomic_load(&gpu_gov_stop, acquire) == 0u &&
		    g8_rbbm_irq_mmio_safe()) {
			/* Clear any stale fence-completion status bits and unmask ONLY CACHE_FLUSH_TS | RB_DONE_TS. */
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W), G8_RBBM_INT_FENCE_MASK);
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_MASK_W), G8_RBBM_INT_FENCE_MASK);
			hakios_barrier();
			os_atomic_store(&adreno_gpu_irq_armed, 1u, release);
			gic_v3_spi_unmask(G8_GPU_IRQ_INTID);
			armed = true;
		} else {
			os_atomic_store(&adreno_gpu_irq_armed, 0u, release);
			gic_v3_spi_mask(G8_GPU_IRQ_INTID);
		}
		adreno_gpu_irq_lock_release();
#if !defined(HAKIOS_MMIO_TEST)
		ml_set_interrupts_enabled(istate);
#endif
	}

	if (!armed) {
		if (attached_here && os_atomic_xchg(&adreno_gpu_irq_attached, 0u, acq_rel) != 0u) {
			gic_v3_spi_detach(G8_GPU_IRQ_INTID);
		}
		return;
	}
	printf("adreno: gpu_irq: Gen8 kgsl_3d0_irq armed (GIC INTID %u / SPI %u, mask %#x; gpu_irq=0 to poll)\n",
	    G8_GPU_IRQ_INTID, G8_GPU_IRQ_INTID - 32u, G8_RBBM_INT_FENCE_MASK);
}

void
adreno_gpu_irq_teardown(bool leaving)
{
	bool was_armed, was_attached, locked;

	/* Publish quiesced latch FIRST so neither ISR nor setup can enter RBBM MMIO after us. */
	os_atomic_store(&adreno_gpu_irq_quiesced, 1u, seq_cst);
	was_armed = os_atomic_xchg(&adreno_gpu_irq_armed, 0u, acq_rel) != 0u;
	was_attached = os_atomic_load(&adreno_gpu_irq_attached, acquire) != 0u;
	if (was_attached) {
		gic_v3_spi_mask(G8_GPU_IRQ_INTID);
	}

	{
#if !defined(HAKIOS_MMIO_TEST)
		boolean_t istate = ml_set_interrupts_enabled(FALSE);
#endif
		/* Drain any in-flight ISR or setup RBBM MMIO before returning or collapsing CX/GX. */
		locked = adreno_gpu_irq_lock_acquire(leaving);
		if (os_atomic_xchg(&adreno_gpu_irq_armed, 0u, acq_rel) != 0u) {
			was_armed = true;
		}
		if (os_atomic_load(&adreno_gpu_irq_attached, acquire) != 0u) {
			was_attached = true;
			gic_v3_spi_mask(G8_GPU_IRQ_INTID);
		}
		if (was_armed && g8_rbbm_irq_mmio_safe()) {
			/* Lock-free / sleep-free mask & clear only when CX is powered and GX AHB fence is open. */
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_MASK_W), 0u);
			wr(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W), G8_RBBM_INT_FENCE_MASK);
			hakios_barrier();
		}
		if (locked) {
			adreno_gpu_irq_lock_release();
		}
#if !defined(HAKIOS_MMIO_TEST)
		ml_set_interrupts_enabled(istate);
#endif
	}

	if (!leaving && was_attached && os_atomic_xchg(&adreno_gpu_irq_attached, 0u, acq_rel) != 0u) {
		/* Clean stop (other CPUs alive): detach SPI cleanly so re-attach never returns KERN_NAME_EXISTS. */
		gic_v3_spi_detach(G8_GPU_IRQ_INTID);
	}
	if (was_armed) {
		os_atomic_inc(&adreno_gpu_irq_seq, release);
		thread_wakeup(&adreno_gpu_fence_wake);
	}
}

void
hakios_gpu_irq_stats(uint64_t *irqs, uint64_t *wakes, uint64_t *fallbacks)
{
	if (irqs != NULL) {
		*irqs = os_atomic_load(&adreno_gpu_irq_count, relaxed);
	}
	if (wakes != NULL) {
		*wakes = os_atomic_load(&adreno_gpu_irq_wakes, relaxed);
	}
	if (fallbacks != NULL) {
		*fallbacks = os_atomic_load(&adreno_gpu_fallback_polls, relaxed);
	}
}

/*
 * Lock-free hardware-IRQ fence wait helper called OUTSIDE gGPULock by BoardGPU.cpp.
 * Returns true as soon as fence retires (either immediately, via hardware IRQ wake, or on a
 * bounded 16 ms safety-timeout poll fallback), or false when timeout_us elapses.
 */
bool
hakios_gpu_wait_fence(uint32_t fence, uint64_t timeout_us)
{
	const uint64_t max_timeout_us = 1000000ULL * (NSEC_PER_SEC / NSEC_PER_USEC);
	uint64_t began, delta_abs = 0, deadline;

	if (hakios_gpu_done(fence)) {
		return true;
	}
	if (timeout_us == 0) {
		return false;
	}
	if (timeout_us > max_timeout_us) {
		timeout_us = max_timeout_us;
	}
	began = mach_absolute_time();
	nanoseconds_to_absolutetime(timeout_us * NSEC_PER_USEC, &delta_abs);
	deadline = (began > UINT64_MAX - delta_abs) ? UINT64_MAX : (began + delta_abs);

	for (uint32_t iter = 0;; iter++) {
		uint64_t now = mach_absolute_time();
		uint64_t rem_ns = 0;

		if (hakios_gpu_done(fence)) {
			return true;
		}
		if (now >= deadline) {
			return false;
		}
		absolutetime_to_nanoseconds(deadline - now, &rem_ns);
		if (os_atomic_load(&adreno_gpu_irq_armed, acquire) != 0) {
			uint32_t seq_before = os_atomic_load(&adreno_gpu_irq_seq, acquire);
			uint32_t slice_us = (uint32_t)MIN(16000ull, MAX(50ull, rem_ns / NSEC_PER_USEC));

			assert_wait_timeout(&adreno_gpu_fence_wake, THREAD_UNINT, slice_us, NSEC_PER_USEC);
			if (hakios_gpu_done(fence) ||
			    os_atomic_load(&adreno_gpu_irq_seq, acquire) != seq_before) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				if (hakios_gpu_done(fence)) {
					os_atomic_inc(&adreno_gpu_irq_wakes, relaxed);
					return true;
				}
				continue;
			}
			wait_result_t wr = thread_block(THREAD_CONTINUE_NULL);
			bool irq_fired = os_atomic_load(&adreno_gpu_irq_seq, acquire) != seq_before;

			if (hakios_gpu_done(fence)) {
				if (wr == THREAD_TIMED_OUT || !irq_fired) {
					os_atomic_inc(&adreno_gpu_fallback_polls, relaxed);
				} else {
					os_atomic_inc(&adreno_gpu_irq_wakes, relaxed);
				}
				return true;
			}
			if (wr == THREAD_TIMED_OUT || !irq_fired) {
				os_atomic_inc(&adreno_gpu_fallback_polls, relaxed);
			}
		} else {
			uint32_t ask_us = iter < 8u ? 50u : iter < 16u ? 100u : 250u;
			uint32_t slice_us = (uint32_t)MIN((uint64_t)ask_us, MAX(10ull, rem_ns / NSEC_PER_USEC));

			sleep_us(slice_us);
		}
	}
}
static struct {
	uint64_t start, size;
} gpu_free[1024];                       /* the addresses not in use, in order */
static unsigned gpu_free_count;

/*
 * ---- the 3D core's addresses, and who owns them -------------------------------------------
 *
 * There is one address space for everything the 3D core reads and writes: context 0 of the
 * GPU's SMMU, 39 bits of it, three levels of 4K pages, made by step 18 (core_space above).
 * Below GPU_ADDRESSES_START the steps put their own blocks at constants of their own -- the
 * ring at 0x01000000, the microcode at 0x01100000, the scratch page at 0x01200000, the test's
 * target at 0x10000000 -- and those are constants and not allocations: there is one of each
 * for the whole run. From GPU_ADDRESSES_START up the addresses are handed out a buffer at a
 * time by hakios_gpu_address() out of gpu_free, which is this driver's whole allocator: a
 * list of what is not in use, lowest first, first fit, coalesced when given back.
 *
 * That division of labour is Linux's msm, not an invention here. There the kernel picks an
 * address out of a drm_mm when a buffer is first asked about and keeps it in the object until
 * the object goes (msm_gem_get_iova -> get_vma_locked), and userspace only asks:
 * MSM_INFO_GET_IOVA. Mesa's freedreno does exactly that and nothing else -- fd_bo_init_common
 * sets bo->iova from msm_bo_iova(), one GEM_INFO call per buffer -- so the kernel is the
 * allocator for both of this port's consumers and neither of them fights it.
 *
 * One thing to know before anything is built on these addresses: there is one space, so an
 * address is the same memory in every program. That is what makes an argument buffer possible
 * at all -- a buffer of addresses means something wherever it is read -- and it is also why
 * one program's shader can reach another's buffers by naming an address it was never given.
 * Nothing here can check an address a shader computes; only page tables of the client's own
 * could, and there is one context for everybody (space_on() above, context 0).
 *
 * boot-arg gpu_va:
 *   0 (the default)  as it has always been. Addresses packed one allocation after another,
 *                    and VA_START/VA_SIZE not answered.
 *   1                VA_START and VA_SIZE answered, and the space's state printed with the
 *                    other GPU numbers. Not one address changes.
 *   2               ... and a granule of addresses left unmapped after every buffer, so that a
 *                    read or a write that runs off the end of one buffer falls into nothing and
 *                    the SMMU says so with the address (space_faulted()) instead of landing
 *                    silently in whatever buffer was made next. This is for argument buffers
 *                    above all: there the GPU dereferences an address that a program wrote into
 *                    memory, and a wrong address is otherwise indistinguishable from wrong data.
 *                    Every address moves, so it is not the default.
 *
 * Why VA_START and VA_SIZE are behind the arg rather than always answered: in msm they mean
 * "this space is yours to place buffers in", and msm refuses them outright to a client that
 * does not have page tables of its own (adreno_gpu.c, adreno_get_param: -EINVAL when
 * ctx->aspace == gpu->aspace). Here every client is in the one context 0, so the honest
 * default is msm's refusal; with the arg they are answered as what they are here, which is
 * the range the kernel allocates out of -- a number to size a heap or maxBufferLength against,
 * not a licence to place anything. Nothing in Mesa is affected either way: freedreno asks
 * VA_SIZE only at drm version 9 and up (FD_VERSION_VA_SIZE), and components/metal/tools/mesa/darwin-drm says 1.7.
 */
uint32_t gpu_va;                        /* boot-arg gpu_va: 0 as before, 1 describe, 2 also guard */
#define GPU_ADDRESS_GRANULE     0x10000ull      /* what one allocation is rounded up to */
static uint64_t gpu_va_used;            /* addresses handed out and not given back */
static uint32_t gpu_va_live;            /* ... to how many buffers */
static unsigned gpu_va_holes;           /* the most entries of gpu_free ever in use at once */
static uint64_t gpu_va_lost;            /* given back, and gpu_free had no room to remember it */
static uint32_t gpu_va_refused;         /* allocations that found no run long enough */

/*
 * How many addresses a buffer of so many bytes takes. Both ends of the allocator use this, so
 * the guard is part of the allocation and not a hole left between two: a buffer given back
 * returns its guard with it and the free list coalesces exactly as it did without the arg.
 * A hole per live buffer would instead fill the 1024 entries and start losing addresses.
 */
static uint64_t
gpu_address_span(uint64_t size)
{
	uint64_t span = (size + (GPU_ADDRESS_GRANULE - 1)) & ~(GPU_ADDRESS_GRANULE - 1);

	return gpu_va >= 2 ? span + GPU_ADDRESS_GRANULE : span;
}

extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);       /* takes the clients' lock, then calls hakios_gpu_stop() */
static void gpu_block_stop(void);

/*
 * A run that ends in order -- its time is up, the host asks for the end, five fingers on the
 * screen, a halt: whoever is about to call loader_return() for one of these calls
 * hakios_adreno_stop() first, from a thread that may wait -- gives the GPU back as the steps'
 * own ending does, and the next kernel finds the GPU block as the phone's start leaves it. A
 * panic cannot: it leaves the GPU block running but quiet (hakios_adreno_quiesce()), and the
 * next kernel's step 4 takes it down (stale_stop()). Boot-arg adreno_dirty=1 makes every ending
 * a panic's in this respect, to see that work.
 */
void
hakios_gpu_stop(void)
{
	if (adreno_gpu_kept) {
		uint32_t waited = 0;

		adreno_gpu_kept = false;                       /* (nothing more is taken) */
		os_atomic_store(&adreno_gpu_committed_fence, 0u, release);
		adreno_gpu_irq_teardown(false);
		if (!gpu_gov_quiesce()) {               /* stop Gen8 DVFS thread before HFI_PREPARE_SLUMBER */
			printf("adreno: gpu_gov thread did not stop before shutdown; leaving GPU powered for stale_stop\n");
			return;
		}
		adreno_quiet = false;
		/*
		 * What the core has been given, it finishes first: told to slumber in the middle of a
		 * frame, the GMU may not answer. Half a second at the most; then its bus is halted
		 * for good, and its power switched off from here.
		 */
		if (os_atomic_load(&gen8_preempt_on, acquire)) {
			while (!gen8_preempt_all_done() && waited < 5000) {
				sleep_us(100);
				waited++;
			}
			if (!gen8_preempt_stop()) {
				printf("adreno: gen8 preemption thread did not stop before shutdown; leaving GPU powered for stale_stop\n");
				return;
			}
			adreno_core_stuck = !gen8_preempt_all_done();
		} else {
			while (!hakios_gpu_done(adreno_gpu_fence) && waited < 5000) {
				sleep_us(100);
				waited++;
			}
			adreno_core_stuck = !hakios_gpu_done(adreno_gpu_fence);
		}
		printf("adreno: the run is about to end: the GPU is given back (%s after %u us)\n",
		    adreno_core_stuck ? "STILL AT WORK" : "it had finished what it was given", 100 * waited);
		gpu_block_stop();
	}
}

void
hakios_adreno_stop(void)
{
	uint32_t dirty = 0;

	if (adreno_gpu_kept && !(PE_parse_boot_argn("adreno_dirty", &dirty, sizeof(dirty)) && dirty)) {
		HakiosGPUStop();
	}
}

bool
hakios_gpu_ready(void)
{
	return adreno_gpu_kept;
}

/*
 * The 3D core's clock now, as the SoC's frequency counter measures it, in MHz (28 ms, asleep); 0 when the GPU is
 * not up or its core has no power. For board/thermal.c's lines: the core's speed is the GMU's to set, and a GPU
 * slowed by heat is told apart from a slow frame only so.
 */
uint32_t
hakios_adreno_core_mhz(void)
{
	uint32_t hz;

	if (!adreno_gpu_kept || !adreno_core_is_on) {
		return 0;
	}
	if (is_gen8()) {
		return adreno_core_khz / 1000u;
	}
	hz = measure(GPUCC_DEBUG_GX_GFX3D);
	return hz == MEASURE_FAILED ? 0 : (hz + 500000) / 1000000;
}

/* Weak fallback for standalone driver tests without cpufreq.c; kernel links strong version from cpufreq.c. */
uint64_t hakios_cpufreq_activity_ages(void);
__attribute__((weak)) uint64_t
hakios_cpufreq_activity_ages(void)
{
	return ~0ull;
}

#define HAKIOS_PARAM_ACTIVITY_AGES      0x484b0001u

/* The answers to msm's GET_PARAM (Linux's adreno_get_param for this GPU; the numbers are msm_drm.h's). */
bool
hakios_gpu_parameter(uint32_t which, uint64_t *value)
{
	if (which == HAKIOS_PARAM_ACTIVITY_AGES) {
		*value = hakios_cpufreq_activity_ages();
		return true;
	}
	if (adreno_gpu_profile == NULL) { return false; }
	switch (which) {
	case 0x01:                              /* GPU_ID: none, the chip ID says it */
	case 0x08:                              /* PP_PGTABLE */
	case 0x09:                              /* FAULTS */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
	case 0x15:                              /* HAS_PRR */
	case 0x17:                              /* AQE */
		*value = 0;
		return true;
	case 0x06:                              /* GMEM_BASE */
		*value = is_gen8() ? 0x04000000ull : 0;
		return true;
	case 0x02:                              /* GMEM_SIZE */
		*value = (is_gen8() && gen8_gmem_bytes != 0) ? gen8_gmem_bytes : adreno_gpu_profile->gmem_bytes;
		return true;
	case 0x03:                              /* CHIP_ID, with the speed bin above it */
		*value = GPU_CHIP_ID | (uint64_t)adreno_speed_bin << 32;
		return true;
	case 0x04:                              /* MAX_FREQ */
		if (is_gen8() && adreno_gpu_profile->speed_count > 1) {
			*value = (uint64_t)adreno_gpu_profile->speeds[adreno_gpu_profile->speed_count - 1].khz * 1000ull;
		} else {
			*value = adreno_core_khz * 1000ull;
		}
		return true;
	case 0x05:                              /* TIMESTAMP */
		*value = mach_absolute_time();
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = adreno_gpu_profile->highest_bank_bit;
		return true;
	case 0x12:                              /* UBWC_SWIZZLE */
		*value = 6;
		return true;
	case 0x13:                              /* MACROTILE_MODE */
		*value = 1;
		return true;
	case 0x14:                              /* MSM_PARAM_UCHE_TRAP_BASE */
		*value = 0x0001fffffffff000ull;
		return true;
	case 0x0e:                              /* VA_START */
	case 0x0f:                              /* VA_SIZE */
		/*
		 * Addresses are ours to give, so without gpu_va these are refused, which is what
		 * Linux's msm does for a client that shares the GPU's own page tables. With the
		 * arg they say what the range the kernel allocates out of is -- see gpu_va above.
		 */
		if (gpu_va == 0) {
			return false;
		}
		*value = which == 0x0e ? GPU_ADDRESSES_START : gpu_va_size();
		return true;
	default:
		return false;
	}
}

/*
 * Addresses for a buffer of so many bytes; 0: none left. The address is the buffer's from here
 * until hakios_gpu_address_free(): nothing moves a live buffer, which is what userspace is
 * promised when it asks MSM_INFO_GET_IOVA once and keeps the answer (as freedreno does).
 */
uint64_t
hakios_gpu_address(uint64_t size)
{
	/*
	 * (a size of 0, or one within a granule of 2^64, made a span of 0: an address given and not taken from the free
	 * list, given again to the next buffer, and its free later a hole of nothing that made the real one's look freed twice)
	 */
	if (size == 0 || size > UINT64_MAX - 2 * GPU_ADDRESS_GRANULE) {
		gpu_va_refused++;
		return 0;
	}
	size = gpu_address_span(size);
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size >= size) {
			uint64_t address = gpu_free[i].start;

			gpu_free[i].start += size;
			gpu_free[i].size -= size;
			if (gpu_free[i].size == 0) {
				memmove(&gpu_free[i], &gpu_free[i + 1], (--gpu_free_count - i) * sizeof(gpu_free[0]));
			}
			gpu_va_used += size;
			gpu_va_live++;
			return address;
		}
	}
	gpu_va_refused++;
	return 0;
}

void
hakios_gpu_address_free(uint64_t address, uint64_t size)
{
	unsigned at;

	size = gpu_address_span(size);
	for (at = 0; at < gpu_free_count && gpu_free[at].start < address; at++) {
	}
	/* a range that overlaps one that is free already was given back twice: leave the list as it is, instead of merging it into nonsense */
	if ((at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size > address) ||
	    (at < gpu_free_count && address + size > gpu_free[at].start)) {
		printf("adreno: the addresses %#llx (%#llx bytes) are free already: not given back again\n", address, size);
		return;
	}
	gpu_va_used -= size;
	gpu_va_live--;
	if (at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size == address) {
		gpu_free[at - 1].size += size;
		if (at < gpu_free_count && address + size == gpu_free[at].start) {
			gpu_free[at - 1].size += gpu_free[at].size;
			memmove(&gpu_free[at], &gpu_free[at + 1], (--gpu_free_count - at) * sizeof(gpu_free[0]));
		}
	} else if (at < gpu_free_count && address + size == gpu_free[at].start) {
		gpu_free[at].start = address;
		gpu_free[at].size += size;
	} else if (gpu_free_count < sizeof(gpu_free) / sizeof(gpu_free[0])) {
		memmove(&gpu_free[at + 1], &gpu_free[at], (gpu_free_count++ - at) * sizeof(gpu_free[0]));
		gpu_free[at].start = address;
		gpu_free[at].size = size;
	} else {
		/*
		 * These addresses are lost: there is no room to remember the hole, and handing
		 * them out again without remembering would hand out somebody's live buffer. It
		 * is counted rather than passed over in silence, because a program that makes
		 * and frees buffers in an order that leaves 1024 holes loses address space
		 * steadily and nothing else would say so.
		 */
		gpu_va_lost += size;
	}
	if (gpu_free_count > gpu_va_holes) {
		gpu_va_holes = gpu_free_count;
	}
}

/*
 * What the 3D core's address space holds, for whoever prints the GPU's numbers (gpu_va=1).
 * `largest` is the longest run of addresses still free -- what the biggest buffer that can
 * still be made is bounded by -- and `most` is the most holes there have ever been at once,
 * which is the distance to the one way this allocator fails: at 1024 it starts losing them.
 */
void
hakios_gpu_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most, uint64_t *lost,
    uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size > *largest) {
			*largest = gpu_free[i].size;
		}
	}
	*used = gpu_va_used;
	*live = gpu_va_live;
	*holes = gpu_free_count;
	*most = gpu_va_holes;
	*lost = gpu_va_lost;
	*refused = gpu_va_refused;
}

/*
 * One 4K page of ours at an address of the 3D core's; after the last of a buffer's, hakios_gpu_mapped(). A page the
 * kernel does not manage (not memory it hands out: a carve-out, or a device's registers) is said, the first few of a
 * run: a 3D core writing where no memory answers would stop the bus behind it, every core of the SoC with it.
 */
extern boolean_t pmap_valid_page(ppnum_t pn);
static unsigned gpu_unmanaged_said;

bool
hakios_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (gpu_unmanaged_said < 8 && !pmap_valid_page((ppnum_t)(phys >> PAGE_SHIFT))) {
		gpu_unmanaged_said++;
		printf("adreno: gpu: %#llx mapped to %#llx%s, a page the kernel does not manage\n", address, phys,
		    read_only ? " (read only)" : "");
	}
	return space_map(&adreno_core_space, address, phys, adreno_pte_core() | (read_only ? PTE_READ_ONLY : 0));
}

void
hakios_gpu_mapped(void)
{
	space_commit(&adreno_core_space);
}

static bool gpu_unmap_pending;

void
hakios_gpu_unmap_defer(uint64_t address, uint64_t size)
{
	if (size == 0) {
		return;
	}
	for (uint64_t offset = 0; offset < size; offset += 4096) {
		space_map(&adreno_core_space, address + offset, 0, 0);
	}
	gpu_unmap_pending = true;
}

bool
hakios_gpu_unmap_flush(void)
{
	uint32_t context;

	if (!gpu_unmap_pending && adreno_core_space.retire_head < 0) {
		return true;
	}
	context = adreno_smmu_context(&adreno_core_space);
	space_commit(&adreno_core_space);
	if (!adreno_gpu_kept) {
		space_reclaim_retired(&adreno_core_space);
		gpu_unmap_pending = false;
		return true;            /* (the GPU given back: its SMMU context is off, and its registers not to be touched) */
	}
	wr(adreno_smmu.base + context + SMMU_CB_TLBIASID, adreno_core_space.context);
	wr(adreno_smmu.base + context + SMMU_CB_TLBSYNC, 1);
	/* (the pages go back to the system once this returns: what the TLB held of them is gone first, 10 ms at most) */
	for (int i = 0; i < 1000 && (rd(adreno_smmu.base + context + SMMU_CB_TLBSTATUS) & 1); i++) {
		spin_us(10);
	}
	if (rd(adreno_smmu.base + context + SMMU_CB_TLBSTATUS) & 1) {
		printf("adreno: gpu: the SMMU's TLB did not say it had forgotten unmapped batch: the 3D core may yet reach them, and they "
		    "stay its own\n");
		return false;
	}
	space_reclaim_retired(&adreno_core_space);
	gpu_unmap_pending = false;
	return true;
}

bool
hakios_gpu_unmap(uint64_t address, uint64_t size)
{
	hakios_gpu_unmap_defer(address, size);
	return hakios_gpu_unmap_flush();
}

/* Memory that the 3D core and a program see without this processor's cache in between: out of that cache. */
void
hakios_gpu_to_memory(void *start, uint64_t size)
{
	adreno_to_memory((vm_offset_t)start, size);
}

/*
 * gpu_fair_ms (iokit/Kernel/BoardGPU.cpp): every program but the window server submits once its last submission is done
 * or that many milliseconds have gone by. 30 by default: Maps panned, A/B in one boot (26.11, fair2/fair3), 60.5 -> 65.2
 * frames a second at 2x samples and 42 -> 50.5 at 4x, the frames over 34 ms 52-61 -> 1-9 a stretch -- Maps handed the
 * GPU frame after frame, 71 a second where the window server showed 54, each of the window server's waiting ~30 ms behind
 * them. Boot-arg gpu_fair_ms=N sets it (0: off); sysctl kern.hakios.gpu_fair_ms changes it in a run.
 */
uint32_t hakios_gpu_fair_ms = 30;
SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_fair_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_fair_ms, 0,
    "every program but the window server waits for its last GPU submission, at most this many ms (0: off)");

/*
 * The GPU's programs' buffers given back and kept for the next of the same size (iokit/Kernel/BoardGPU.cpp, struct
 * gpu_kept) are let go once given back longer than this many seconds ago (0: only when their program asks again, as
 * before); sysctl kern.hakios.gpu_kept_seconds. And what every program holds, a line each: sysctl kern.hakios.gpu_memory.
 */
uint32_t hakios_gpu_kept_seconds = 30;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_kept_seconds, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_kept_seconds, 0,
    "a GPU buffer kept for its program is let go this many seconds after it was given back (0: never so)");

uint32_t hakios_gpu_trim_low = 12;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_trim_low, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_trim_low, 0,
    "memorystatus_level percentage below which GPU spare/kept caches soft-trim to mild floor (critical drain at <5%)");

uint32_t hakios_gpu_spare_resume = 16;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_spare_resume, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_spare_resume, 0,
    "memorystatus_level percentage at or above which paused GPU spare refill resumes");

extern int hakios_gpu_memory_report(char *out, size_t room);

static int
sysctl_gpu_memory SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	const size_t room = 16384;
	char *text = kalloc_data(room, Z_WAITOK | Z_ZERO);
	int n, error;

	if (text == NULL) {
		return ENOMEM;
	}
	n = hakios_gpu_memory_report(text, room);
	error = SYSCTL_OUT(req, text, (size_t)n + 1);
	kfree_data(text, room);
	return error;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, gpu_memory, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_gpu_memory, "A",
    "what each program of the GPU holds: its own buffers, the surfaces it draws into, what it keeps; and the surfaces");

/* How far the 3D core has got. */
bool
hakios_gpu_done(uint32_t fence)
{
	const uint32_t at = os_atomic_load(&gen8_preempt_on, acquire) ? G8_RING_FENCE_AT(fence & 1u) : GPU_FENCE_AT;
	volatile uint32_t *word = (volatile uint32_t *)(adreno_core_scratch.memory + at);

	adreno_to_memory((vm_offset_t)word, 4);
	return (int32_t)(*word - fence) >= 0;
}

uint32_t
hakios_gpu_last(void)
{
	return adreno_gpu_fence;
}

uint32_t
hakios_gpu_committed(void)
{
	return os_atomic_load(&adreno_gpu_committed_fence, acquire);
}

/*
 * How long (ms) the 3D core has had unfinished work without any fence advancing; 0 when idle or
 * not kept. Called by BoardGPU::gpuWait() and hakios_gpu_submit() under gGPULock so short client
 * waits (e.g. Turnip 100 ms polls) still detect a stuck core after GPU_STUCK_MS (3 s).
 */
uint64_t
hakios_gpu_stuck_ms(void)
{
	static uint64_t since;
	static uint32_t seen;
	uint32_t done;
	bool idle;
	uint64_t now = mach_absolute_time(), ns = 0;

	if (!adreno_gpu_kept || adreno_core_scratch.memory == 0) {
		return 0;
	}
	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		done = g8_scratch_word(G8_RING_FENCE_AT(0)) + g8_scratch_word(G8_RING_FENCE_AT(1));
		idle = gen8_preempt_all_done();
	} else {
		done = g8_scratch_word(GPU_FENCE_AT);
		idle = adreno_gpu_fence == 0 || (int32_t)(done - adreno_gpu_fence) >= 0;
	}
	if (done != seen || since == 0 || idle) {
		seen = done;
		since = now;
		return 0;
	}
	absolutetime_to_nanoseconds(now - since, &ns);
	return ns / NSEC_PER_MSEC;
}

/* The core is to write down what time it is: at one end of submission `fence`. */
void
adreno_ring_time(uint32_t fence, uint32_t end)
{
	const uint32_t counter = is_gen8() ? G8_CP_ALWAYS_ON_COUNTER : CP_ALWAYS_ON_COUNTER;

	adreno_ring_command(CP_REG_TO_MEM, 3);
	adreno_ring(counter | 2u << 18 | 1u << 30);       /* two words, a 64-bit register */
	adreno_ring(CORE_SCRATCH_ADDRESS + GPU_TIMES_AT + 16 * (fence % GPU_TIMES) + 8 * end);
	adreno_ring(0);
}

/* Add up the times of the submissions the core has finished since this was last done. */
void
adreno_gpu_times(void)
{
	static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };     /* (19.2 ticks a microsecond) */

	if (adreno_core_scratch.memory == 0) {
		return;
	}
	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		gen8_preempt_times(under);
		return;
	}
	volatile uint64_t *times = (volatile uint64_t *)(adreno_core_scratch.memory + GPU_TIMES_AT);
	uint32_t done;

	adreno_to_memory(adreno_core_scratch.memory, 4096);
	done = *(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT);
	if (done - gpu_timed > GPU_TIMES) {
		gpu_timed = done - GPU_TIMES;           /* (the older ones have been written over) */
	}
	while (gpu_timed != done) {
		uint32_t slot = ++gpu_timed % GPU_TIMES;

		if (gpu_timed != 0 && times[2 * slot + 1] > times[2 * slot]) {
			uint64_t ticks = times[2 * slot + 1] - times[2 * slot];
			uint64_t end_us = times[2 * slot + 1] * 10ull / 192ull;
			unsigned by = 0;

			if (gpu_log) {
				/* "tl: q FENCE took US from US": what the core spent on that submission, and when it began by the
				 * GPU's always-on counter (19.2 MHz, as the processor's; from another origin, some 21525 s from mach
				 * time on redwood, so against iokit/Kernel/BoardGPU.cpp's tl: Q, when it was given, the gaps
				 * between submissions are what compare) */
				hakios_tl("tl: q %u took %llu from %llu\n", gpu_timed, ticks * 10 / 192, times[2 * slot] * 10 / 192);
			}

			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			adreno_gpu_timed_by[by]++;
			adreno_gpu_ticks += ticks;
			os_atomic_add(&adreno_gpu_total_ticks, ticks, relaxed);
			adreno_gpu_timed_count++;
			gpu_gov_note_frame_us_at((uint32_t)MIN(0xffffffffull, ticks * 10ull / 192ull), end_us);
		}
	}
}

/*
 * Drain newly retired hardware GPU submission timestamps immediately (called under gGPULock
 * from BoardGPU::gpuWait() on fence completion so gpu_gov sees real-time frame GPU work
 * within < 1 ms instead of waiting for the next submit or 5 s stats summary).
 */
uint32_t
hakios_gpu_drain_times(void)
{
	uint32_t before;

	if (!adreno_gpu_kept || adreno_core_scratch.memory == 0) {
		return 0u;
	}
	before = adreno_gpu_timed_count;
	adreno_gpu_times();
	return adreno_gpu_timed_count - before;
}

/*
 * How long the 3D core has worked since this was last asked, on how many submissions, and how
 * many of those took it under 0.1, 0.25, 0.5, 1, 2, 4 milliseconds and longer.
 */
void
hakios_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	adreno_gpu_times();
	*microseconds = adreno_gpu_ticks * 10 / 192;
	*submissions = adreno_gpu_timed_count;
	memcpy(by, adreno_gpu_timed_by, sizeof(adreno_gpu_timed_by));
	bzero(adreno_gpu_timed_by, sizeof(adreno_gpu_timed_by));
	adreno_gpu_ticks = 0;
	adreno_gpu_timed_count = 0;
}

/*
 * Whether the 3D core's half (GX) has power and its clock, by the GMU's word for it (the CX half, ours for the whole run):
 * Linux's a6xx_gmu_gx_is_on(). A register of the 3D core read or written while GX has neither is a bus access nobody
 * answers, and that does not stop at the core that made it -- the register bus behind it stops, and with it every core
 * of the SoC, the loader's too, without a word. So every register of the 3D core touched after the steps is touched
 * only once this has said yes; the first no is said, with what the GMU and the core's power switch say, and the GPU is
 * then given nothing more (gpu_gx_lost; nor is it looked at or halted when it is given back). It is a guard, not the
 * cause of the runs that stop dead on a submission never seen done (darwin/tools/gpuhang.py): one did, at 550 MHz,
 * with it in place and never having said no.
 */

static bool
gx_on(const char *when)
{
	uint32_t status;

	if (adreno_gpu_gx_lost) {
		return false;
	}
	if (is_gen8()) {
		return gen8_gx_on(when);
	}
	status = rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS);
	if ((status & 0xc0) == 0) {
		return true;
	}
	/* (a moment's gap -- the GMU's own clock gating, if it does that -- is waited out, 50 ms at most, and said) */
	for (int i = 0; i < 5000; i++) {
		uint32_t again;

		spin_us(10);
		again = rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS);
		if ((again & 0xc0) == 0) {
			printf("adreno: gpu: the 3D core was without power or clock for a moment (%s, submission %u): sptprac %#x, "
			    "back after %d us\n", when, adreno_gpu_fence, status, 10 * (i + 1));
			return true;
		}
	}
	adreno_gpu_gx_lost = true;
	printf("adreno: gpu: THE 3D CORE HAS LOST ITS POWER OR CLOCK (%s, submission %u, the core has done %u): sptprac %#x "
	    "(bit 6 power, 7 clock), gx_gdscr %#x, rpmh_power_state %#x, cx_busy %#x, gmu2host %#x, fence status %#x, fw_init "
	    "%#x: nothing of it is touched again, nothing more is given it\n", when, adreno_gpu_fence,
	    *(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT), status, rd(adreno_gpucc.base + GPUCC_GX_GDSCR),
	    rd(adreno_gmu.base + GMU_RPMH_POWER_STATE), rd(adreno_gmu.base + GMU_AO_GPU_CX_BUSY_STATUS), rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO),
	    rd(adreno_gmu.base + GMU_AHB_FENCE_STATUS), rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT));
	return false;
}

/*
 * Command buffers for the 3D core to run, in order: each an address and a count of words. As
 * Linux's a6xx_submit puts them in the ring. Returns the submission's number; 0: the ring is
 * full and the core is not reading it.
 */
uint32_t
hakios_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	const uint32_t overhead = is_gen8() ? 64u : 26u;
	uint32_t wanted, room = 0, saved_ring_at, saved_fence;

	if (count > (RING_WORDS - overhead - 1u) / 4u) {
		return 0;               /* (more than the ring holds: avoids wrap and ensures room < RING_WORDS) */
	}
	wanted = overhead + 4u * count;

	/*
	 * (the run is ending, or has given the GPU back: its core has no power, and a register of it would hang the bus. The
	 * caller holds the lock hakios_gpu_stop() is called under, so what it sees here stays so until it lets go; a
	 * submission that looked before taking the lock -- BoardGPU.cpp's externalMethod -- is turned away here.)
	 */
	if (!adreno_gpu_kept || !gx_on("a submission")) {
		return 0;
	}
	(void)hakios_gpu_stuck_ms();
	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		return gen8_submit_rings(addresses, words, count);
	}

	for (int i = 0; i < 20000; i++) {
		uint32_t rptr = is_gen8() ? g8_scratch_word(G8_RPTR_AT(0)) : rd(adreno_gpu.base + CP_RB_RPTR);

		room = (rptr + RING_WORDS - adreno_ring_at - 1) % RING_WORDS;
		if (room >= wanted) {
			break;
		}
		sleep_us(100);
	}
	if (room < wanted) {
		return 0;
	}
	adreno_gpu_times();
	saved_ring_at = adreno_ring_at;
	saved_fence = adreno_gpu_fence;
	if (++adreno_gpu_fence == 0) {
		adreno_gpu_fence = 1;
	}
	if (is_gen8()) {
		gen8_emit_single_submit(addresses, words, count, adreno_gpu_fence);
	} else {
		adreno_ring_time(adreno_gpu_fence, 0);
		adreno_ring_command(CP_EVENT_WRITE, 1);
		adreno_ring(EVENT_INVALIDATE_DEPTH);
		adreno_ring_command(CP_EVENT_WRITE, 1);
		adreno_ring(EVENT_INVALIDATE_COLOR);
		for (uint32_t i = 0; i < count; i++) {
			adreno_ring_command(CP_INDIRECT_BUFFER, 3);
			adreno_ring((uint32_t)addresses[i]);
			adreno_ring((uint32_t)(addresses[i] >> 32));
			adreno_ring(words[i]);
		}
		if (adreno_gpu_exact) {
			adreno_ring_command(CP_WAIT_FOR_IDLE, 0);      /* the time is the pipeline's, not the command processor's, which is ahead of it */
		}
		adreno_ring_time(adreno_gpu_fence, 1);
		adreno_ring_register(CP_SCRATCH_REG2, adreno_gpu_fence);
		adreno_ring_command(CP_EVENT_WRITE, 4);
		adreno_ring(EVENT_CACHE_FLUSH);
		adreno_ring(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT);
		adreno_ring(0);
		adreno_ring(adreno_gpu_fence);
	}
	if (!ring_send()) {
		printf("adreno: gpu: Gen8 WPTR fenced write failed for submission %u: rolling back ring %u -> %u\n", adreno_gpu_fence,
		    adreno_ring_at, saved_ring_at);
		adreno_ring_at = saved_ring_at;
		adreno_gpu_fence = saved_fence;
		return 0;
	}
	os_atomic_store(&adreno_gpu_committed_fence, adreno_gpu_fence, release);
	os_atomic_store(&adreno_gpu_last_submit_at, mach_absolute_time(), release);
	os_atomic_inc(&adreno_gpu_submit_seq, release);
	gpu_gov_signal();
	return adreno_gpu_fence;
}

/* where the command processor is in its two levels of command buffers (the GPU's addresses; 0: in none) */
void
hakios_gpu_ib(uint64_t ib[2])
{
	if (!adreno_gpu_kept || !gx_on("where the command processor is")) {
		ib[0] = ib[1] = 0;
		return;
	}
	if (is_gen8()) {
		gen8_gpu_ib(ib);
		return;
	}
	ib[0] = rd(adreno_gpu.base + CP_IB1_REM_SIZE) != 0 ? (uint64_t)rd(adreno_gpu.base + CP_IB1_BASE + 4) << 32 | rd(adreno_gpu.base + CP_IB1_BASE) : 0;
	ib[1] = rd(adreno_gpu.base + CP_IB2_REM_SIZE) != 0 ? (uint64_t)rd(adreno_gpu.base + CP_IB2_BASE + 4) << 32 | rd(adreno_gpu.base + CP_IB2_BASE) : 0;
}

/* A submission does not come back: what the 3D core and its SMMU context say. */
void
hakios_gpu_report(const char *why)
{
	uint32_t context = adreno_smmu_context(&adreno_core_space);

	if (!adreno_gpu_kept) {
		printf("adreno: gpu: %s: the GPU has been given back: nothing of it is read\n", why);
		return;
	}
	if (!gx_on(why)) {
		return;
	}
	if (is_gen8()) {
		gen8_gpu_report(why, context);
		return;
	}

	printf("adreno: gpu: %s: submission %u is the last, the core has done %u; ring: read up to %u, written up to %u; status "
	    "%#x, interrupts %#x; command processor: fault %#x, interrupts %#x, protection %#x\n", why, adreno_gpu_fence,
	    *(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT), rd(adreno_gpu.base + CP_RB_RPTR), adreno_ring_at,
	    rd(adreno_gpu.base + RBBM_STATUS), rd(adreno_gpu.base + RBBM_INT_0_STATUS), rd(adreno_gpu.base + CP_HW_FAULT),
	    rd(adreno_gpu.base + CP_INTERRUPT_STATUS), rd(adreno_gpu.base + CP_PROTECT_STATUS));
	printf("adreno: gpu:   in the first command buffer at %#llx, %u words to go; in the second at %#llx, %u to go\n",
	    (uint64_t)rd(adreno_gpu.base + CP_IB1_BASE + 4) << 32 | rd(adreno_gpu.base + CP_IB1_BASE), rd(adreno_gpu.base + CP_IB1_REM_SIZE),
	    (uint64_t)rd(adreno_gpu.base + CP_IB2_BASE + 4) << 32 | rd(adreno_gpu.base + CP_IB2_BASE), rd(adreno_gpu.base + CP_IB2_REM_SIZE));
	adreno_step = 0;
	if (adreno_space_faulted(&adreno_core_space)) {
		wr(adreno_smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);    /* so that the next one shows */
	}
}

/*
 * boot-arg gpu_recover=1: the 3D core is put back where step 20 and step 21 left it, and
 * everything it had been given is given up, so that the next submission is its own again.
 * Returns whether that worked; without the boot-arg, false at once and nothing is touched.
 *
 * Why it is worth doing: one submission the core never finishes otherwise costs the rest of the
 * run. gpuWait() (iokit/Kernel/BoardGPU.cpp) stops waiting for good after the first such
 * submission, and from then on every wait says at once that the GPU is not done -- so every
 * later submission "succeeds" and writes nothing, which reads like a measurement and is not
 * one. With this, a core that hangs costs one submission.
 *
 * What is done, and who says so (Linux, drivers/gpu/drm/msm/adreno/a6xx_gpu.c unless said
 * otherwise):
 *
 *   - the command processor is halted first, so that nothing more of the ring is fetched while
 *     the rest of this happens (a6xx_recover: "Halt SQE first", cp_sqe_cntl = 3; step 20 starts
 *     it with 1, and bit 0 is what runs it);
 *   - the GMU is told to keep the core powered whatever it makes of what follows (Linux sets
 *     the same word when its hang interrupt is about to look at a core that has stopped:
 *     a6xx_fault_detect_irq. Nothing has set it here, there being no interrupt of ours);
 *   - what the core has under way on the bus is let finish and nothing new is taken
 *     (a6xx_bus_clear_pending_transactions with gx_off, which a6xx_recover calls before it
 *     pulls the reset line: core_bus_halt(true) here, which also halts the core's own side);
 *   - the reset line of the core's own half (GX) is pulled and let go (a6xx_gpu_sw_reset, whose
 *     timings and read in between these are: the line is held for 100 us). Everything that was
 *     wedged is in that half -- the shader cores, the depth and colour pipeline, the caches,
 *     the command processor. The CX half is not reset, so the SMMU keeps its tables and the
 *     core's memory stays where it was mapped; nothing of ours has to be made again;
 *   - the ring is put back to where the core says it reads from, with nothing to read;
 *   - and the core is started again exactly as the steps start it: step 20's registers, its
 *     command processor, "initialize"; then step 21, out of secure mode and a word written to
 *     memory on command, which is that step's own proof that the core does as it is told. The
 *     zap shader stays where TrustZone put it -- Linux does not load it again either
 *     (a6xx_zap_shader_init keeps a flag) and asks the core to leave secure mode after every
 *     reset just the same.
 *
 * Not Linux's, and the reason this is behind a boot-arg: Linux never lets go of that reset line
 * on a part whose GMU runs firmware of its own. a6xx_recover() does the reset only for the a6xx
 * parts whose "GMU" is a wrapper with no firmware; on a part like this one it takes the whole
 * CX half's power away instead and starts from nothing, because its GMU is set up afresh every
 * time the GPU is woken. The one place Linux resets GX on a part with a real GMU is
 * a6xx_gmu_force_off() (a6xx_gmu.c), and there it pulls the line and leaves it pulled -- the CX
 * half is about to lose power anyway. Here the GMU is set up once, by steps 15 to 17, and never
 * spoken to again, so there is nothing of its state that a submission depends on; but whether a
 * GMU that was told none of this goes on believing it owns a core that has just been reset is a
 * question the phone answers, not the sources. So: with the boot-arg left out, none of this
 * runs and a wedge costs the run, exactly as before.
 *
 * Steps 20 and 21 are called as they are rather than copied, so that there is one list of the
 * core's registers and not two. That costs their two cx_ready() calls, which measure the
 * register bus's clock (some 28 ms each) and leave `quiet` false, so the recovery says every
 * register it writes. Once per hang, that is evidence rather than noise.
 */
bool
hakios_gpu_recover(void)
{
	uint32_t fence_status;

	if (!adreno_gpu_kept || !gpu_recover || adreno_gpu_gx_lost) {
		return false;
	}
	if (is_gen8()) {
		printf("adreno: gpu: Gen8 online SW reset recovery is not supported; leaving GPU halted\n");
		return false;
	}
	if (gpu_recoveries >= GPU_RECOVERIES) {
		printf("adreno: gpu: the 3D core has been recovered %u times in this run already: no more\n", gpu_recoveries);
		return false;
	}
	gpu_recoveries++;
	adreno_step = 0;                               /* (the steps are over: no line of theirs waits for the loader any more) */
	adreno_newest_step = ~0u;

	wr(adreno_gpu.base + CP_SQE_CNTL, 3);
	wr(adreno_gmu.base + GMU_PWR_COL_KEEPALIVE, 1);
	if (!adreno_core_bus_halt(true)) {
		/* (a reset pulled while the bus still has the core's transactions under way leaves the SMMU waiting for good) */
		printf("adreno: gpu: the core's bus did not say it had halted: not reset, the GPU is not waited for again\n");
		wr(adreno_gmu.base + GMU_PWR_COL_KEEPALIVE, 0);        /* (so that the slumber at the end is not refused for it) */
		return false;
	}
	wr(adreno_gpu.base + RBBM_SW_RESET_CMD, 1);
	rd(adreno_gpu.base + RBBM_SW_RESET_CMD);       /* (Linux reads it back and waits, to be sure of the order) */
	sleep_us(101);
	wr(adreno_gpu.base + RBBM_SW_RESET_CMD, 0);
	rd(adreno_gpu.base + RBBM_SW_RESET_CMD);
	sleep_us(1);
	/*
	 * Whatever the GMU dropped of writes of ours while the core was wedged is forgotten, and its
	 * fence is put back where it lets them through -- Linux does both before it resets a core
	 * (a6xx_gmu_force_off, a6xx_gmu.c; nothing here has ever written the fence's control word, so
	 * zero is what it already holds). A fence gone to dropping writes would swallow every
	 * register step 20 writes below, silently, and the failure would then read as a core that
	 * does not start rather than as writes that never arrived. Hence also the status word in the
	 * line below: its bits are exactly those writes.
	 */
	fence_status = rd(adreno_gmu.base + GMU_AHB_FENCE_STATUS);
	wr(adreno_gmu.base + GMU_AHB_FENCE_STATUS_CLR, 7);
	wr(adreno_gmu.base + GMU_AO_AHB_FENCE_CTRL, 0);
	/*
	 * Where the ring stands is the core's word for it: a position left over from before would
	 * have it fetch words it has run already, or words of a submission that is being given up.
	 * The two positions are made equal, whatever it says, so there is nothing to fetch until
	 * something is submitted; step 20 then writes the ring's address and size again itself.
	 */
	adreno_ring_at = adreno_ring_sent = rd(adreno_gpu.base + CP_RB_RPTR) % RING_WORDS;
	wr(adreno_gpu.base + CP_RB_WPTR, adreno_ring_at);
	wr(adreno_gpu.base + RBBM_INT_CLEAR_CMD, rd(adreno_gpu.base + RBBM_INT_0_STATUS));    /* so that what is reported next is this core's */
	printf("adreno: gpu: the 3D core's half has been reset: status %#x, interrupts %#x, ring at %u; the GMU sees it busy: "
	    "%#x, and powered: %#x (bits 6 and 7 clear); it had dropped writes of ours: %#x\n", rd(adreno_gpu.base + RBBM_STATUS),
	    rd(adreno_gpu.base + RBBM_INT_0_STATUS), adreno_ring_at, rd(adreno_gmu.base + GMU_AO_GPU_CX_BUSY_STATUS),
	    rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS), fence_status);

	if (!step_core_start() || !step_core_commands()) {
		printf("adreno: gpu: THE 3D CORE DOES NOT TAKE COMMANDS AGAIN after the reset: it is given up for this run, as it "
		    "would have been without gpu_recover=1\n");
		wr(adreno_gmu.base + GMU_PWR_COL_KEEPALIVE, 0);
		adreno_quiet = true;
		return false;
	}
	wr(adreno_gmu.base + GMU_PWR_COL_KEEPALIVE, 0);
	adreno_quiet = true;                           /* (cx_ready() measures a clock, and measure_quietly() ends by clearing this) */

	/*
	 * And everything the core had been given is given up: the word by which it says how far it
	 * has got is set to the last submission's number, so that every wait outstanding ends. The
	 * submission that hung, and whatever was behind it in the ring, did not run and now never
	 * will; calling them done is what Linux does with the ring's fence when it recovers
	 * (msm_gpu.c, recover_worker: "advance the fence by one more to clear the faulting
	 * submit"), and it is the only answer that lets the waiters go. Their times go with them:
	 * a submission that did not run is not counted among those the core worked on.
	 */
	bzero((void *)adreno_core_scratch.memory, 4096);
	*(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT) = adreno_gpu_fence;
	adreno_to_memory(adreno_core_scratch.memory, 4096);
	gpu_timed = adreno_gpu_fence;
	printf("adreno: gpu: THE 3D CORE IS RECOVERED (%u time%s in this run); submissions up to %u are given up as done\n",
	    gpu_recoveries, gpu_recoveries == 1 ? "" : "s", adreno_gpu_fence);
	return true;
}

/* ---- all of it together ---------------------------------------------------------------------------- */

static bool(*const steps[])(void) = {
	step_outside, step_fuses, step_gpucc, step_cx_power, step_clocks, step_first_words, step_rscc, step_smmu,
	step_smmu_context, step_gmu_memory, step_trustzone, step_zap_signature, step_gmu_space, step_gmu_firmware,
	step_gmu_start, step_gmu_queues, step_core_power, step_core_space, step_zap_load, step_core_start, step_core_commands,
	step_frame,
};
#define STEPS                   ((uint32_t)(sizeof(steps) / sizeof(steps[0])))

/* ---- beside the steps: how warm the GPU is ------------------------------------------------------------------ */

/*
 * The SoC's temperature sensors report by themselves, in a block that is always on (dt: tsens1,
 * whose readings are at 0xc265000; Linux's tsens-v2.c): a status word a sensor, the last reading
 * in its low 12 bits, signed, in tenths of a degree, and bit 21 when there is one. Sensors 1 and
 * 2 sit at the GPU (dt: gpuss-0, gpuss-1). Read, never written: once a minute while the GPU is
 * kept, for the line beside the kernel's line about memory (osfmk/arm64/loader_return.c). A
 * sensor caught between two readings has none for a moment and is asked again; one that still
 * has none is put down as -273.0.
 */
static struct block tsens = { "tsens1", 0, 0x200 };                     /* soc: adreno { } tsens; 0: none to read */
#define TSENS_STATUS(sensor)    (0xa0 + 4 * (sensor))
#define TSENS_VALID             (1u << 21)

void
hakios_adreno_minute(void)
{
	int32_t tenths[2];

	if (!adreno_gpu_kept || tsens.phys == 0) {
		return;
	}
	adreno_need(&tsens);
	for (unsigned i = 0; i < 2; i++) {
		tenths[i] = -2730;
		for (unsigned again = 0; again < 16 && tenths[i] == -2730; again++) {
			uint32_t status = rd(tsens.base + TSENS_STATUS(1 + i));

			if (status & TSENS_VALID) {
				tenths[i] = (int32_t)(status << 20) >> 20;
			}
		}
	}
	if (is_gen8() && gpu_ifpc != 0 && adreno_gmu.base != 0) {
		gen8_adreno_minute(tenths);
		return;
	}
	printf("adreno: the GPU's sensors read %d.%d and %d.%d degrees; its clock is set to %u MHz\n", tenths[0] / 10,
	    tenths[0] % 10 < 0 ? -(tenths[0] % 10) : tenths[0] % 10, tenths[1] / 10,
	    tenths[1] % 10 < 0 ? -(tenths[1] % 10) : tenths[1] % 10, adreno_core_khz / 1000);
}

/* ---- beside the steps: what the firmware left the display doing (boot-arg display_probe=1) ---------------- */

/*
 * The panel is a DSI video panel (dt: qcom,mdss_dsi_m20_36_02_0a_dsc_vid: 1080 x 2400 at 120
 * frames a second, 2432 lines with the porches; or at 60 with a longer vertical front porch):
 * the display controller sends it the framebuffer over and over at the rate of its timing
 * registers, which nobody has touched since the firmware. This reads them. Each read is behind
 * a check that what it reads has its clock: the bus clock of the display's clock controller (by
 * GCC, which answers always; the firmware leaves it off, Linux keeps it on always, and so it is
 * turned on here: one write), in that controller the display block's power switch and the bus
 * clock of its registers (the firmware set the panel going and took that clock away again; it
 * is turned on here: the other write, and the last), then the timing of the interface the panel
 * hangs on (Linux's dpu_hw_intf.c has the registers' meaning) and its two counters, read twice a
 * known time apart: how many frames a second the panel is really sent. Neither clock is turned
 * off again. Every access is announced and waited for (adreno_pause), as in the newest step.
 *
 * Seen: 476 clocks a line (360 of them picture: the panel takes it compressed three to one),
 * 2432 lines a frame of which 2400 are shown, and 119.93 frames a second: the panel runs in
 * its 120 Hz mode, whatever is put into the framebuffer 60 times a second. The two counters
 * count although the register that enables them reads 0; the line counter goes from 0 to 2431,
 * 429 lines in 1.47 ms. (The first clock is found off again by the next kernel.)
 */
static struct block dispcc = { "dispcc", 0, 0x20000 };                  /* soc: clocks { } dispcc */
static struct block disp_intf;                                          /* the interface the panel hangs on */
#define GCC_DISP_AHB_CBCR       (hakios_board()->clocks.gcc_disp_ahb_cbcr)      /* gcc_disp_ahb_clk */
/*
 * Where the clocks and the panel's interface are differs between SoCs (on shima the DSI interfaces are
 * intf1 and intf2 at 0x6b800 and 0x6c000 in the display block; yupik has its one elsewhere), so it is
 * the board's data: its soc.dtsi, clocks { } and display { } intf1.
 */
struct display_layout {
	uint32_t core_gdscr, pclk0_cbcr, mdp_cbcr, ahb_cbcr;
	uint32_t intf_page, intf_at;                    /* the interface's page, and its registers within it */
};
/* the board's (board/board.h: clocks { } and display { } of its SoC's file), once display_layout_known() has said yes */
static struct display_layout display_of_board;
static const struct display_layout *display = &display_of_board;

static bool
display_layout_known(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL || board->display.intf == 0 || board->clocks.dispcc == 0) {
		return false;
	}
	adreno_gcc.phys = board->clocks.gcc;
	dispcc.phys = board->clocks.dispcc;
	display_of_board = (struct display_layout){
		.core_gdscr = board->clocks.dispcc_mdss_gdscr, .pclk0_cbcr = board->clocks.dispcc_mdss_pclk0_cbcr,
		.mdp_cbcr = board->clocks.dispcc_mdss_mdp_cbcr, .ahb_cbcr = board->clocks.dispcc_mdss_ahb_cbcr,
		.intf_page = board->display.intf & ~0xfffu, .intf_at = board->display.intf & 0xfffu,
	};
	return true;
}
#define DISPCC_MDSS_CORE_GDSCR  (display->core_gdscr)
#define DISPCC_MDSS_PCLK0_CBCR  (display->pclk0_cbcr)
#define DISPCC_MDSS_MDP_CBCR    (display->mdp_cbcr)
#define DISPCC_MDSS_AHB_CBCR    (display->ahb_cbcr)
#define INTF_TIMING_ENGINE_EN   (display->intf_at + 0x000)
#define INTF_HSYNC_CTL          (display->intf_at + 0x008)      /* clocks a line << 16 | of which the pulse */
#define INTF_VSYNC_PERIOD       (display->intf_at + 0x00c)      /* clocks a frame */
#define INTF_DISPLAY_V_START    (display->intf_at + 0x01c)      /* clocks before the first line shown, and */
#define INTF_DISPLAY_V_END      (display->intf_at + 0x024)      /* ... up to the last */
#define INTF_DISPLAY_HCTL       (display->intf_at + 0x03c)
#define INTF_FRAME_LINE_COUNT_EN (display->intf_at + 0x0a8)
#define INTF_FRAME_COUNT        (display->intf_at + 0x0ac)
#define INTF_LINE_COUNT         (display->intf_at + 0x0b0)

static void
display_probe(void)
{
	uint32_t saved_fine = fine, line, frame, shown, counting, frames[2], lines[2], bus;
	uint64_t times[2];
	struct block probe_intf = { "intf1", display->intf_page, 0x1000 };

	adreno_step = adreno_newest_step = 0;
	fine = 1;
	adreno_announce("the display: has its clock controller its bus clock (gcc 0x127004; GCC answers always)");
	if (adreno_get(&adreno_gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_OFF) {
		adreno_announce("turn the bus clock of the display's clock controller on (gcc 0x127004 bit 0: THE ONE WRITE)");
		adreno_put(&adreno_gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR, rd(adreno_gcc.base + GCC_DISP_AHB_CBCR) | CBCR_ENABLE);
		sleep_ms(10);
	}
	/*
	 * Turned on, the register still says the clock is off (seen: 0x8000000b). Its bit 1 is
	 * set as the firmware left it: the clock is gated by the hardware itself while nobody
	 * talks to the block, and that is what "off" then means. Linux turns the clock on the same
	 * way, never looks at this bit and reads the clock controller next; so does this, if the
	 * clock is at least asked for.
	 */
	if (!(adreno_get(&adreno_gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_ENABLE)) {
		printf("adreno: 0: the display's clock controller has no bus clock, and does not get one: nothing more is read\n");
		goto out;
	}
	adreno_announce("the display block's power switch and clocks, in its clock controller (NOT READ BEFORE)");
	adreno_get(&dispcc, "mdss_mdp_cbcr", DISPCC_MDSS_MDP_CBCR);
	adreno_get(&dispcc, "mdss_pclk0_cbcr", DISPCC_MDSS_PCLK0_CBCR);
	if (!(adreno_get(&dispcc, "mdss_core_gdscr", DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON)) {
		printf("adreno: 0: the display block is without power: nothing more is read\n");
		goto out;
	}
	bus = adreno_get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	if (bus & CBCR_OFF) {
		/* (seen: the power switch on, the display's own clock and the pixel clock running, this one off: 0x80000000) */
		adreno_announce("turn the bus clock of the display block's registers on (dispcc mdss_ahb_cbcr bit 0: THE ONE WRITE THERE)");
		adreno_put(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR, bus | CBCR_ENABLE);
		sleep_ms(10);
		bus = adreno_get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	}
	if (bus & CBCR_OFF) {
		/* (Linux waits for this bit to go, and gives up if it does not: there is no clock to read the block with) */
		printf("adreno: 0: the bus clock of the display block's registers does not run (%#x): nothing more is read\n", bus);
		goto out;
	}
	adreno_announce("the timing of the interface the panel hangs on (NOT READ BEFORE)");
	adreno_get(&probe_intf, "timing_engine_en", INTF_TIMING_ENGINE_EN);
	line = adreno_get(&probe_intf, "hsync_ctl", INTF_HSYNC_CTL) >> 16;
	frame = adreno_get(&probe_intf, "vsync_period", INTF_VSYNC_PERIOD);
	shown = adreno_get(&probe_intf, "display_v_end", INTF_DISPLAY_V_END) - adreno_get(&probe_intf, "display_v_start", INTF_DISPLAY_V_START);
	adreno_get(&probe_intf, "display_hctl", INTF_DISPLAY_HCTL);
	counting = adreno_get(&probe_intf, "frame_line_count_en", INTF_FRAME_LINE_COUNT_EN);
	frames[0] = adreno_get(&probe_intf, "frame_count", INTF_FRAME_COUNT);
	lines[0] = adreno_get(&probe_intf, "line_count", INTF_LINE_COUNT);
	/* the two counters together, twice, a second apart by our own clock */
	adreno_quiet = true;
	for (int i = 0, again = 0; i < 2; i++) {
		frames[i] = rd(probe_intf.base + INTF_FRAME_COUNT);
		lines[i] = rd(probe_intf.base + INTF_LINE_COUNT);
		absolutetime_to_nanoseconds(mach_absolute_time(), &times[i]);
		/* (a frame began between the two reads: once more; but not for ever, for a counter that never holds still) */
		if (rd(probe_intf.base + INTF_FRAME_COUNT) != frames[i] && again++ < 16) {
			i--;
			continue;
		}
		if (i == 0) {
			sleep_ms(1000);
		}
	}
	adreno_quiet = false;
	if (line != 0) {
		printf("adreno: 0: THE DISPLAY: %u lines a frame, of which %u shown, %u clocks a line (the device tree's timing "
		    "for 120 frames a second has 2432 lines; for 60, about twice that)\n", frame / line, (shown + 1) / line, line);
	}
	printf("adreno: 0: the interface's counters (frame_line_count_en %#x): frame %u line %u, then frame %u line %u %llu us "
	    "later\n", counting, frames[0], lines[0], frames[1], lines[1], (times[1] - times[0]) / 1000);
	if (line != 0 && frame >= line && frames[1] != frames[0] && times[1] > times[0]) {
		/* in thousandths of a frame a second: the frames gone by, and the part of one that the lines say */
		uint64_t per_frame = frame / line;
		uint64_t gone = (uint64_t)(frames[1] - frames[0]) * per_frame + lines[1] - lines[0];
		uint64_t rate = gone * 1000000000ull / per_frame * 1000 / (times[1] - times[0]);

		printf("adreno: 0: THE PANEL IS SENT %llu.%03llu FRAMES A SECOND (%llu lines in that time)\n", rate / 1000, rate % 1000,
		    gone);
	}
	/* where the scan is, read eight times a millisecond and a bit apart: how fast it goes down the panel */
	for (int i = 0; i < 8; i++) {
		uint64_t nanos;

		absolutetime_to_nanoseconds(mach_absolute_time(), &nanos);
		printf("adreno: 0: the scan: at %llu us line %u of frame %u\n", nanos / 1000 % 1000000, rd(probe_intf.base + INTF_LINE_COUNT),
		    rd(probe_intf.base + INTF_FRAME_COUNT));
		sleep_us(1300);
	}
	/*
	 * Who reads the framebuffer: the source pipes' fetch (their address, sizes, format, stride), the control path's
	 * layer and flush registers and the mixers' stages -- for showing a frame by its address (flipping) rather
	 * than by writing it into the one buffer the firmware set going. Reads only (except DPU 7 clk force-on/restore).
	 */
	if ((display->intf_page & 0xff000000u) == 0x0a000000u) {
		/* (a pipe that is not fetching has its clock gated by the hardware, and a read of it hangs the bus -- dma1 in
		 * 202436-run.log, dma0 in 204350-run.log, which had answered once: the gating follows the pipe's idling. So each
		 * pipe's clock is forced on first, as Linux's dpu_hw_top setup_clk_force_ctrl does it -- the device tree's
		 * qcom,sde-sspp-clk-ctrl: vig0 0x2ac bit 0, dma0 0x2ac bit 8, dma1 0x2b4 bit 8, dma2 0x2c4 bit 8 in the top
		 * block at 0xae01000; its clk-status beside them -- and put back as it was after.) */
		static struct block pipes[4] = { { "sspp_vig0", 0x0ae05000, 0x1000 }, { "sspp_dma0", 0x0ae25000, 0x1000 },
						 { "sspp_dma1", 0x0ae27000, 0x1000 }, { "sspp_dma2", 0x0ae29000, 0x1000 } };
		static struct block mdp_top = { "mdp_top", 0x0ae01000, 0x1000 };
		static const uint32_t clk_ctrl[4] = { 0x2ac, 0x2ac, 0x2b4, 0x2c4 }, clk_bit[4] = { 0, 8, 8, 8 };
		static const uint32_t clk_status[4] = { 0x2b0, 0x2b0, 0x2b8, 0x2c8 }, status_bit[4] = { 0, 12, 12, 12 };
		static struct block ctl0 = { "ctl0", 0x0ae16000, 0x1000 }, lm0 = { "lm0", 0x0ae45000, 0x1000 };
		static const struct { const char *name; uint32_t at; } pipe_regs[] = {
			{ "src_size", 0x00 }, { "src_img_size", 0x04 }, { "src_xy", 0x08 }, { "out_size", 0x0c }, { "out_xy", 0x10 },
			{ "src0_addr", 0x14 }, { "src1_addr", 0x18 }, { "src_ystride0", 0x24 }, { "src_ystride1", 0x28 },
			{ "src_format", 0x30 }, { "src_unpack", 0x34 }, { "src_op_mode", 0x38 }, { "src_constant_color", 0x3c },
			{ "fetch_config", 0x48 }, { "danger_lut", 0x60 }, { "safe_lut", 0x64 }, { "sw_pix_ext_c0_lr", 0x100 },
			{ "traffic_shaper", 0x80 }, { "ubwc_static", 0x144 }, { "cdp_cntl", 0x134 }, { "multirect_opmode", 0x170 },
		};
		static const struct { const char *name; uint32_t at; } ctl_regs[] = {
			{ "layer0", 0x00 }, { "layer1", 0x04 }, { "layer2", 0x08 }, { "top", 0x14 }, { "flush", 0x18 }, { "start", 0x1c },
			{ "prepare", 0xd0 }, { "sw_reset", 0x30 }, { "layer0_ext", 0x40 }, { "layer0_ext2", 0x70 }, { "layer0_ext3", 0xa0 },
			{ "intf_active", 0xf4 }, { "cdm_active", 0xf8 }, { "fetch_pipe_active", 0xfc }, { "merge_3d_active", 0xe4 },
			{ "dsc_active", 0xe8 }, { "wb_active", 0xec }, { "intf_flush", 0x110 }, { "dsc_flush", 0x114 }, { "periph_flush", 0x128 },
		};
		adreno_announce("who reads the framebuffer: the source pipes, ctl0 and mixer 0 (0xae05000..0xae45000: NOT READ BEFORE)");
		for (int i = 0; i < 4; i++) {
			const uint32_t was = adreno_get(&mdp_top, "clk_ctrl", clk_ctrl[i]);

			adreno_get(&mdp_top, "clk_status", clk_status[i]);
			if (!(was & (1u << clk_bit[i]))) {
				adreno_put(&mdp_top, "clk_ctrl (the pipe's clock forced on)", clk_ctrl[i], was | (1u << clk_bit[i]));
				sleep_us(50);
			}
			printf("adreno: 0: %s: clock status %#x (bit %u)\n", pipes[i].name, adreno_get(&mdp_top, "clk_status", clk_status[i]), status_bit[i]);
			for (unsigned r = 0; r < sizeof(pipe_regs) / sizeof(pipe_regs[0]); r++) {
				adreno_get(&pipes[i], pipe_regs[r].name, pipe_regs[r].at);
			}
			if (!(was & (1u << clk_bit[i]))) {
				adreno_put(&mdp_top, "clk_ctrl (as it was)", clk_ctrl[i], was);
			}
		}
		/* (vig0's scaler, QSEED3lite at 0xa00, answers its version, 0x3000, and the word after it; the third read hung
		 * the bus: 203000-run.log -- not read) */
		for (unsigned r = 0; r < sizeof(ctl_regs) / sizeof(ctl_regs[0]); r++) {
			adreno_get(&ctl0, ctl_regs[r].name, ctl_regs[r].at);
		}
		adreno_get(&lm0, "op_mode", 0x00);
		adreno_get(&lm0, "out_size", 0x04);
		adreno_get(&lm0, "border_color_0", 0x08);
		for (int stage = 0; stage < 3; stage++) {
			adreno_get(&lm0, "stage_op", 0x20 + 0x18 * stage);
			adreno_get(&lm0, "stage_fg_alpha", 0x24 + 0x18 * stage);
			adreno_get(&lm0, "stage_bg_alpha", 0x28 + 0x18 * stage);
		}
	} else if (display->intf_page == 0x0998f000u) {
		/*
		 * SM8850 (kaanapali) DPU 13.0 read-only topology probe (verified against phone.dts and upstream Linux
		 * dpu_13_0_kaanapali.h, dpu_hw_ctl.c, dpu_hw_lm.c, dpu_hw_sspp_v13.c, dpu_hw_intf.c, dpu_hw_interrupts.c).
		 * Reads ctl0 first and only touches layer mixers and SSPP pipes already reported active by ctl0 so
		 * idle/clock-gated pipes are never read. Zero writes.
		 */
		static struct block ctl0 = { "ctl0", 0x09820000, 0x1000 };
		static struct block lms[2] = { { "lm0", 0x09904000, 0x1000 }, { "lm1", 0x0990c000, 0x1000 } };
		static struct { struct block blk; uint32_t bit; bool has_scaler; } sspps[10] = {
			{ { "sspp_vig0", 0x0982c000, 0x4000 }, 16, true },
			{ { "sspp_vig1", 0x09835000, 0x4000 }, 17, true },
			{ { "sspp_vig2", 0x0983e000, 0x4000 }, 18, true },
			{ { "sspp_vig3", 0x09847000, 0x4000 }, 19, true },
			{ { "sspp_dma0", 0x09898000, 0x4000 }, 0, false },
			{ { "sspp_dma1", 0x098a1000, 0x4000 }, 1, false },
			{ { "sspp_dma2", 0x098aa000, 0x4000 }, 2, false },
			{ { "sspp_dma3", 0x098b3000, 0x4000 }, 3, false },
			{ { "sspp_dma4", 0x098bc000, 0x4000 }, 4, false },
			{ { "sspp_dma5", 0x098c5000, 0x4000 }, 5, false },
		};
		static const struct { const char *name; uint32_t at; } ctl_regs[] = {
			{ "top", 0x014 }, { "flush", 0x018 }, { "start", 0x01c }, { "prepare", 0x0d0 },
			{ "merge_3d_active", 0x0e4 }, { "dsc_active", 0x0e8 }, { "intf_active", 0x0f4 },
			{ "fetch_pipe_active", 0x0fc }, { "intf_flush", 0x110 }, { "pipe_active", 0x12c },
			{ "layer_active", 0x130 }, { "intf_master", 0x134 },
		};
		static const struct { const char *name; uint32_t at; } rec0_regs[] = {
			{ "rec0_src_format", 0x1000 }, { "rec0_src_unpack", 0x1004 }, { "rec0_src_op_mode", 0x1008 },
			{ "rec0_src_img_size", 0x1010 }, { "rec0_src_size", 0x1014 }, { "rec0_src_xy", 0x1018 },
			{ "rec0_out_size", 0x101c }, { "rec0_out_xy", 0x1020 }, { "rec0_sw_pix_ext_lr", 0x1024 },
			{ "rec0_sw_pix_ext_tb", 0x1028 }, { "rec0_src0_addr", 0x104c }, { "rec0_src_ystride0", 0x105c },
			{ "rec0_current_src0_addr", 0x1064 }, { "rec0_fetch_pipe_active", 0x10c8 },
		};
		uint32_t fetch_active = 0, pipe_active = 0, layer_active = 0;

		adreno_announce("SM8850 DPU 13.0 read-only probe: intf1 tear/intr, ctl0, active mixers and active SSPPs");
		adreno_get(&probe_intf, "intr_status", 0x1c4);
		adreno_get(&probe_intf, "tear_check_en", 0x284);
		adreno_get(&probe_intf, "autorefresh_config", 0x2b4);
		for (unsigned r = 0; r < sizeof(ctl_regs) / sizeof(ctl_regs[0]); r++) {
			uint32_t val = adreno_get(&ctl0, ctl_regs[r].name, ctl_regs[r].at);

			if (ctl_regs[r].at == 0x0fc) {
				fetch_active = val;
			} else if (ctl_regs[r].at == 0x12c) {
				pipe_active = val;
			} else if (ctl_regs[r].at == 0x130) {
				layer_active = val;
			}
		}
		for (unsigned i = 0; i < 2; i++) {
			if ((layer_active & (1u << i)) == 0) {
				continue;
			}
			adreno_get(&lms[i], "op_mode", 0x00);
			adreno_get(&lms[i], "out_size", 0x04);
			adreno_get(&lms[i], "bg_src_sel_v12", 0x14);
			adreno_get(&lms[i], "border_color_0_v12", 0x1c);
			for (unsigned stage = 0; stage < 2; stage++) {
				adreno_get(&lms[i], "stage_op", 0x40 + 0x30 * stage);
				adreno_get(&lms[i], "stage_fg_src_sel_v12", 0x44 + 0x30 * stage);
			}
		}
		const uint32_t active_pipes = fetch_active | pipe_active;
		for (unsigned i = 0; i < sizeof(sspps) / sizeof(sspps[0]); i++) {
			if ((active_pipes & (1u << sspps[i].bit)) == 0) {
				continue;
			}
			adreno_get(&sspps[i].blk, "cmn_clk_ctrl", 0x0000);
			adreno_get(&sspps[i].blk, "cmn_clk_status", 0x0004);
			uint32_t multi = adreno_get(&sspps[i].blk, "cmn_multi_rec_op_mode", 0x0010);
			adreno_get(&sspps[i].blk, "cmn_status", 0x0044);
			for (unsigned r = 0; r < sizeof(rec0_regs) / sizeof(rec0_regs[0]); r++) {
				adreno_get(&sspps[i].blk, rec0_regs[r].name, rec0_regs[r].at);
			}
			if (multi != 0) {
				adreno_get(&sspps[i].blk, "rec1_src_size", 0x3014);
				adreno_get(&sspps[i].blk, "rec1_src_xy", 0x3018);
				adreno_get(&sspps[i].blk, "rec1_out_size", 0x301c);
				adreno_get(&sspps[i].blk, "rec1_out_xy", 0x3020);
				adreno_get(&sspps[i].blk, "rec1_src0_addr", 0x304c);
				adreno_get(&sspps[i].blk, "rec1_src_ystride0", 0x305c);
				adreno_get(&sspps[i].blk, "rec1_current_src0_addr", 0x3064);
			}
			if (sspps[i].has_scaler) {
				adreno_get(&sspps[i].blk, "qseed_version", 0x2000);
				adreno_get(&sspps[i].blk, "qseed_op_mode", 0x2004);
			}
		}
	}
out:
	fine = saved_fine;
	adreno_newest_step = 0;
}

/*
 * Where the panel's own refresh is, for the display driver (iokit/Kernel/MiniIOMobileFramebuffer.cpp,
 * boot-arg fb_scan). Renoir's panel is a command-mode one (redwood's a video one: hakios_display_scan_video() below) (display_probe() there, 30 October: intf1's
 * timing engine off, its frame counter counting 60.0 a second): at every tearing-effect edge of the
 * panel the display controller reads the framebuffer out to it, about 8.6 ms, its line counter going
 * 1 to 2400, and stands still at line 1 in between. The same chain of checks as display_probe() comes
 * first, quietly: the clock controller's bus clock (GCC), the display block's power switch, the bus
 * clock of its registers -- turned on where off, exactly the two writes display_probe() makes, nothing
 * else written -- and every read after that looks again that the last of them still runs.
 */
static bool scan_ready, scan_video;

/*
 * A video panel (redwood's, display_probe() there: intf1's timing engine on, 476 clocks a line, 2432 lines a refresh at
 * 119.93 Hz, the picture's rows on lines 12 to 2411) is read out without pause: the line counter goes 0 to 2431 and
 * round again, a row read 12 lines after its number. What follows is the same -- a band of rows written between two
 * readouts of it -- with the readouts back to back.
 */
bool
hakios_display_scan_video(void)
{
	return scan_ready && scan_video;
}

bool
hakios_display_scan_start(void)
{
	uint32_t clock;

	if (scan_ready) {
		return true;
	}
	if (!hakios_board_has(HAKIOS_HAS_DISPLAY_SCAN) || !display_layout_known()) {
		return false;                   /* (the board does not say where) */
	}
	adreno_need(&adreno_gcc);
	adreno_need(&dispcc);
	if (adreno_gcc.base == 0 || dispcc.base == 0) {
		return false;
	}
	clock = rd(adreno_gcc.base + GCC_DISP_AHB_CBCR);
	if (!(clock & CBCR_ENABLE)) {
		wr(adreno_gcc.base + GCC_DISP_AHB_CBCR, clock | CBCR_ENABLE);
		sleep_ms(10);
		if (!(rd(adreno_gcc.base + GCC_DISP_AHB_CBCR) & CBCR_ENABLE)) {
			return false;
		}
	}
	if (!(rd(dispcc.base + DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON)) {
		return false;
	}
	clock = rd(dispcc.base + DISPCC_MDSS_AHB_CBCR);
	if (clock & CBCR_OFF) {
		wr(dispcc.base + DISPCC_MDSS_AHB_CBCR, clock | CBCR_ENABLE);
		sleep_ms(10);
		if (rd(dispcc.base + DISPCC_MDSS_AHB_CBCR) & CBCR_OFF) {
			return false;
		}
	}
	disp_intf = (struct block){ "intf1", display->intf_page, 0x1000 };
	adreno_need(&disp_intf);
	scan_ready = disp_intf.base != 0;
	scan_video = scan_ready && rd(disp_intf.base + INTF_TIMING_ENGINE_EN) != 0;   /* (its own timing: a video panel) */
	return scan_ready;
}

/* The panel interface's frame counter and the line it is reading out now (1 between frames). */
bool
hakios_display_scan(uint32_t *frame, uint32_t *line)
{
	if (!scan_ready || disp_intf.base == 0) {
		return false;
	}
	if (dispcc.base == 0 || (rd(dispcc.base + DISPCC_MDSS_AHB_CBCR) & CBCR_OFF)) {
		scan_ready = false;             /* somebody took the registers' clock: never read them again */
		return false;
	}
	*line = rd(disp_intf.base + INTF_LINE_COUNT);
	*frame = rd(disp_intf.base + INTF_FRAME_COUNT);
	return true;
}

/*
 * Boot-arg gpu=1: is this the phone, and is its GPU's firmware in the small image? Then the
 * GPU is started and kept for the system to draw with, which is what
 * "adreno=21 adreno_skip=0x1c00 adreno_pause=0 adreno_keep=1" asks for at length: the steps
 * that only look (10 to 12) left out, no pauses, no watch. On a board without a GPU profile -- QEMU,
 * a phone whose board file lists no "gpu-a660" -- this is not reached, and not one register of the
 * above is touched.
 */
static bool
start_by_itself(void)
{
	static const char *const a660_files[] = { "a660_gmu.bin", "a660_sqe.fw", "a660_zap.mdt", "a660_zap.b02" };
	static const char *const gen8_files[] = { "gen80200_gmu.bin", "gen80200_sqe.fw", "gen80200_zap.mbn" };
	const char *const *files = is_gen8() ? gen8_files : a660_files;
	const unsigned count = is_gen8() ? (unsigned)(sizeof(gen8_files) / sizeof(gen8_files[0])) :
	    (unsigned)(sizeof(a660_files) / sizeof(a660_files[0]));
	/* where the steps read it from: the profile's firmware directory (gpu { } firmware) */
	const char *directory = adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw";
	const char *missing = NULL;
	uint64_t size;

	if (adreno_gpu_profile == NULL) {
		printf("adreno: THE GPU IS NOT STARTED: this board has no GPU profile\n");
		return false;
	}
	image_asked_quietly = true;
	for (unsigned i = 0; i < count && missing == NULL; i++) {
		if (adreno_image_file(directory, files[i], &size) == NULL) {
			missing = files[i];
		}
	}
	image_asked_quietly = false;
	if (missing != NULL) {
		printf("adreno: THE GPU IS NOT STARTED: the small image has no %s/%s (the phone's /vendor/firmware/%s goes into "
		    "fw-gpu/); the system draws with its software renderer\n", directory, missing, missing);
		return false;
	}
	return true;
}

/*
 * Called while the system starts, before there is a root file system, and the start waits: for
 * as long as the steps and the watch after them last, nothing else writes to the log, so that
 * its end -- all that the loader's notes keep -- is about what is being done here.
 */
/*
 * Where the blocks are: the SoC file's adreno { } (and clocks { } for the global clock controller, rpmh { }
 * for the command database), of the board this kernel runs on. False when one is not given: nothing of
 * the GPU is touched at an address somebody guessed.
 */
static bool
blocks_of_board(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL || board->adreno.gpu == 0 || board->adreno.gmu == 0 || board->adreno.gpucc == 0 ||
	    board->adreno.cx_misc == 0 || board->adreno.rscc == 0 || board->adreno.smmu == 0 ||
	    (!is_gen8() && board->adreno.pdc == 0) ||
	    board->adreno.qfprom == 0 || board->clocks.gcc == 0 || board->rpmh.cmd_db == 0 || board->rpmh.cmd_db_size == 0) {
		return false;
	}
	adreno_gcc.phys = board->clocks.gcc;
	dispcc.phys = board->clocks.dispcc;     /* (0 without a display block described: display_layout_known() says) */
	adreno_qfprom.phys = board->adreno.qfprom;
	adreno_gpucc.phys = board->adreno.gpucc;
	adreno_gmu.phys = board->adreno.gmu;
	adreno_gpu.phys = board->adreno.gpu;
	adreno_gbif.phys = board->adreno.gpu + 4 * 0x3c00;
	adreno_cx_misc.phys = board->adreno.cx_misc;
	adreno_rscc.phys = board->adreno.rscc;
	adreno_smmu.phys = board->adreno.smmu;
	pdc.phys = board->adreno.pdc;
	tsens.phys = board->adreno.tsens;
	if (is_gen8()) {
		adreno_gmu.size = 0x68000;
		adreno_gpucc.size = 0xa000;
		adreno_cx_misc.size = 0x2000;
		adreno_rscc.size = 0x10000;
		adreno_smmu.size = 0x40000;
		adreno_qfprom.size = 0x1000;
	} else {
		adreno_gmu.size = 0x34000;
		adreno_gpucc.size = 0x9000;
		adreno_cx_misc.size = 0x1000;
		adreno_rscc.size = 0x2000;
		adreno_smmu.size = 0x20000;
		adreno_qfprom.size = 0x7000;
	}
	return true;
}

void
hakios_adreno_init(void)
{
	static const char *const what[] = {
		"", "the clocks outside", "the fuses", "the clock controller", "the CX half's power", "the clocks", "the first words",
		"the GMU's RPMh sequencer", "the SMMU", "an SMMU context", "the GMU's memory", "TrustZone", "the zap shader's header",
		"the GMU's address space", "the GMU's firmware", "the GMU's start", "the GMU's message queues", "the 3D core's power",
		"the 3D core's address space", "the zap shader", "the 3D core's start", "the 3D core's first commands", "a frame"
	};
	uint32_t only = 0, done = 0, failed = 0, keep = 0;
	bool by_itself = false;

	if (!hakios_board_has(HAKIOS_HAS_GPU_A660) && !hakios_board_has(HAKIOS_HAS_GPU_GEN8)) {
		return;                 /* no Adreno on this board: nothing to say */
	}
	adreno_gpu_profile = adreno_profile_for_board();
	if (adreno_gpu_profile == NULL) {
		printf("adreno: disabled: the board lists a GPU feature but its board.dts has no usable gpu { } section\n");
		return;
	}
	if (!blocks_of_board()) {
		printf("adreno: disabled: the SoC file does not say where the GPU's blocks are (adreno { }, clocks { }, rpmh { })\n");
		adreno_gpu_profile = NULL;
		return;
	}
	printf("adreno: %s: %s (chip %#x), %u speeds up to %u MHz, default %u MHz\n", adreno_gpu_profile->board, adreno_gpu_profile->model,
	    adreno_gpu_profile->chip_id, adreno_gpu_profile->speed_count - 1, adreno_gpu_profile->speeds[adreno_gpu_profile->speed_count - 1].khz / 1000,
	    adreno_gpu_profile->speeds[adreno_gpu_profile->default_speed].khz / 1000);

	/* display_clocks=1: an opt-in, read-only look at the display clocks' state. MDP itself is deliberately not touched. */
	uint32_t display_clock_probe = 0;
	if (PE_parse_boot_argn("display_clocks", &display_clock_probe, sizeof(display_clock_probe)) && display_clock_probe &&
	    display_layout_known()) {
		const struct hakios_board *board = hakios_board();

		adreno_need(&adreno_gcc);
		if (adreno_gcc.base) {
			uint32_t cfg = rd(adreno_gcc.base + board->clocks.gcc_disp_ahb_cbcr);
			printf("display-clocks: gcc display ahb %#x\n", cfg);
			if (cfg & 1) {
				vm_offset_t cc = ml_io_map(board->clocks.dispcc, 0x20000);
				if (cc) {
					uint32_t gdsc = rd(cc + board->clocks.dispcc_mdss_gdscr), ahb = rd(cc + board->clocks.dispcc_mdss_ahb_cbcr);
					printf("display-clocks: gdsc %#x mdss ahb %#x\n", gdsc, ahb);
				}
			} else printf("display-clocks: upstream clock disabled; not reading DISPCC\n");
		}
	}
	PE_parse_boot_argn("adreno_pause", &pause_ms, sizeof(pause_ms));
	if (PE_parse_boot_argn("display_probe", &only, sizeof(only)) && only) {
		if (display_layout_known()) {
			display_probe();
		} else {
			printf("adreno: display_probe=1: this board's SoC file has no display { } intf1 and clocks { }: nothing read\n");
		}
	}
	if (!PE_parse_boot_argn("adreno", &last_step, sizeof(last_step))) {
		if (!(PE_parse_boot_argn("gpu", &only, sizeof(only)) && only) || !start_by_itself()) {
			return;
		}
		by_itself = true;
		last_step = 21;
		skip_steps = 1u << 10 | 1u << 11 | 1u << 12;
		pause_ms = 0;
		watch_seconds = 0;
		keep = 1;
	}
	PE_parse_boot_argn("adreno_skip", &skip_steps, sizeof(skip_steps));
	if (PE_parse_boot_argn("adreno_only", &only, sizeof(only)) && only > 0 && only <= STEPS) {
		last_step = only;
		skip_steps = ~(1u << only);
	}
	PE_parse_boot_argn("adreno_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("adreno_fine", &fine, sizeof(fine));
	if (last_step == 0) {
		return;                                 /* (adreno=0: the GPU is left alone) */
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	PE_parse_boot_argn("adreno_watch", &watch_seconds, sizeof(watch_seconds));
	for (adreno_newest_step = last_step; adreno_newest_step > 0 && (skip_steps & 1u << adreno_newest_step); adreno_newest_step--) {
	}

	printf("adreno: steps up to %u, without those in mask %#x; step %u is the new one and waits %u ms %s\n", last_step,
	    skip_steps, adreno_newest_step, pause_ms, fine ? "before every access" : "after each announcement");
	/* Clean GPU start: clear IRQ quiesced latch before bring-up steps run. */
	os_atomic_store(&adreno_gpu_irq_quiesced, 0u, release);
	for (adreno_step = 1; adreno_step <= last_step; adreno_step++) {
		if (skip_steps & 1u << adreno_step) {
			continue;
		}
		if (!steps[adreno_step - 1]()) {
			printf("adreno: step %u: FAILED; the steps after it are not attempted\n", adreno_step);
			failed = adreno_step;
			break;
		}
		printf("adreno: step %u: done\n", adreno_step);
		done = adreno_step;
	}
	PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	if (keep) {
		if (done >= 21 && failed == 0 && adreno_core_runs) {        /* (step 22 asked for and failed: a core not to be kept) */
			gpu_free[0].start = GPU_ADDRESSES_START;
			gpu_free[0].size = gpu_va_size();
			gpu_free_count = 1;
			if (is_gen8()) {
				/* Preserve live CP_RB_RPTR_ADDR / BV shadow slots at +0x0..+0x7. */
				bzero((void *)(adreno_core_scratch.memory + GPU_FENCE_AT), 4096 - GPU_FENCE_AT);
				adreno_to_memory(adreno_core_scratch.memory + GPU_FENCE_AT, 4096 - GPU_FENCE_AT);
			} else {
				bzero((void *)adreno_core_scratch.memory, 4096);
				adreno_to_memory(adreno_core_scratch.memory, 4096);
			}
			PE_parse_boot_argn("gpu_exact", &adreno_gpu_exact, sizeof(adreno_gpu_exact));
			PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));
			PE_parse_boot_argn("gpu_recover", &gpu_recover, sizeof(gpu_recover));
			/* boot-arg gpu8_preempt=1 (or 2 for SMMU info): Gen8 2-ring hardware preemption (default 0, opt-in) */
			PE_parse_boot_argn("gpu8_preempt", &gpu8_preempt_arg, sizeof(gpu8_preempt_arg));
			/* before any client exists: gpu_address_span() must not change under a live buffer */
			PE_parse_boot_argn("gpu_va", &gpu_va, sizeof(gpu_va));
			if (is_gen8() && gpu8_preempt_arg != 0) {
				gen8_preempt_setup();
			}
			if (is_gen8()) {
				adreno_gpu_irq_setup();
			}
			if (is_gen8() && gpu_ifpc != 0 && gen8_boot_slumber_held) {
				g8_oob_clear(G8_OOB_BOOT_SLUMBER);
				gen8_boot_slumber_held = false;
				printf("adreno: Gen8 IFPC active (OOB_BOOT_SLUMBER released after boot self-test)\n");
			}
			adreno_gpu_kept = true;
			adreno_quiet = true;
			printf("adreno: THE GPU STAYS ON for the system to draw with: the service HakiosGPU\n");
			if (gpu_va != 0) {
				printf("adreno: the 3D core's addresses: %#llx..%#llx are the kernel's to give, "
				    "%llu KB a time%s (gpu_va=%u)\n", GPU_ADDRESSES_START,
				    GPU_ADDRESSES_START + gpu_va_size() - 1, GPU_ADDRESS_GRANULE >> 10,
				    gpu_va >= 2 ? ", with that much again left unmapped after every buffer" : "",
				    gpu_va);
			}
			HakiosGPUStart();
			gpu_gov_start();
			return;
		}
		if (!by_itself) {
			printf("adreno: not kept: the steps did not get as far as a 3D core that takes commands\n");
		}
	}
	if (by_itself) {
		/* (one line for whoever wonders why the picture is drawn slowly; the steps' own lines are above it) */
		printf("adreno: THE GPU IS NOT STARTED: step %u (%s) failed; the system draws with its software renderer\n",
		    failed != 0 ? failed : 21, what[failed != 0 && failed <= STEPS ? failed : 21]);
	}
	/*
	 * Punishment for a write may come late (a reset some 17 seconds after it has been seen):
	 * keep the end of the log saying where things stand.
	 */
	for (uint32_t second = 1; second <= watch_seconds; second++) {
		sleep_ms(1000);
		printf("adreno: alive %u s after step %u; %s\n", second, done, adreno_last_write);
	}
	/*
	 * (a run that stopped where adreno=N asked, no step failed, leaves CX and its clocks as they are for the next kernel's
	 * adreno_only=N+1; the CX of one whose step failed is switched off again, as is everything after step 13's)
	 */
	if (failed == 0) {
		adreno_cx_ours = false;
	}
	gpu_block_stop();
	if (PE_parse_boot_argn("adreno_return", &only, sizeof(only)) && only) {
		printf("adreno: over; back to the loader (adreno_return)\n");
		loader_return();
	}
	printf("adreno: over; the system goes on starting\n");
}
