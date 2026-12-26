/*
 * The kernel's own UFS driver (board/ufshc.c), as board/ufs.c uses it.
 */
#ifndef _HAKIOS_UFSHC_H_
#define _HAKIOS_UFSHC_H_

#include <stdbool.h>
#include <stdint.h>

#define HC_WINDOWS_MAX      8192u

/* a window writes may go to: blocks [first, first + blocks) of 4096 bytes of logical unit lun */
struct ufshc_window {
	uint8_t lun;
	uint64_t first, blocks;
};

/* what the loader's page says about it (struct loader_block's native sections) */
struct ufshc_loader {
	uint64_t hc_pa;                         /* the controller's registers; 0: not offered */
	uint64_t area_pa;                       /* the loader's memory for this kernel's list and command descriptors */
	uint32_t area_size, ucd_offset, ucd_size, slots;
	uint32_t uefi_lo, uefi_hi;              /* UEFI's list */
	volatile uint32_t *take_back;           /* the loader's: it takes the controller back, send nothing more */
	volatile uint32_t *list_in;             /* this kernel's: its list is in */
	uint32_t *switched_in, *switched_out;
	volatile uint32_t *cnr_at_switch;       /* this kernel's: UTRLCNR when its list went in */
};

bool ufshc_probe(const struct ufshc_loader *loader, bool only);
bool ufshc_available(void);
void ufshc_set_luns(uint32_t mask);
int ufshc_switch_in(bool prove);
int ufshc_switch_out(const char *why);
bool ufshc_list_in(void);
int ufshc_read(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len);
/* the same, the waiter looking at its request for SPIN_US before it sleeps (0: as ufshc_read) */
int ufshc_read_spin(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len, uint32_t spin_us);
/* irreversible read-only latch (ufs_ro=1 or board without storage { }) */
void ufshc_latch_ro(void);
bool ufshc_ro_latched(void);
/* writes: multi-extent windows sealed once per boot, writes explicitly enabled, WRITE(10)+FUA and SYNCHRONIZE CACHE(10) only */
int ufshc_windows_set(const struct ufshc_window *w, uint32_t n);
const char *ufshc_windows_check(struct ufshc_window *w, uint32_t n);
void ufshc_writes_enable(bool on);
bool ufshc_set_write_window(uint8_t lun, uint64_t first, uint64_t end);
bool ufshc_can_write(void);
int ufshc_write(uint8_t lun, uint64_t lba, const uint8_t *src, uint64_t blocks);
int ufshc_sync(uint8_t lun);
int ufshc_flush(uint8_t lun);
int ufshc_write_check(const struct ufshc_window *w, uint32_t n, uint8_t lun, uint64_t lba, uint64_t blocks);
int ufshc_dryrun_check(const struct ufshc_window *w, uint32_t n, uint8_t lun, uint64_t lba, uint64_t blocks);
bool ufshc_write_selftest(void);
void ufshc_write_stats(uint64_t *writes, uint64_t *bytes, uint64_t *refused);
void ufshc_report(const char *when);
void hakios_ufs_quiesce(void);

#endif
