#ifndef _HAKIOS_BOARD_PEACH_H
#define _HAKIOS_BOARD_PEACH_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

struct hakios_pcie_ep {
	volatile uint8_t *bar0;
	uint64_t          bar0_phys;
	uint32_t          bar0_size;
	volatile uint8_t *cfg0;
	uint32_t          msi_cap;
	uint32_t          smmu_phys;
	uint32_t          sid;
	uint32_t          bhioff;
	uint32_t          bhieoff;
	uint32_t          gen;
	uint32_t          width;
	uint32_t          mode;
	bool              qdss;
	bool              keep;
	volatile uint32_t *dbi_debug0; /* optional local SoC DBI_PORT_DEBUG0; NULL = link assumed L0 */
	uint32_t           rddm_mode;  /* 0=off, 1=arm+safe poll (no re-arm), 2=arm+safe poll+1500ms re-arm */
	uint32_t           rddm_segs;  /* 0=default (15 = 7.5 MiB), else 1..16 */
};

void hakios_pcie_say(const char *fmt, ...);
void hakios_pcie_sn4_set_active(bool active);
uint32_t pcie0_aspm_mode(void);
bool pcie0_request_exit_l1(void);
void pcie0_allow_l1(void);

struct peach_mhi_pm_stats {
	uint64_t l1_exits;
	uint64_t wake_cycles;
	uint64_t idle_releases;
	uint64_t l1_samples;
	uint64_t zero_mmio_polls;
	int32_t  wake_refcnt;
	bool     wake_held;
};

bool peach_mhi_start(const struct hakios_pcie_ep *ep);
bool peach_mhi_dma_alloc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out);
bool peach_mhi_dma_alloc_nc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out);
void peach_mhi_dma_clean(const void *va, size_t len);
void peach_mhi_dma_inval(void *va, size_t len);
uint32_t peach_mhi_bar0_rd32(uint32_t off);
void     peach_mhi_bar0_wr32(uint32_t off, uint32_t val);
uint32_t peach_mhi_chip_rd32(uint32_t off);
void     peach_mhi_chip_wr32(uint32_t off, uint32_t val);
bool peach_mhi_ipcr_send(const void *buf, uint32_t len, uint32_t timeout_ms);
int  peach_mhi_ipcr_recv(void *buf, uint32_t cap, uint32_t timeout_ms);
bool peach_mhi_check_alive(void);
bool peach_mhi_poll_events(void);
bool peach_mhi_force_wake(bool enable);
void peach_mhi_force_wake_unpin(void);
bool peach_mhi_wake_sync(void);
void peach_mhi_wake_put(void);
bool peach_mhi_wake_release_idle(uint64_t idle_threshold_us);
void peach_mhi_get_pm_stats(struct peach_mhi_pm_stats *out);
uint32_t peach_mhi_exec_env(void);
uint32_t peach_mhi_state(void);
void peach_mhi_stop(void);
void peach_mhi_quiesce_ep_nolock(void);
void peach_mhi_quiesce_smmu_nolock(void);
void peach_mhi_quiesce_nolock(void);
void peach_mhi_free_dma(void);

bool peach_wlfw_start(const struct hakios_pcie_ep *ep);
bool peach_wlfw_get_mac(uint8_t mac[6]);
void peach_wlfw_stop(void);

/* M3.3 top-level Wi-Fi station lifecycle (implemented in peach_sta.c, called by pcie.c) */
void peach_wifi_attach_early_en0(void);
bool peach_wifi_start(const struct hakios_pcie_ep *ep, bool scan_only);
void peach_wifi_stop(void);
void peach_wifi_quiesce_nolock(void);

#endif /* _HAKIOS_BOARD_PEACH_H */
