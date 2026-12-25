/*
 * SM8850 (OnePlus 15 / infiniti) SoundWire v2.0.2 + WCD9395 audio codec driver.
 *
 * Implements Stages M2.0..M2.4 of the WCD9395 bring-up specification over AudioReach GPR:
 *   mic=0 (default): completely off (no MMIO maps, no register accesses, no GPR traffic).
 *   mic=1 (Stage M2.1): read-only probe after ADSP/SPF GPR ready. Requests PRM votes on disjoint
 *                       host port 0x2012 (HW_CORE=1 LPASS, HW_CORE=2 DCODEC, va_core_clk=0x307
 *                       @ 19.2 MHz, tx_core_clk=0x30c @ 19.2 MHz), performs strictly read-only
 *                       MMIO inspection of TLMM GPIO 161, wakeup register 0x0f1a4008, LPI TLMM
 *                       pins 0/1/2/14, and swr2@0x07630000 (COMP_HW_VERSION, COMP_STATUS,
 *                       MCP_SLV_STATUS, ENUMERATOR_SLAVE_DEV_ID_{1,2}), then cleanly releases
 *                       only its own PRM votes (never dropping HW_CORE=1 while sound.c is active).
 *   mic=2 (Stage M2.2): guarded SWR v2.0.2 enumeration + WCD9395 SCP/chip ID read. Verifies
 *                       SWRM_COMP_HW_VERSION >= 0x02000000 BEFORE any write; configures LPI TLMM
 *                       pins 0/1/2/14 (func 1, 2 mA, slew bit 11 = 1, DATA0-2 bus-hold),
 *                       va-macro fs-gen (+0x000, +0x004, +0x080) and SWR core clock/reset
 *                       (+0x008 SWR_RESET pulse + SWR_CLK_EN); performs a guarded reset pulse
 *                       on TLMM GPIO 161 ONLY if slave 0x000e01170223 is not already attached;
 *                       brings up swr2 v2.0.2 EE1 (0x0018 LINK_MANAGER_EE=1, 0x0314 CMD_FIFO_CFG,
 *                       0x5004/0x5008 V2 IRQ, 0x5060 V2_CLK_CTRL=1, polling 0x5064 V2_LINK_STATUS),
 *                       verifies slave 0x000e01170223 attaches, and reads WCD9395 SCP ID
 *                       (0x0050..0x0055) via v2.0.2 CMD FIFO (0x5020 WR_CMD, 0x5024 RD_CMD,
 *                       0x5040 RD_FIFO, 0x5050 CMD_FIFO_STATUS); then cleanly quiesces and
 *                       restores state.
 *   mic=3 (Stage M2.3): live AMIC1 PCM/RMS self-test. Brings up WCD9395 analog bias + MICBIAS1
 *                       (2.7 V) + AMIC1 + ADC1 (9.6 MHz normal mode), swr2 v2.0.2 DP bank0/bank1
 *                       (Master Port 2 <- WCD9395 TX slave DP1 ch0, 50x16 @ 9.6 MHz) with
 *                       broadcast bank switch, va-macro DEC0 (SWR_MIC0 -> 48 kHz, unmute at
 *                       200 ms, HPF settle at 300 ms), and AudioReach GPR capture graph
 *                       (CODEC_DMA_SOURCE VA_TX0 -> PCM_CNV -> RD_SHMEM, 48 kHz 16-bit mono,
 *                       disjoint ports 0x2011..0x2013 & IIDs 0x4003/0x5011..12/0x6021..23);
 *                       captures mic_secs (default 3 s) of PCM, logs frame count, non-zero frames,
 *                       DC offset, RMS, peak, RMS/peak dBFS, and cleanly tears everything down.
 *   mic=4 (Stage M2.4): registers /dev/hakios-mic (48 kHz 16-bit signed LE mono non-blocking ring)
 *                       feeding Darwin audiomxd 'Codec' HAL input (components/audio/audio_plugin.c);
 *                       brings up capture while open and tears down cleanly on close / shutdown /
 *                       quiesce.
 *
 * Hardware safety invariants:
 *   - NEVER touches shared RPMh rails L15B_E0 (TFA9866 + eUSB2) or L1G_E0 (UFS 4.0 vddp-ref-clk).
 *   - NEVER touches TLMM GPIOs 2, 80, 83, 122..125, 160 (TFA9866 / PRI MI2S).
 *   - NEVER touches swr3@0x06ab0000 (haptics) or swr4@0x06ca0000 (Bluetooth).
 *   - ONLY touches TLMM codec-reset GPIO (161), wakeup register (read-only), LPI TLMM pins
 *     0/1/2/14, va-macro (fs-gen + DEC0), and swr2@0x07630000.
 *   - Shares SMMU context 6 ONLY via hakios_audio_dsp_memory() / hakios_audio_dsp_memory_put().
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/board/audio.h>
#include <sys/conf.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "board.h"
#include "cache.h"
#include "kernel.h"
#include "time.h"

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

static LCK_GRP_DECLARE(mic_wcd_lock_group, "hakios-mic-wcd9395");
static LCK_MTX_DECLARE(mic_wcd_lock, &mic_wcd_lock_group);

static uint32_t mic_level;
static volatile bool mic_running;
static volatile bool mic_stopping;
static bool mic_broken;

/* ---- logging -------------------------------------------------------------------------------------- */

#define KEPT_LINES 200
static char kept[KEPT_LINES][168];
static unsigned kept_count;

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[320];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	strlcpy(kept[kept_count++ % KEPT_LINES], line, sizeof(kept[0]));
	return length;
}

static void
kept_replay(void)
{
	if (kept_count == 0) {
		return;
	}
	for (const char *c = "mic_wcd9395: run log replay:\n"; *c != 0; c++) {
		loader_log_putc(*c);
	}
	for (unsigned i = kept_count > KEPT_LINES ? kept_count - KEPT_LINES : 0; i < kept_count; i++) {
		const char *line = kept[i % KEPT_LINES];
		size_t len = strlen(line);

		loader_log_putc('>');
		loader_log_putc(' ');
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		if (len == 0 || line[len - 1] != '\n') {
			loader_log_putc('\n');
		}
	}
}

/* ---- hardware constants --------------------------------------------------------------------------- */

/* AudioReach GPR host ports: strictly disjoint from sound.c (0x2001..0x2003). */
#define GPR_HOST_MIC_APM_PORT           0x2011u
#define GPR_HOST_MIC_PRM_PORT           0x2012u
#define GPR_HOST_MIC_DATA_PORT          0x2013u
#define GPR_APM_MODULE_IID              1u
#define GPR_PRM_MODULE_IID              2u
#define GPR_WAIT_MS                     2000u
#define GPR_READY_WAIT_MS               5000u

#define GPR_BASIC_RSP_RESULT            0x02001005u
#define PRM_CMD_REQUEST_HW_RSC          0x0100100fu
#define PRM_CMD_RELEASE_HW_RSC          0x01001010u
#define PRM_CMD_RSP_REQUEST_HW_RSC      0x02001002u
#define PRM_CMD_RSP_RELEASE_HW_RSC      0x02001003u
#define PRM_PARAM_ID_RSC_AUDIO_HW_CLK   0x0800102cu
#define PRM_PARAM_ID_RSC_HW_CORE        0x08001032u

#define PRM_HW_CORE_ID_LPASS            1u
#define PRM_HW_CORE_ID_DCODEC           2u
#define PRM_CLK_ID_VA_CORE              0x307u
#define PRM_CLK_ID_TX_CORE              0x30cu
#define PRM_CLK_HZ_19_2M                19200000u
#define PRM_CLK_ATTR_COUPLE_NO          1u

/* AudioReach APM & SPF V2 capture graph opcodes, IDs, and parameter IDs (disjoint from sound.c). */
#define APM_CMD_GRAPH_OPEN              0x01001000u
#define APM_CMD_GRAPH_PREPARE           0x01001001u
#define APM_CMD_GRAPH_START             0x01001002u
#define APM_CMD_GRAPH_STOP              0x01001003u
#define APM_CMD_GRAPH_CLOSE             0x01001004u
#define APM_CMD_SET_CFG                 0x01001006u
#define APM_CMD_SHARED_MEM_MAP_REGIONS  0x0100100cu
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS 0x0100100du
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS 0x02001001u
#define APM_SHMEM_4K_POOL               3u

#define APM_PARAM_ID_CONTAINER_CONFIG   0x08001000u
#define APM_PARAM_ID_SUB_GRAPH_CONFIG   0x08001001u
#define APM_PARAM_ID_MODULE_LIST        0x08001002u
#define APM_PARAM_ID_MODULE_PROP        0x08001003u
#define APM_PARAM_ID_MODULE_CONN        0x08001004u
#define APM_PARAM_ID_SUB_GRAPH_LIST     0x08001005u

#define APM_SG_PROP_ID_PERF_MODE        0x0800100eu
#define APM_SG_PROP_ID_DIRECTION        0x0800100fu
#define APM_SG_PROP_ID_SCENARIO_ID      0x08001010u
#define APM_CONT_PROP_ID_CAPABILITY_LIST 0x08001011u
#define APM_CONT_PROP_ID_GRAPH_POS      0x08001012u
#define APM_CONT_PROP_ID_STACK_SIZE     0x08001013u
#define APM_CONT_PROP_ID_PROC_DOMAIN    0x08001014u
#define APM_MOD_PROP_ID_PORT_INFO       0x08001015u

#define AR_CONTAINER_TYPE_GENERIC       0x0b001001u
#define AR_MODULE_ID_RD_SHARED_MEM_EP   0x07001001u
#define AR_MODULE_ID_PCM_CNV            0x07001003u
#define AR_MODULE_ID_CODEC_DMA_SOURCE   0x07001024u

#define AR_PARAM_ID_PCM_OUTPUT_FORMAT_CFG 0x08001008u
#define AR_PARAM_ID_HW_EP_MF_CFG        0x08001017u
#define AR_PARAM_ID_HW_EP_FRAME_SIZE_FACTOR 0x08001018u
#define AR_PARAM_ID_CODEC_DMA_INTF_CFG  0x08001063u
#define AR_PARAM_ID_HW_EP_POWER_MODE_CFG 0x08001176u

#define AR_DATA_FMT_FIXED_POINT         1u
#define AR_MEDIA_FMT_PCM                0x09001000u
#define AR_PCM_INTERLEAVED              1u
#define AR_PCM_CHANNEL_FL               1u
#define AR_LPAIF_TYPE_VA                3u
#define AR_CODEC_DMA_VA_TX0             1u
#define AR_PORT_OUT                     1u
#define AR_PORT_IN                      2u

/* Disjoint capture graph instance IDs (sound.c uses 0x4001, 0x5001..2, 0x6001..3, token 0x40000000). */
#define AR_MIC_SG_ID                    0x4003u
#define AR_MIC_CONT_DEV_ID              0x5011u
#define AR_MIC_CONT_STREAM_ID           0x5012u
#define AR_MIC_MOD_DMA_IID              0x6021u
#define AR_MIC_MOD_CNV_IID              0x6022u
#define AR_MIC_MOD_RD_SHMEM_IID         0x6023u

#define AR_DATA_CMD_RD_SHMEM_BUFFER_V2  0x0400100bu
#define AR_DATA_RSP_RD_SHMEM_BUFFER_DONE_V2 0x05001005u
#define AR_READ_DONE_V2_BYTES           56u

#define MIC_RATE                        48000u
#define MIC_PERIOD_FRAMES               960u    /* 20 ms at 48 kHz mono */
#define MIC_PERIOD_BYTES                (MIC_PERIOD_FRAMES * 2u)
#define MIC_PERIODS                     8u
#define MIC_PERIOD_STRIDE               4096u
#define GPR_MIC_TOKEN_TAG               0x50000000u
#define GPR_MIC_TOKEN_MASK              0xf0000000u
#define GPR_MIC_GEN_SHIFT               8u
#define GPR_MIC_GEN_MASK                0x00ffff00u
#define GPR_MIC_PERIOD_MASK             0x000000ffu

/* Forbidden peripherals & GPIOs (hard safety fence). */
#define FORBIDDEN_SWR3_HAPTICS          0x06ab0000u
#define FORBIDDEN_SWR4_BT               0x06ca0000u

/* SM8850 LPI TLMM pins for swr2 (TX/VA SoundWire). */
static const uint8_t swr2_lpi_pins[4] = { 0, 1, 2, 14 };
#define SWR2_LPI_PIN_COUNT              4u
/* LPI TLMM pin CFG bits: [1:0] pull (0=none, 2=bus-hold), [5:2] func (1), [8:6] drv (0=2mA), [9] oe, [11] slew */
#define LPI_CFG_MASK                    ((1u << 11) | 0x3ffu)
#define LPI_CFG_CLK                     ((1u << 11) | (1u << 2) | 0u)
#define LPI_CFG_DATA                    ((1u << 11) | (1u << 2) | 2u)

/* VA macro fs-gen, SWR clock/reset, and DEC0 registers (va-macro@0x07660000). */
#define VA_MCLK_CONTROL                 0x000u
#define VA_FS_CNT_CONTROL               0x004u
#define VA_SWR_CONTROL                  0x008u /* bit 0: SWR_CLK_EN, bit 1: SWR_RESET */
#define VA_SWR_CLK_EN                   (1u << 0)
#define VA_SWR_RESET                    (1u << 1)
#define VA_TOP_CFG0                     0x080u
#define VA_CORE_ID_0                    0x0c0u
#define VA_CORE_ID_1                    0x0c4u
#define VA_CORE_ID_2                    0x0c8u
#define VA_CORE_ID_3                    0x0ccu
#define VA_SWR_MIC_CTL0                 0x0d0u
#define VA_SWR_MIC_CTL1                 0x0d4u
#define VA_SWR_MIC_CTL2                 0x0d8u
#define VA_ADC_MUX0_CFG0                0x100u
#define VA_ADC_MUX0_CFG1                0x104u
#define VA_TX0_PATH_CTL                 0x400u
#define VA_TX0_PATH_CFG0                0x404u
#define VA_TX0_VOL_CTL                  0x40cu  /* signed 8-bit dB (0x00 = 0 dB, 1 dB/step) */
#define VA_TX0_PATH_SEC2                0x418u  /* bit 0: HPF zero-gate off (1=open), bit 1: cut-freq chg */

#define VA_HPF_4HZ                      0u
#define VA_HPF_75HZ                     1u
#define VA_HPF_150HZ                    2u
#define VA_ADC_MODE_DEFAULT             0u      /* 4.8 MHz PDM (ADC_HIFI / ADC_NORMAL) */
#define VA_ADC_MODE_LOW_PWR             1u      /* 2.4 MHz PDM (ADC_LP) */

/* SoundWire v2.0.2 (swr2@0x07630000, EE1 = CPU1 @ +0x5000) registers. */
#define SWRM_VERSION_V2_MIN             0x02000000u
#define SWRM_COMP_HW_VERSION            0x0000u
#define SWRM_COMP_CFG                   0x0004u
#define SWRM_COMP_SW_RESET              0x0008u
#define SWRM_COMP_FEATURE_CFG           0x0010u
#define SWRM_COMP_STATUS                0x0014u
#define SWRM_LINK_MANAGER_EE            0x0018u
#define SWRM_EE_CPU1                    1u
#define SWRM_COMP_PARAMS                0x0100u
#define SWRM_COMP_MASTER_ID             0x0104u
/* Shared v1/v2 CMD FIFO control/config registers (NOT moved to 0x5000). */
#define SWRM_CMD_FIFO_CMD               0x0308u
#define SWRM_CMD_FIFO_FLUSH             1u
#define SWRM_CMD_FIFO_CFG               0x0314u
#define SWRM_CMD_FIFO_CFG_CONTINUE      (1u << 31)
#define SWRM_ENUMERATOR_CFG             0x0500u
#define SWRM_ENUMERATOR_STATUS          0x0504u
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_1(m) (0x0530u + 8u * (m))
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_2(m) (0x0534u + 8u * (m))
#define SWRM_SW_RESET_STATUS            0x0700u
#define SWRM_MCP_FRAME_CTRL_BANK0       0x101cu
#define SWRM_MCP_FRAME_CTRL_BANK1       0x105cu
#define SWRM_MCP_FRAME_CTRL_BANK(m)     (0x101cu + 0x40u * (m))
#define SWRM_MCP_FRAME_CTRL_BANK_RMSK   0x00ff07ffu
#define SWRM_MCP_CFG                    0x1048u
#define SWRM_MCP_STATUS                 0x104cu
#define SWRM_MCP_SLV_STATUS             0x1090u
#define SWRM_DP_PORT_CTRL_BANK(n, m)    (0x1124u + 0x100u * ((n) - 1u) + 0x40u * (m))
#define SWRM_DP_PORT_CTRL_2_BANK(n, m)  (0x1128u + 0x100u * ((n) - 1u) + 0x40u * (m))
#define SWRM_DP_PORT_HCTRL_BANK(n, m)   (0x1134u + 0x100u * ((n) - 1u) + 0x40u * (m))
#define SWRM_DP_SAMPLECTRL2_BANK(n, m)  (0x113cu + 0x100u * ((n) - 1u) + 0x40u * (m))

/* SWR v2.0.2 EE1 (0x4000 + 0x1000 * 1) registers (MUST NOT be written unless HW_VER >= 0x02000000). */
#define SWRM_V2_INTERRUPT_STATUS        0x5000u
#define SWRM_V2_INTERRUPT_CPU_EN        0x5004u
#define SWRM_V2_INTERRUPT_CLEAR         0x5008u
#define SWRM_V2_INTERRUPT_STATUS_MASK   0x1dfdfdu
#define SWRM_V2_CMD_FIFO_WR_CMD         0x5020u
#define SWRM_V2_CMD_FIFO_RD_CMD         0x5024u
#define SWRM_V2_CMD_FIFO_RD_FIFO        0x5040u
#define SWRM_V2_CMD_FIFO_STATUS         0x5050u
#define SWRM_V2_CLK_CTRL                0x5060u
#define SWRM_V2_CLK_CTRL_CLK_START      1u
#define SWRM_V2_LINK_STATUS             0x5064u
#define SWRM_V2_LINK_STATUS_UP          1u

#define SWR_BUS_HZ                      9600000u
#define SWR_ROWS                        50u
#define SWR_COLUMNS                     2u
#define SWR_FRAME_SYNC_HZ               4000u
#define WCD9395_TX_SLAVE_ID             0x000e01170223ull

/* MIPI SoundWire 1.1 slave SCP and DP1 (port 0) registers. */
#define SWRS_SCP_INT_STATUS_MASK_1      0x0041u
#define SWRS_SCP_CONTROL                0x0044u
#define WCD9395_SCP_DEV_ID_BASE         0x0050u
#define WCD9395_SCP_DEV_ID_LEN          6u
#define SWRS_SCP_FRAME_CTRL_BANK(b)     (0x0060u + 0x10u * (b))
#define SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(b) (0x00e0u + 0x10u * (b))
#define SWRS_DP_CHANNEL_ENABLE_BANK(p, b)  (0x0120u + 0x100u * (p) + 0x10u * (b))
#define SWRS_DP_SAMPLE_CONTROL_1_BANK(p, b) (0x0122u + 0x100u * (p) + 0x10u * (b))
#define SWRS_DP_SAMPLE_CONTROL_2_BANK(p, b) (0x0123u + 0x100u * (p) + 0x10u * (b))
#define SWRS_DP_OFFSET_CONTROL_1_BANK(p, b) (0x0124u + 0x100u * (p) + 0x10u * (b))
#define SWRS_DP_OFFSET_CONTROL_2_BANK(p, b) (0x0125u + 0x100u * (p) + 0x10u * (b))
#define SWRS_DP_LANE_CONTROL_BANK(p, b)    (0x0128u + 0x100u * (p) + 0x10u * (b))

/* WCD9395 codec analog & digital registers (verified from SM8850 wcd939x_dlkm.ko). */
#define WCD9395_ANA_BIAS                0x3001u
#define WCD9395_ANA_TX_CH1              0x300eu /* bits [4:0]: ADC1 volume (0..20, 1.5 dB/step) */
#define WCD9395_ANA_TX_CH2              0x300fu /* bit 6 (0x40): HPF1_INIT */
#define WCD9395_ANA_MICB1               0x3022u /* [5:0] VOUT_CTL, [7:6] 0x40=enable */
#define WCD9395_MICB_VOUT_2700MV        0x22u   /* (2700 - 1000) / 50 from phone.dts 0xa8c */
#define WCD9395_ANA_MICB_INTERNAL_RBIAS 0x3059u
#define WCD9395_MICB1_TEST_CTL_1        0x306bu
#define WCD9395_MICB1_TEST_CTL_2        0x306cu
#define WCD9395_TX_3_4_TEST_BLK_EN2     0x308fu
#define WCD9395_ANA_TX_INIT_30CE        0x30ceu /* wcd939x_init_reg: bit 4 (0x10), bit 1 (0x02) */
#define WCD9395_TX_NEW_CH12_MUX         0x3127u /* [2:0] ADC1 MUX: 1=CH1_AMIC1 */
#define WCD9395_TXFE_ICTRL_STG2MAIN_ULP 0x31dfu
#define WCD9395_TXFE_ICTRL_STG2CASC_ULP 0x31e1u
#define WCD9395_DIGITAL_CHIP_ID0        0x3401u
#define WCD9395_DIGITAL_CHIP_ID1        0x3402u /* 0x01 = WCD939X 2.0 */
#define WCD9395_DIGITAL_SWR_TX_CLK_RATE 0x3405u /* [3:0] bank0, [7:4] bank1; 0=9.6 MHz */
#define WCD9395_DIGITAL_CDC_ANA_CLK_CTL 0x3408u /* bit 4 DIV2, bit 3 TX_CLK */
#define WCD9395_DIGITAL_CDC_DIG_CLK_CTL 0x3409u /* [7:4] TXD0..3 */
#define WCD9395_DIGITAL_CDC_TX_ANA_MODE_0_1 0x3410u /* [3:0] ADC1: 0x01=HIFI, 0x03=NORMAL (4.8M), 0x05=LP (2.4M) */
#define WCD9395_DIGITAL_CDC_ANA_TX_CLK_CTL  0x3417u /* bit 0 */
#define WCD9395_DIGITAL_CDC_REQ_CTL     0x3457u
#define WCD9395_DIGITAL_CDC_DMIC_CTL    0x345bu
#define WCD9395_DIGITAL_INIT_3581       0x3581u /* wcd939x_init_reg: 0x05 when chip rev != 2.0 */

#define WCD9395_ADC_MODE_HIFI           0x01u   /* 9.6 MHz PDM (TX-macro only; exceeds VA-macro 4.8 MHz DEC0) */
#define WCD9395_ADC_MODE_NORMAL         0x03u   /* 4.8 MHz PDM (OSR=100), VA-macro + swr2 si=3/1 verified default */
#define WCD9395_ADC_MODE_LP             0x05u   /* 2.4 MHz PDM (OSR=50), low-power hotword (swr2 si=7/3) */

/* Analog settle, HPF drain, post-unmute discard, and click-free fade-in parameters. */
#define MIC_MICBIAS_SETTLE_MS           15u     /* MICBIAS1 2.7 V RC + capsule charge settle */
#define MIC_HPF1_RELEASE_MS             80u     /* release WCD9395 ANA_TX_CH2 HPF1_INIT while muted */
#define MIC_HPF_SETTLE_MS               160u    /* switch 150 Hz -> steady voice HPF while still muted */
#define MIC_UNMUTE_MS                   220u    /* unmute VA_TX0_PATH_CTL after HPF settles */
#define MIC_POST_UNMUTE_DISCARD         2u      /* discard 2 DMA periods (~40 ms) straddling unmute */
#define MIC_FADEIN_FRAMES               960u    /* 20 ms linear software fade-in @ 48 kHz */
#define MIC_DIG_GAIN_DEFAULT            12u     /* +12 dB digital decimator gain in VA_TX0_VOL_CTL */
#define MIC_DIG_GAIN_MAX                24u     /* clamp digital gain to +24 dB to avoid clipping */

static inline void
put_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline void
put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

/* ---- MMIO block helpers --------------------------------------------------------------------------- */

struct mmio_block {
	const char *name;
	uint32_t phys;
	uint32_t size;
	vm_offset_t base;
};

static struct mmio_block blk_tlmm = { "tlmm", 0, 0x100000u, 0 };
static struct mmio_block blk_wakeup = { "tlmm-wakeup", 0, 0x1000u, 0 };
static struct mmio_block blk_lpi = { "lpi-tlmm", 0, 0x10000u, 0 };
static struct mmio_block blk_va = { "va-macro", 0, 0x1000u, 0 };
static struct mmio_block blk_tx = { "tx-macro", 0, 0x1000u, 0 };
static struct mmio_block blk_swr2 = { "swr2", 0, 0x10000u, 0 };
static uint32_t wakeup_off;
static uint32_t reset_pin;

static bool
pin_is_forbidden(uint32_t pin)
{
	/* TFA9866 I2C/resets (2, 80, 83, 160) and Primary MI2S (122..125) are strictly off-limits. */
	switch (pin) {
	case 2u:
	case 80u:
	case 83u:
	case 122u:
	case 123u:
	case 124u:
	case 125u:
	case 160u:
		return true;
	default:
		return false;
	}
}

static bool
swr_addr_is_forbidden(uint32_t phys)
{
	return phys == FORBIDDEN_SWR3_HAPTICS || phys == FORBIDDEN_SWR4_BT;
}

static bool
block_map(struct mmio_block *b)
{
	if (b->base != 0) {
		return true;
	}
	if (b->phys == 0) {
		return false;
	}
	b->base = ml_io_map(b->phys, b->size);
	if (b->base == 0) {
		say("mic_wcd9395: failed to map %s at %#x (size %#x)\n", b->name, b->phys, b->size);
		return false;
	}
	return true;
}

static uint32_t
block_rd(struct mmio_block *b, uint32_t off)
{
	if (!block_map(b)) {
		return 0xffffffffu;
	}
	return rd(b->base + off);
}

static bool
block_wr_checked(struct mmio_block *b, const char *what, uint32_t off, uint32_t val, uint32_t check_mask)
{
	uint32_t back;

	if (mic_broken || !block_map(b)) {
		return false;
	}
	wr(b->base + off, val);
	back = rd(b->base + off);
	if (check_mask != 0 && (back & check_mask) != (val & check_mask)) {
		say("mic_wcd9395: %s %s (%#x) <- %#x read back %#x (mask %#x): aborting\n",
		    b->name, what, b->phys + off, val, back, check_mask);
		mic_broken = true;
		return false;
	}
	return true;
}

static bool
block_rmw(struct mmio_block *b, const char *what, uint32_t off, uint32_t mask, uint32_t val)
{
	uint32_t cur;

	if (mic_broken || !block_map(b)) {
		return false;
	}
	cur = rd(b->base + off);
	return block_wr_checked(b, what, off, (cur & ~mask) | (val & mask), mask);
}

/* ---- AudioReach PRM votes (disjoint host port 0x2012) -------------------------------------------- */

static bool prm_lpass_on;
static bool prm_dcodec_on;
static bool prm_va_clk_on;
static bool prm_tx_clk_on;

static bool
sound_is_active(void)
{
	int32_t s = 0;

	return PE_parse_boot_argn("sound", &s, sizeof(s)) && s != 0;
}

static bool
prm_resource(const char *what, bool request, uint32_t param_id, const void *body, uint32_t body_len)
{
	uint8_t packet[16 + 16 + 32];
	uint32_t *w = (uint32_t *)packet;
	uint32_t opcode = request ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC;
	uint32_t rsp = request ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC;
	struct hakios_gpr_answer answer;

	if (body_len > 32u) {
		return false;
	}
	if (!hakios_adsp_gpr_ready()) {
		say("mic_wcd9395: %s: ADSP GPR channel not ready\n", what);
		return false;
	}
	bzero(packet, sizeof(packet));
	/* apm_cmd_header (16 bytes) */
	w[3] = 16u + body_len;
	/* apm_module_param_data (16 bytes) */
	w[4] = GPR_PRM_MODULE_IID;
	w[5] = param_id;
	w[6] = body_len;
	memcpy(packet + 32, body, body_len);

	if (!hakios_adsp_gpr(GPR_HOST_MIC_PRM_PORT, GPR_PRM_MODULE_IID, 0, opcode, packet,
	    32u + body_len, GPR_WAIT_MS, &answer)) {
		say("mic_wcd9395: %s (PRM opcode %#x on port %#x): NO ANSWER\n", what, opcode, GPR_HOST_MIC_PRM_PORT);
		return false;
	}
	if (answer.opcode == GPR_BASIC_RSP_RESULT && answer.copied >= 8u && answer.words[0] == opcode) {
		say("mic_wcd9395: %s: %s%s\n", what, answer.words[1] == 0 ? "ok" : "REFUSED: ",
		    answer.words[1] == 0 ? "" : hakios_apr_status_name(answer.words[1]));
		return false;
	}
	if (answer.opcode != rsp || answer.copied < 8u) {
		say("mic_wcd9395: %s: unexpected PRM response opcode %#x (%u bytes)\n",
		    what, answer.opcode, answer.length);
		return false;
	}
	if (answer.words[0] != param_id || answer.words[1] != 0) {
		say("mic_wcd9395: %s: PRM refused (param %#x, status %#x: %s)\n",
		    what, answer.words[0], answer.words[1], hakios_apr_status_name(answer.words[1]));
		return false;
	}
	say("mic_wcd9395: %s: ok\n", what);
	return true;
}

static bool
prm_vote_clk(const char *what, uint32_t clk_id, bool enable)
{
	if (enable) {
		struct {
			uint32_t num_clk_id;
			uint32_t clk_id;
			uint32_t clk_freq;
			uint32_t clk_attri;
			uint32_t clk_root;
		} __attribute__((packed)) req = {
			1u, clk_id, PRM_CLK_HZ_19_2M, PRM_CLK_ATTR_COUPLE_NO, 0u,
		};

		return prm_resource(what, true, PRM_PARAM_ID_RSC_AUDIO_HW_CLK, &req, sizeof(req));
	} else {
		uint32_t rel[2] = { 1u, clk_id };

		return prm_resource(what, false, PRM_PARAM_ID_RSC_AUDIO_HW_CLK, rel, sizeof(rel));
	}
}

static bool
prm_votes_on(void)
{
	uint32_t core;

	for (unsigned waited = 0; waited < GPR_READY_WAIT_MS && !hakios_adsp_gpr_ready(); waited += 10u) {
		if (mic_stopping) {
			return false;
		}
		sleep_ms(10);
	}
	if (!hakios_adsp_gpr_ready()) {
		say("mic_wcd9395: ADSP GPR did not become ready within %u ms\n", GPR_READY_WAIT_MS);
		return false;
	}

	core = PRM_HW_CORE_ID_LPASS;
	if (!prm_resource("PRM HW_CORE=1 (LPASS) request", true, PRM_PARAM_ID_RSC_HW_CORE, &core, sizeof(core))) {
		return false;
	}
	prm_lpass_on = true;

	core = PRM_HW_CORE_ID_DCODEC;
	if (!prm_resource("PRM HW_CORE=2 (DCODEC) request", true, PRM_PARAM_ID_RSC_HW_CORE, &core, sizeof(core))) {
		return false;
	}
	prm_dcodec_on = true;

	if (!prm_vote_clk("PRM va_core_clk (0x307, 19.2 MHz) request", PRM_CLK_ID_VA_CORE, true)) {
		return false;
	}
	prm_va_clk_on = true;

	if (!prm_vote_clk("PRM tx_core_clk (0x30c, 19.2 MHz) request", PRM_CLK_ID_TX_CORE, true)) {
		return false;
	}
	prm_tx_clk_on = true;
	return true;
}

static void
prm_votes_off(bool allow_gpr)
{
	if (!allow_gpr || !hakios_adsp_gpr_ready()) {
		prm_tx_clk_on = false;
		prm_va_clk_on = false;
		prm_dcodec_on = false;
		prm_lpass_on = false;
		return;
	}
	if (prm_tx_clk_on) {
		(void)prm_vote_clk("PRM tx_core_clk (0x30c) release", PRM_CLK_ID_TX_CORE, false);
		prm_tx_clk_on = false;
	}
	if (prm_va_clk_on) {
		(void)prm_vote_clk("PRM va_core_clk (0x307) release", PRM_CLK_ID_VA_CORE, false);
		prm_va_clk_on = false;
	}
	if (prm_dcodec_on) {
		uint32_t core = PRM_HW_CORE_ID_DCODEC;

		(void)prm_resource("PRM HW_CORE=2 (DCODEC) release", false, PRM_PARAM_ID_RSC_HW_CORE, &core, sizeof(core));
		prm_dcodec_on = false;
	}
	if (prm_lpass_on) {
		/* Never drop HW_CORE=1 (LPASS) if sound.c is active. */
		if (sound_is_active()) {
			say("mic_wcd9395: preserving PRM HW_CORE=1 (LPASS) because sound is active\n");
		} else {
			uint32_t core = PRM_HW_CORE_ID_LPASS;

			(void)prm_resource("PRM HW_CORE=1 (LPASS) release", false, PRM_PARAM_ID_RSC_HW_CORE, &core, sizeof(core));
		}
		prm_lpass_on = false;
	}
}

/* ---- Stage M2.1: strictly read-only MMIO inspection ----------------------------------------------- */

static uint64_t
swr2_slave_dev_id(uint8_t dev)
{
	uint32_t lo = block_rd(&blk_swr2, SWRM_ENUMERATOR_SLAVE_DEV_ID_1(dev));
	uint32_t hi = block_rd(&blk_swr2, SWRM_ENUMERATOR_SLAVE_DEV_ID_2(dev));

	return (((uint64_t)hi << 32) | lo) & 0xffffffffffffull;
}

static uint8_t
swr2_find_wcd9395_tx(uint32_t *status_out)
{
	uint32_t slv_status = block_rd(&blk_swr2, SWRM_MCP_SLV_STATUS);

	for (uint8_t d = 1; d <= 11; d++) {
		uint64_t id = swr2_slave_dev_id(d);
		uint32_t st = (slv_status >> (2u * d)) & 3u;

		if (id == WCD9395_TX_SLAVE_ID && (st == 1u || st == 2u)) {
			if (status_out != NULL) {
				*status_out = st;
			}
			return d;
		}
	}
	return 0;
}

static void
swr2_dump_diag(const char *why)
{
	say("mic_wcd9395: DIAG[%s] va@%#x: MCLK=%#x FS=%#x SWR_CTL=%#x TOP0=%#x ID=%#x/%#x/%#x/%#x\n",
	    why, blk_va.phys,
	    block_rd(&blk_va, VA_MCLK_CONTROL), block_rd(&blk_va, VA_FS_CNT_CONTROL),
	    block_rd(&blk_va, VA_SWR_CONTROL), block_rd(&blk_va, VA_TOP_CFG0),
	    block_rd(&blk_va, VA_CORE_ID_0), block_rd(&blk_va, VA_CORE_ID_1),
	    block_rd(&blk_va, VA_CORE_ID_2), block_rd(&blk_va, VA_CORE_ID_3));
	say("mic_wcd9395: DIAG[%s] tx@%#x: MCLK=%#x FS=%#x SWR_CTL=%#x TOP0=%#x\n",
	    why, blk_tx.phys,
	    block_rd(&blk_tx, VA_MCLK_CONTROL), block_rd(&blk_tx, VA_FS_CNT_CONTROL),
	    block_rd(&blk_tx, VA_SWR_CONTROL), block_rd(&blk_tx, VA_TOP_CFG0));
	say("mic_wcd9395: DIAG[%s] swr2 core: VER=%#x CFG=%#x FEAT=%#x COMP_ST=%#x EE=%#x PARAMS=%#x MID=%#x RST_ST=%#x\n",
	    why,
	    block_rd(&blk_swr2, SWRM_COMP_HW_VERSION), block_rd(&blk_swr2, SWRM_COMP_CFG),
	    block_rd(&blk_swr2, SWRM_COMP_FEATURE_CFG), block_rd(&blk_swr2, SWRM_COMP_STATUS),
	    block_rd(&blk_swr2, SWRM_LINK_MANAGER_EE), block_rd(&blk_swr2, SWRM_COMP_PARAMS),
	    block_rd(&blk_swr2, SWRM_COMP_MASTER_ID), block_rd(&blk_swr2, SWRM_SW_RESET_STATUS));
	say("mic_wcd9395: DIAG[%s] swr2 mcp: FIFO_CFG=%#x ENUM_CFG=%#x ENUM_ST=%#x FRM0=%#x FRM1=%#x MCP_CFG=%#x MCP_ST=%#x SLV_ST=%#x\n",
	    why,
	    block_rd(&blk_swr2, SWRM_CMD_FIFO_CFG), block_rd(&blk_swr2, SWRM_ENUMERATOR_CFG),
	    block_rd(&blk_swr2, SWRM_ENUMERATOR_STATUS), block_rd(&blk_swr2, SWRM_MCP_FRAME_CTRL_BANK0),
	    block_rd(&blk_swr2, SWRM_MCP_FRAME_CTRL_BANK1), block_rd(&blk_swr2, SWRM_MCP_CFG),
	    block_rd(&blk_swr2, SWRM_MCP_STATUS), block_rd(&blk_swr2, SWRM_MCP_SLV_STATUS));
	say("mic_wcd9395: DIAG[%s] swr2 v2(EE1): IRQ_ST=%#x IRQ_EN=%#x FIFO_ST=%#x CLK_CTL=%#x LINK_ST=%#x\n",
	    why,
	    block_rd(&blk_swr2, SWRM_V2_INTERRUPT_STATUS), block_rd(&blk_swr2, SWRM_V2_INTERRUPT_CPU_EN),
	    block_rd(&blk_swr2, SWRM_V2_CMD_FIFO_STATUS), block_rd(&blk_swr2, SWRM_V2_CLK_CTRL),
	    block_rd(&blk_swr2, SWRM_V2_LINK_STATUS));
	{
		uint32_t slv_st = block_rd(&blk_swr2, SWRM_MCP_SLV_STATUS);

		for (uint8_t d = 0; d <= 11; d++) {
			uint64_t id = (d > 0) ? swr2_slave_dev_id(d) : 0ull;
			uint32_t st = (slv_st >> (2u * d)) & 3u;

			if (id != 0 || st != 0) {
				say("mic_wcd9395: DIAG[%s] swr2 dev %u: ID=0x%012llx status=%u\n", why, d, id, st);
			}
		}
	}
}

/* Pure read-only probe: ZERO MMIO writes anywhere. */
static void
probe_readonly(void)
{
	uint32_t cfg, io, wake, ver, comp_st, link_st, params, slv_st;
	unsigned found = 0;

	cfg = block_rd(&blk_tlmm, 0x1000u * reset_pin);
	io = block_rd(&blk_tlmm, 0x1000u * reset_pin + 4u);
	wake = block_rd(&blk_wakeup, wakeup_off);
	say("mic_wcd9395: RO tlmm gpio%u CFG=%#x IO=%#x wakeup(%#x)=%#x\n",
	    reset_pin, cfg, io, blk_wakeup.phys + wakeup_off, wake);

	for (unsigned i = 0; i < SWR2_LPI_PIN_COUNT; i++) {
		uint32_t pin = swr2_lpi_pins[i];
		uint32_t pcfg = block_rd(&blk_lpi, 0x1000u * pin);
		uint32_t pio = block_rd(&blk_lpi, 0x1000u * pin + 4u);

		say("mic_wcd9395: RO lpi-tlmm gpio%u CFG=%#x (pull=%u func=%u drv=%u oe=%u slew=%u) IO=%#x\n",
		    pin, pcfg, pcfg & 3u, (pcfg >> 2) & 0xfu, (pcfg >> 6) & 7u,
		    (pcfg >> 9) & 1u, (pcfg >> 11) & 1u, pio);
	}

	say("mic_wcd9395: RO va-macro@%#x MCLK=%#x FS=%#x SWR_CTL=%#x TOP0=%#x | tx-macro@%#x MCLK=%#x FS=%#x SWR_CTL=%#x TOP0=%#x\n",
	    blk_va.phys,
	    block_rd(&blk_va, VA_MCLK_CONTROL), block_rd(&blk_va, VA_FS_CNT_CONTROL),
	    block_rd(&blk_va, VA_SWR_CONTROL), block_rd(&blk_va, VA_TOP_CFG0),
	    blk_tx.phys,
	    block_rd(&blk_tx, VA_MCLK_CONTROL), block_rd(&blk_tx, VA_FS_CNT_CONTROL),
	    block_rd(&blk_tx, VA_SWR_CONTROL), block_rd(&blk_tx, VA_TOP_CFG0));

	ver = block_rd(&blk_swr2, SWRM_COMP_HW_VERSION);
	comp_st = block_rd(&blk_swr2, SWRM_COMP_STATUS);
	link_st = block_rd(&blk_swr2, SWRM_V2_LINK_STATUS);
	params = block_rd(&blk_swr2, SWRM_COMP_PARAMS);
	slv_st = block_rd(&blk_swr2, SWRM_MCP_SLV_STATUS);
	say("mic_wcd9395: RO swr2@%#x COMP_HW_VERSION=%#x COMP_STATUS=%#x V2_LINK_STATUS=%#x PARAMS=%#x MCP_SLV_STATUS=%#x\n",
	    blk_swr2.phys, ver, comp_st, link_st, params, slv_st);

	for (uint8_t d = 1; d <= 11; d++) {
		uint64_t id = swr2_slave_dev_id(d);
		uint32_t st = (slv_st >> (2u * d)) & 3u;

		if (id != 0 || st != 0) {
			say("mic_wcd9395: RO swr2 dev %u: ID=0x%012llx status=%u%s\n",
			    d, id, st, id == WCD9395_TX_SLAVE_ID ? " (WCD9395-TX)" : "");
			found++;
		}
	}
	if (found == 0) {
		say("mic_wcd9395: RO swr2: no enumerated slaves\n");
	}
}

/* ---- Stage M2.2: guarded SWR v2.0.2 bring-up + WCD9395 SCP ID read -------------------------------- */

static uint32_t saved_lpi_cfg[SWR2_LPI_PIN_COUNT];
static uint32_t saved_lpi_io[SWR2_LPI_PIN_COUNT];
static bool lpi_taken;

static uint32_t saved_va_mclk, saved_va_fs, saved_va_swr, saved_va_top;
static bool va_taken;

static uint32_t saved_reset_cfg, saved_reset_io;
static bool reset_taken;

static bool swr2_started;
static uint8_t cmd_read_id;
static uint8_t codec_dev;

static bool
lpi_pins_configure(void)
{
	if (!block_map(&blk_lpi)) {
		return false;
	}
	for (unsigned i = 0; i < SWR2_LPI_PIN_COUNT; i++) {
		uint32_t pin = swr2_lpi_pins[i];

		saved_lpi_cfg[i] = rd(blk_lpi.base + 0x1000u * pin);
		saved_lpi_io[i] = rd(blk_lpi.base + 0x1000u * pin + 4u);
	}
	lpi_taken = true;

	for (unsigned i = 0; i < SWR2_LPI_PIN_COUNT; i++) {
		uint32_t pin = swr2_lpi_pins[i];
		uint32_t cfg = (i == 0) ? LPI_CFG_CLK : LPI_CFG_DATA;

		if (!block_rmw(&blk_lpi, i == 0 ? "swr2 clk cfg" : "swr2 data cfg",
		    0x1000u * pin, LPI_CFG_MASK, cfg) ||
		    !block_rmw(&blk_lpi, "swr2 pin io", 0x1000u * pin + 4u, 2u, 0u)) {
			return false;
		}
	}
	say("mic_wcd9395: LPI TLMM pins 0,1,2,14 configured (func1, 2mA, slew bit 11=1, DATA0-2 bus-hold)\n");
	return true;
}

static void
lpi_pins_restore(void)
{
	if (!lpi_taken || blk_lpi.base == 0) {
		return;
	}
	mic_broken = false;
	for (unsigned i = 0; i < SWR2_LPI_PIN_COUNT; i++) {
		uint32_t pin = swr2_lpi_pins[i];

		(void)block_rmw(&blk_lpi, "restore cfg", 0x1000u * pin, LPI_CFG_MASK, saved_lpi_cfg[i]);
		(void)block_rmw(&blk_lpi, "restore io", 0x1000u * pin + 4u, 2u, saved_lpi_io[i]);
	}
	lpi_taken = false;
}

static bool
va_fsgen_on(void)
{
	if (!block_map(&blk_va)) {
		return false;
	}
	saved_va_mclk = rd(blk_va.base + VA_MCLK_CONTROL);
	saved_va_fs = rd(blk_va.base + VA_FS_CNT_CONTROL);
	saved_va_swr = rd(blk_va.base + VA_SWR_CONTROL);
	saved_va_top = rd(blk_va.base + VA_TOP_CFG0);
	va_taken = true;

	/*
	 * Enable VA macro MCLK + FS generator (phone.dts qcom,fs-gen-sequence), then assert
	 * SWR_RESET (bit 1), enable SWR_CLK_EN (bit 0), and deassert SWR_RESET on
	 * VA_SWR_CONTROL (+0x008) per Qualcomm va-macro.c / upstream lpass-va-macro.c.
	 * Without VA_SWR_CONTROL bit 0 set and bit 1 cleared, swr2's core clock domain
	 * (including MCP_FRAME_CTRL_BANK0 @ +0x101c) stays gated/reset and reads back 0.
	 */
	if (!block_rmw(&blk_va, "VA_MCLK_CONTROL", VA_MCLK_CONTROL, 0x1u, 0x1u) ||
	    !block_rmw(&blk_va, "VA_FS_CNT_CONTROL (reset)", VA_FS_CNT_CONTROL, 0x3u, 0x3u) ||
	    !block_rmw(&blk_va, "VA_FS_CNT_CONTROL (run)", VA_FS_CNT_CONTROL, 0x3u, 0x1u) ||
	    !block_rmw(&blk_va, "VA_TOP_CFG0", VA_TOP_CFG0, 0x2u, 0x2u) ||
	    !block_rmw(&blk_va, "VA_SWR_CONTROL (reset)", VA_SWR_CONTROL, VA_SWR_RESET, VA_SWR_RESET) ||
	    !block_rmw(&blk_va, "VA_SWR_CONTROL (clk on)", VA_SWR_CONTROL, VA_SWR_CLK_EN, VA_SWR_CLK_EN)) {
		return false;
	}
	sleep_ms(1);
	if (!block_rmw(&blk_va, "VA_SWR_CONTROL (unreset)", VA_SWR_CONTROL, VA_SWR_RESET, 0u)) {
		return false;
	}
	sleep_ms(1);
	say("mic_wcd9395: va-macro fs-gen + SWR clock enabled (+0x000, +0x004, +0x008=%#x, +0x080)\n",
	    block_rd(&blk_va, VA_SWR_CONTROL));
	return true;
}

static void
va_fsgen_restore(void)
{
	if (!va_taken || blk_va.base == 0) {
		return;
	}
	mic_broken = false;
	(void)block_rmw(&blk_va, "restore VA_SWR_CONTROL", VA_SWR_CONTROL,
	    VA_SWR_CLK_EN | VA_SWR_RESET, saved_va_swr);
	(void)block_rmw(&blk_va, "restore VA_TOP_CFG0", VA_TOP_CFG0, 0x2u, saved_va_top);
	(void)block_rmw(&blk_va, "restore VA_FS_CNT_CONTROL", VA_FS_CNT_CONTROL, 0x3u, saved_va_fs);
	(void)block_rmw(&blk_va, "restore VA_MCLK_CONTROL", VA_MCLK_CONTROL, 0x1u, saved_va_mclk);
	va_taken = false;
}

static bool
codec_reset_pulse(void)
{
	uint32_t cfg_off = 0x1000u * reset_pin;
	uint32_t io_off = cfg_off + 4u;
	/* func 0 (GPIO), pull 0 (none), drive 4 mA (1 << 6), OE=1 (1 << 9) */
	uint32_t out_cfg = (1u << 6) | (1u << 9);

	if (pin_is_forbidden(reset_pin) || !block_map(&blk_tlmm)) {
		return false;
	}
	saved_reset_cfg = rd(blk_tlmm.base + cfg_off);
	saved_reset_io = rd(blk_tlmm.base + io_off);
	reset_taken = true;

	say("mic_wcd9395: pulsing WCD9395 reset on TLMM gpio%u (low 20 ms -> high 20 ms)\n", reset_pin);
	if (!block_rmw(&blk_tlmm, "codec reset low", io_off, 2u, 0u) ||
	    !block_rmw(&blk_tlmm, "codec reset cfg", cfg_off, 0x3ffu, out_cfg)) {
		return false;
	}
	sleep_ms(20);
	if (!block_rmw(&blk_tlmm, "codec reset high", io_off, 2u, 2u)) {
		return false;
	}
	sleep_ms(20);
	return true;
}

static void
codec_reset_restore(void)
{
	uint32_t cfg_off = 0x1000u * reset_pin;
	uint32_t io_off = cfg_off + 4u;

	if (!reset_taken || blk_tlmm.base == 0 || pin_is_forbidden(reset_pin)) {
		return;
	}
	mic_broken = false;
	(void)block_rmw(&blk_tlmm, "restore codec reset io", io_off, 2u, saved_reset_io);
	(void)block_rmw(&blk_tlmm, "restore codec reset cfg", cfg_off, 0x3ffu, saved_reset_cfg);
	reset_taken = false;
}

static bool
swr2_master_start(void)
{
	uint32_t ssp = (SWR_BUS_HZ * 2u) / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ);
	uint32_t frame = (1u << 3) | ((ssp - 1u) << 16); /* 50 rows x 2 cols @ 9.6 MHz, 4 kHz fs */
	uint32_t frame_back, mcp_cfg, rst_st;
	bool linked = false;

	if (!block_map(&blk_swr2)) {
		return false;
	}
	swr2_started = true;

	/*
	 * Reset and bring up SWRM v2.0.2 master (EE1 = CPU1) with auto-enumeration, following
	 * Qualcomm swr-mstr-ctrl.c (CONFIG_SWRM_VER_2P0) and upstream drivers/soundwire/qcom.c.
	 */
	if (!block_wr_checked(&blk_swr2, "COMP_SW_RESET (1)", SWRM_COMP_SW_RESET, 1u, 0u)) {
		swr2_dump_diag("COMP_SW_RESET_1");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "COMP_SW_RESET (2)", SWRM_COMP_SW_RESET, 1u, 0u)) {
		swr2_dump_diag("COMP_SW_RESET_2");
		return false;
	}
	sleep_ms(2);
	rst_st = block_rd(&blk_swr2, SWRM_SW_RESET_STATUS);
	if (rst_st != 0u) {
		say("mic_wcd9395: swr2 SW_RESET_STATUS=%#x after reset\n", rst_st);
	}

	/*
	 * Write frame control for bank 0 and bank 1. Require at least row/col bits [7:0] to
	 * latch (catches clock-gated / unreset SWR core domain where readback is 0), and log
	 * if SSP_PERIOD/CLK_DIV bits [23:8] differ from expected SWRM_MCP_FRAME_CTRL_BANK_RMSK.
	 */
	if (!block_wr_checked(&blk_swr2, "MCP_FRAME_CTRL_BANK0", SWRM_MCP_FRAME_CTRL_BANK0,
	    frame, 0x000000ffu)) {
		swr2_dump_diag("MCP_FRAME_CTRL_BANK0");
		return false;
	}
	frame_back = block_rd(&blk_swr2, SWRM_MCP_FRAME_CTRL_BANK0);
	if ((frame_back & SWRM_MCP_FRAME_CTRL_BANK_RMSK) != (frame & SWRM_MCP_FRAME_CTRL_BANK_RMSK)) {
		say("mic_wcd9395: note: MCP_FRAME_CTRL_BANK0 wrote %#x read back %#x\n", frame, frame_back);
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "MCP_FRAME_CTRL_BANK1", SWRM_MCP_FRAME_CTRL_BANK1, frame, 0u)) {
		swr2_dump_diag("MCP_FRAME_CTRL_BANK1");
		return false;
	}
	spin_us(50);

	mcp_cfg = (block_rd(&blk_swr2, SWRM_MCP_CFG) & ~0x3e0000u) | (0x1fu << 17);
	if (!block_wr_checked(&blk_swr2, "ENUMERATOR_CFG (auto)", SWRM_ENUMERATOR_CFG, 1u, 1u)) {
		swr2_dump_diag("ENUMERATOR_CFG");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "MCP_CFG (31 pings)", SWRM_MCP_CFG, mcp_cfg, 0x3e0000u)) {
		swr2_dump_diag("MCP_CFG");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "CMD_FIFO_CFG (3 retries)", SWRM_CMD_FIFO_CFG, 3u, 0x7u)) {
		swr2_dump_diag("CMD_FIFO_CFG");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "LINK_MANAGER_EE (CPU1)", SWRM_LINK_MANAGER_EE, SWRM_EE_CPU1, 0xfu)) {
		swr2_dump_diag("LINK_MANAGER_EE");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "COMP_CFG (pulse irqs)", SWRM_COMP_CFG, 2u, 0u)) {
		swr2_dump_diag("COMP_CFG_PULSE");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "V2_INTERRUPT_CLEAR", SWRM_V2_INTERRUPT_CLEAR, 0xffffffffu, 0u)) {
		swr2_dump_diag("V2_INTERRUPT_CLEAR");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "V2_INTERRUPT_CPU_EN", SWRM_V2_INTERRUPT_CPU_EN,
	    SWRM_V2_INTERRUPT_STATUS_MASK, 0u)) {
		swr2_dump_diag("V2_INTERRUPT_CPU_EN");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "COMP_CFG (on)", SWRM_COMP_CFG, 3u, 0u)) {
		swr2_dump_diag("COMP_CFG_ON");
		return false;
	}
	spin_us(50);
	if (!block_wr_checked(&blk_swr2, "V2_CLK_CTRL (start)", SWRM_V2_CLK_CTRL,
	    SWRM_V2_CLK_CTRL_CLK_START, 0u)) {
		swr2_dump_diag("V2_CLK_CTRL");
		return false;
	}
	spin_us(100);

	/* SWRM v2.0+: poll EE1 V2_LINK_STATUS (0x5064) bit 0, NOT legacy COMP_STATUS (0x0014). */
	for (unsigned i = 0; i < 100u && !linked; i++) {
		if (mic_stopping) {
			return false;
		}
		linked = (block_rd(&blk_swr2, SWRM_V2_LINK_STATUS) & SWRM_V2_LINK_STATUS_UP) != 0;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic_wcd9395: swr2 link %s (V2_LINK_STATUS=%#x COMP_STATUS=%#x V2_IRQ=%#x MCP_STATUS=%#x)\n",
	    linked ? "UP" : "FAILED",
	    block_rd(&blk_swr2, SWRM_V2_LINK_STATUS),
	    block_rd(&blk_swr2, SWRM_COMP_STATUS),
	    block_rd(&blk_swr2, SWRM_V2_INTERRUPT_STATUS),
	    block_rd(&blk_swr2, SWRM_MCP_STATUS));
	if (!linked) {
		swr2_dump_diag("link_timeout");
		return false;
	}

	return block_wr_checked(&blk_swr2, "CMD_FIFO_CFG (continue)", SWRM_CMD_FIFO_CFG,
	    block_rd(&blk_swr2, SWRM_CMD_FIFO_CFG) | SWRM_CMD_FIFO_CFG_CONTINUE, 0u);
}

static void
swr2_master_stop(void)
{
	if (!swr2_started || blk_swr2.base == 0) {
		return;
	}
	mic_broken = false;
	(void)block_wr_checked(&blk_swr2, "COMP_CFG (off)", SWRM_COMP_CFG, 0u, 0u);
	(void)block_wr_checked(&blk_swr2, "V2_INTERRUPT_CPU_EN (off)", SWRM_V2_INTERRUPT_CPU_EN, 0u, 0u);
	(void)block_wr_checked(&blk_swr2, "V2_INTERRUPT_CLEAR", SWRM_V2_INTERRUPT_CLEAR, 0xffffffffu, 0u);
	(void)block_wr_checked(&blk_swr2, "V2_CLK_CTRL (stop)", SWRM_V2_CLK_CTRL, 0u, 0u);
	(void)block_wr_checked(&blk_swr2, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1u, 0u);
	swr2_started = false;
}

/* Read one byte from a SoundWire slave via SWR v2.0.2 CMD FIFO (0x5024 / 0x5040 / 0x5050). */
static bool
swr2_v2_read_reg(uint8_t dev, uint16_t reg, uint8_t *val_out)
{
	uint32_t ans = 0;
	uint32_t wr_depth;
	uint32_t cmd;

	if (blk_swr2.base == 0 || val_out == NULL) {
		return false;
	}
	wr_depth = (rd(blk_swr2.base + SWRM_COMP_PARAMS) >> 10) & 0x1fu;
	if (wr_depth == 0u) {
		wr_depth = 8u;
	}
	for (unsigned i = 0; i < 20u; i++) {
		if (((rd(blk_swr2.base + SWRM_V2_CMD_FIFO_STATUS) >> 8) & 0x1fu) < wr_depth) {
			break;
		}
		spin_us(500);
	}
	spin_us(100);

	cmd_read_id = (cmd_read_id < 14u) ? (uint8_t)(cmd_read_id + 1u) : 1u;
	cmd = (uint32_t)reg | ((uint32_t)cmd_read_id << 16) | ((uint32_t)dev << 20) | (1u << 24);
	wr(blk_swr2.base + SWRM_V2_CMD_FIFO_RD_CMD, cmd);
	spin_us(255);

	for (unsigned tries = 0; tries < 4u; tries++) {
		bool ready = false;

		for (unsigned i = 0; i < 20u; i++) {
			if (((rd(blk_swr2.base + SWRM_V2_CMD_FIFO_STATUS) >> 16) & 0x1fu) != 0) {
				ready = true;
				break;
			}
			spin_us(500);
		}
		if (!ready) {
			break;
		}
		ans = rd(blk_swr2.base + SWRM_V2_CMD_FIFO_RD_FIFO);
		if (((ans >> 8) & 0xfu) == cmd_read_id) {
			*val_out = (uint8_t)(ans & 0xffu);
			return true;
		}
		spin_us(505);
		if (tries == 2u) {
			wr(blk_swr2.base + SWRM_V2_CMD_FIFO_RD_CMD, cmd);
			spin_us(255);
		}
	}
	say("mic_wcd9395: swr2 v2 RD dev %u reg %#x failed (fifo_status=%#x last=%#x)\n",
	    dev, reg, rd(blk_swr2.base + SWRM_V2_CMD_FIFO_STATUS), ans);
	wr(blk_swr2.base + SWRM_CMD_FIFO_CMD, SWRM_CMD_FIFO_FLUSH);
	return false;
}

static bool
stage_m22_enum_and_scp_id(void)
{
	uint32_t ver, st = 0;
	uint8_t dev = 0;
	uint8_t scp[WCD9395_SCP_DEV_ID_LEN];
	bool ok = true;

	/* Safety gate: MUST verify COMP_HW_VERSION >= 0x02000000 BEFORE any write. */
	ver = block_rd(&blk_swr2, SWRM_COMP_HW_VERSION);
	if (ver < SWRM_VERSION_V2_MIN || ver == 0xffffffffu) {
		say("mic_wcd9395: REFUSING SWR v2.0.2 writes: swr2 COMP_HW_VERSION=%#x (< %#x)\n",
		    ver, SWRM_VERSION_V2_MIN);
		return false;
	}
	say("mic_wcd9395: verified swr2 v2.x hardware (COMP_HW_VERSION=%#x)\n", ver);

	if (!lpi_pins_configure()) {
		return false;
	}
	if (!va_fsgen_on()) {
		return false;
	}

	/* Guarded reset: pulse TLMM GPIO 161 ONLY if WCD9395 TX slave is not already attached. */
	dev = swr2_find_wcd9395_tx(&st);
	if (dev != 0) {
		say("mic_wcd9395: WCD9395 TX slave 0x%012llx already attached as dev %u (status=%u); skipping gpio%u reset\n",
		    WCD9395_TX_SLAVE_ID, dev, st, reset_pin);
	} else {
		if (!codec_reset_pulse()) {
			return false;
		}
	}

	if (dev == 0 || (block_rd(&blk_swr2, SWRM_V2_LINK_STATUS) & SWRM_V2_LINK_STATUS_UP) == 0) {
		if (!swr2_master_start()) {
			return false;
		}
		for (unsigned waited = 0; waited < 200u && dev == 0; waited++) {
			if (mic_stopping) {
				return false;
			}
			dev = swr2_find_wcd9395_tx(&st);
			if (dev == 0) {
				sleep_ms(1);
			}
		}
	}
	if (dev == 0) {
		uint32_t slv_st = block_rd(&blk_swr2, SWRM_MCP_SLV_STATUS);

		say("mic_wcd9395: WCD9395 TX slave 0x%012llx did not attach (MCP_SLV_STATUS=%#x)\n",
		    WCD9395_TX_SLAVE_ID, slv_st);
		swr2_dump_diag("slave_not_attached");
		if ((slv_st & 3u) == 1u) {
			uint8_t dev0_scp[WCD9395_SCP_DEV_ID_LEN];
			bool d0_ok = true;

			bzero(dev0_scp, sizeof(dev0_scp));
			for (unsigned i = 0; i < WCD9395_SCP_DEV_ID_LEN; i++) {
				if (!swr2_v2_read_reg(0u, (uint16_t)(WCD9395_SCP_DEV_ID_BASE + i), &dev0_scp[i])) {
					d0_ok = false;
					break;
				}
			}
			if (d0_ok) {
				say("mic_wcd9395: DIAG unenumerated dev0 SCP ID = %02x %02x %02x %02x %02x %02x\n",
				    dev0_scp[0], dev0_scp[1], dev0_scp[2], dev0_scp[3], dev0_scp[4], dev0_scp[5]);
			}
		}
		return false;
	}
	say("mic_wcd9395: WCD9395 TX slave attached as dev %u (ID=0x%012llx status=%u)\n",
	    dev, WCD9395_TX_SLAVE_ID, st);
	codec_dev = dev;

	/* Read WCD9395 SCP Device ID (0x0050..0x0055) via SWR v2.0.2 CMD FIFO. */
	bzero(scp, sizeof(scp));
	for (unsigned i = 0; i < WCD9395_SCP_DEV_ID_LEN; i++) {
		if (!swr2_v2_read_reg(dev, (uint16_t)(WCD9395_SCP_DEV_ID_BASE + i), &scp[i])) {
			ok = false;
			break;
		}
	}
	if (!ok) {
		return false;
	}
	say("mic_wcd9395: WCD9395 SCP ID (0x0050..0x0055) = %02x %02x %02x %02x %02x %02x\n",
	    scp[0], scp[1], scp[2], scp[3], scp[4], scp[5]);

	/* Optional diagnostic read of digital chip ID bytes (0x3401..0x3404). */
	{
		uint8_t cid[4] = { 0, 0, 0, 0 };
		bool cid_ok = true;

		for (unsigned i = 0; i < 4u; i++) {
			if (!swr2_v2_read_reg(dev, (uint16_t)(WCD9395_DIGITAL_CHIP_ID0 + i), &cid[i])) {
				cid_ok = false;
				break;
			}
		}
		if (cid_ok) {
			say("mic_wcd9395: WCD9395 DIGITAL_CHIP_ID (0x3401..0x3404) = %02x %02x %02x %02x\n",
			    cid[0], cid[1], cid[2], cid[3]);
		}
	}
	return true;
}

/* ---- Stage M2.3: WCD9395 AMIC1 + swr2 DP + VA DEC0 + AudioReach GPR capture ----------------------- */

static uint32_t mic_secs = 3u;
static uint32_t mic_gain = 6u;          /* ADC1 analog PGA gain: 6 = +9.0 dB (0..20, 1.5 dB/step) */
static uint32_t mic_dig_gain = MIC_DIG_GAIN_DEFAULT; /* VA DEC0 digital gain: 12 = +12 dB (0..24 dB) */
static uint32_t mic_adc_mode = WCD9395_ADC_MODE_NORMAL; /* 0x03=ADC_NORMAL (4.8M, default), 0x05=ADC_LP (2.4M) */
static uint32_t mic_hpf = VA_HPF_150HZ; /* steady-state VA HPF cutoff: 0=4 Hz, 1=75 Hz, 2=150 Hz (default) */
static uint32_t mic_swr_port = 2u;      /* phone.dts: master_ch_type 0x2e (ADC1) -> swr2 Master Port 2 */
static uint32_t mic_input = 1u;         /* VA_ADC_MUX0_CFG0: 1=SWR_MIC0 (SM8850 swr2 Master Port 2 ch0 = ADC1; 0=ZERO) */

static bool wcd_amic_on;
static bool swr_dp_on;

static bool va_dec0_taken;
static uint32_t saved_va_swr_mic[3];
static uint32_t saved_va_mux0_cfg0, saved_va_mux0_cfg1;
static uint32_t saved_va_tx0_ctl, saved_va_tx0_cfg0, saved_va_tx0_vol, saved_va_tx0_sec2;

/* Write one byte to a SoundWire slave via SWR v2.0.2 CMD FIFO (0x5020 WR_CMD / 0x5050 STATUS). */
static bool
swr2_v2_write_raw(uint8_t dev, uint16_t reg, uint8_t val, uint8_t id)
{
	uint32_t wr_depth;
	uint32_t cmd;

	if (blk_swr2.base == 0) {
		return false;
	}
	wr_depth = (rd(blk_swr2.base + SWRM_COMP_PARAMS) >> 10) & 0x1fu;
	if (wr_depth == 0u) {
		wr_depth = 8u;
	}
	for (unsigned i = 0; i < 20u; i++) {
		if (((rd(blk_swr2.base + SWRM_V2_CMD_FIFO_STATUS) >> 8) & 0x1fu) < wr_depth) {
			break;
		}
		spin_us(500);
	}
	spin_us(100);
	cmd = (uint32_t)reg | ((uint32_t)(id & 0xfu) << 16) | ((uint32_t)(dev & 0xfu) << 20) |
	    ((uint32_t)val << 24);
	wr(blk_swr2.base + SWRM_V2_CMD_FIFO_WR_CMD, cmd);
	spin_us(255);
	return true;
}

static bool
swr2_v2_broadcast(uint16_t reg, uint8_t val)
{
	return swr2_v2_write_raw(0xfu, reg, val, 0xfu);
}

static bool
codec_put(const char *what, uint16_t reg, uint8_t val, bool verify)
{
	uint8_t back = 0;

	if (mic_broken || codec_dev == 0) {
		return false;
	}
	if (!swr2_v2_write_raw(codec_dev, reg, val, 0u)) {
		mic_broken = true;
		return false;
	}
	if (verify) {
		if (!swr2_v2_read_reg(codec_dev, reg, &back) || back != val) {
			say("mic_wcd9395: WCD9395 %s (%#x) <- %#x read back %#x: aborting\n",
			    what, reg, val, back);
			mic_broken = true;
			return false;
		}
	}
	return true;
}

static bool
codec_bits(const char *what, uint16_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0, want, back = 0;

	if (mic_broken || codec_dev == 0) {
		return false;
	}
	if (!swr2_v2_read_reg(codec_dev, reg, &cur)) {
		say("mic_wcd9395: WCD9395 %s (%#x) read failed: aborting\n", what, reg);
		mic_broken = true;
		return false;
	}
	want = (uint8_t)((cur & ~mask) | (val & mask));
	if (!swr2_v2_write_raw(codec_dev, reg, want, 0u)) {
		mic_broken = true;
		return false;
	}
	if (!swr2_v2_read_reg(codec_dev, reg, &back) || (back & mask) != (val & mask)) {
		say("mic_wcd9395: WCD9395 %s (%#x) <- %#x read back %#x (mask %#x): aborting\n",
		    what, reg, want, back, mask);
		mic_broken = true;
		return false;
	}
	return true;
}

static bool
wcd9395_codec_init(void)
{
	/* Broadcast SCP interrupt status mask (matches swrm_runtime_resume). */
	if (!swr2_v2_broadcast(SWRS_SCP_INT_STATUS_MASK_1, 0x04u)) {
		return false;
	}
	sleep_ms(10);

	/* Analog bias precharge sequence (wcd939x_init_reg @ 0xdee0). */
	if (!codec_bits("ANA_BIAS (precharge)", WCD9395_ANA_BIAS, 0xc0u, 0xc0u)) {
		return false;
	}
	sleep_ms(10);
	if (!codec_bits("ANA_BIAS (on)", WCD9395_ANA_BIAS, 0x40u, 0x00u)) {
		return false;
	}

	/* MICBIAS1 voltage = 2.7 V (VOUT_CTL = 0x22 from phone.dts 0xa8c); keep disabled until AMIC1 on. */
	if (!codec_bits("ANA_MICB1 (vout 2.7V)", WCD9395_ANA_MICB1, 0x3fu, WCD9395_MICB_VOUT_2700MV) ||
	    !codec_bits("ANA_MICB_INTERNAL_RBIAS", WCD9395_ANA_MICB_INTERNAL_RBIAS, 0x80u, 0x80u) ||
	    !codec_bits("MICB1_TEST_CTL_1", WCD9395_MICB1_TEST_CTL_1, 0xe0u, 0xe0u) ||
	    !codec_bits("MICB1_TEST_CTL_2", WCD9395_MICB1_TEST_CTL_2, 0x07u, 0x01u) ||
	    !codec_bits("TX_3_4_TEST_BLK_EN2", WCD9395_TX_3_4_TEST_BLK_EN2, 0x01u, 0x00u) ||
	    !codec_bits("TXFE_ICTRL_STG2MAIN_ULP", WCD9395_TXFE_ICTRL_STG2MAIN_ULP, 0x1fu, 0x08u) ||
	    !codec_bits("TXFE_ICTRL_STG2CASC_ULP", WCD9395_TXFE_ICTRL_STG2CASC_ULP, 0xffu, 0x14u) ||
	    !codec_bits("ANA_TX_INIT_30CE (bit4)", WCD9395_ANA_TX_INIT_30CE, 0x10u, 0x10u) ||
	    !codec_bits("ANA_TX_INIT_30CE (bit1)", WCD9395_ANA_TX_INIT_30CE, 0x02u, 0x02u) ||
	    !codec_bits("DIGITAL_CDC_DMIC_CTL", WCD9395_DIGITAL_CDC_DMIC_CTL, 0x02u, 0x02u)) {
		return false;
	}
	/* Match wcd939x_init_reg (0xe09c..0xe0b4): write 0x3581 = 0x05 only on pre-2.0 silicon (0x3402 != 0x01). */
	{
		uint8_t chip_id1 = 0;

		if (swr2_v2_read_reg(codec_dev, WCD9395_DIGITAL_CHIP_ID1, &chip_id1) && chip_id1 != 0x01u) {
			if (!codec_put("DIGITAL_INIT_3581", WCD9395_DIGITAL_INIT_3581, 0x05u, true)) {
				return false;
			}
		}
	}
	say("mic_wcd9395: WCD9395 TX analog/bias initialized (MICBIAS1=2700 mV, VOUT_CTL=0x22, 0x30ce=ok)\n");
	return true;
}

static const char *
wcd9395_adc_mode_name(uint32_t mode)
{
	switch (mode) {
	case WCD9395_ADC_MODE_NORMAL:
		return "ADC_NORMAL 4.8 MHz PDM";
	case WCD9395_ADC_MODE_LP:
		return "ADC_LP 2.4 MHz PDM";
	case WCD9395_ADC_MODE_HIFI:
		return "ADC_HIFI 9.6 MHz PDM";
	default:
		return "ADC_NORMAL 4.8 MHz PDM";
	}
}

static bool
wcd9395_amic1_on(void)
{
	/*
	 * Enable MICBIAS1 (with 15 ms RC/capsule settle) + TX clocks + AMIC1/ADC1 in
	 * wcd939x_enable_req() order: ANA_CLK -> MICBIAS1 -> settle -> gain -> REQ_CTL ->
	 * HPF1_INIT (held until MIC_HPF1_RELEASE_MS) -> TX_ANA_MODE -> DIG_CLK.
	 */
	if (!codec_bits("TX_NEW_CH12_MUX (CH1_AMIC1)", WCD9395_TX_NEW_CH12_MUX, 0x07u, 0x01u) ||
	    !codec_bits("DIGITAL_CDC_ANA_CLK_CTL", WCD9395_DIGITAL_CDC_ANA_CLK_CTL, 0x18u, 0x18u) ||
	    !codec_bits("DIGITAL_CDC_ANA_TX_CLK_CTL", WCD9395_DIGITAL_CDC_ANA_TX_CLK_CTL, 0x01u, 0x01u) ||
	    !codec_bits("MICB1_TEST_CTL_2", WCD9395_MICB1_TEST_CTL_2, 0x07u, 0x01u) ||
	    !codec_bits("ANA_MICB1 (enable)", WCD9395_ANA_MICB1, 0xc0u, 0x40u)) {
		return false;
	}
	wcd_amic_on = true;
	sleep_ms(MIC_MICBIAS_SETTLE_MS);

	if (!codec_bits("ANA_TX_CH1 (ADC1 gain)", WCD9395_ANA_TX_CH1, 0x1fu, (uint8_t)mic_gain) ||
	    !codec_bits("DIGITAL_CDC_REQ_CTL", WCD9395_DIGITAL_CDC_REQ_CTL, 0x03u, 0x02u) ||
	    !codec_bits("ANA_TX_CH2 (HPF1_INIT hold)", WCD9395_ANA_TX_CH2, 0x40u, 0x40u) ||
	    !codec_bits("DIGITAL_CDC_TX_ANA_MODE_0_1", WCD9395_DIGITAL_CDC_TX_ANA_MODE_0_1, 0x0fu,
	    (uint8_t)mic_adc_mode) ||
	    !codec_bits("DIGITAL_CDC_DIG_CLK_CTL", WCD9395_DIGITAL_CDC_DIG_CLK_CTL, 0xf0u, 0xf0u)) {
		return false;
	}
	say("mic_wcd9395: WCD9395 MICBIAS1 (%u ms settle) + AMIC1 + ADC1 enabled "
	    "(gain=%u, +%u.%u dB, mode=0x%02x %s, HPF1_INIT held)\n",
	    MIC_MICBIAS_SETTLE_MS, mic_gain, (mic_gain * 15u) / 10u, (mic_gain * 15u) % 10u,
	    mic_adc_mode, wcd9395_adc_mode_name(mic_adc_mode));
	return true;
}

static bool
wcd9395_hpf1_release(void)
{
	if (!codec_bits("ANA_TX_CH2 (HPF1_INIT clr)", WCD9395_ANA_TX_CH2, 0x40u, 0x00u)) {
		return false;
	}
	say("mic_wcd9395: WCD9395 ANA_TX_CH2 HPF1_INIT released (%u ms)\n", MIC_HPF1_RELEASE_MS);
	return true;
}

static void
wcd9395_amic1_off(void)
{
	if (!wcd_amic_on || codec_dev == 0 || !swr2_started || blk_swr2.base == 0) {
		wcd_amic_on = false;
		return;
	}
	mic_broken = false;
	(void)codec_bits("DIGITAL_CDC_TX_ANA_MODE_0_1 (off)", WCD9395_DIGITAL_CDC_TX_ANA_MODE_0_1, 0x0fu, 0x00u);
	(void)codec_bits("ANA_TX_CH2 (HPF1_INIT clr)", WCD9395_ANA_TX_CH2, 0x40u, 0x00u);
	(void)codec_bits("TX_NEW_CH12_MUX (disable)", WCD9395_TX_NEW_CH12_MUX, 0x07u, 0x00u);
	(void)codec_bits("ANA_MICB1 (disable)", WCD9395_ANA_MICB1, 0xc0u, 0x00u);
	(void)codec_bits("DIGITAL_CDC_ANA_TX_CLK_CTL (off)", WCD9395_DIGITAL_CDC_ANA_TX_CLK_CTL, 0x01u, 0x00u);
	(void)codec_bits("DIGITAL_CDC_ANA_CLK_CTL (off)", WCD9395_DIGITAL_CDC_ANA_CLK_CTL, 0x18u, 0x00u);
	(void)codec_bits("DIGITAL_CDC_DIG_CLK_CTL (off)", WCD9395_DIGITAL_CDC_DIG_CLK_CTL, 0xf0u, 0x00u);
	(void)codec_bits("ANA_BIAS (off)", WCD9395_ANA_BIAS, 0xc0u, 0x00u);
	wcd_amic_on = false;
}

static bool
swr2_bank_switch(uint32_t next_bank, uint8_t frame_byte)
{
	uint32_t cur_bank;

	if (!swr2_v2_broadcast(SWRS_SCP_FRAME_CTRL_BANK(next_bank), frame_byte)) {
		return false;
	}
	sleep_ms(10);
	cur_bank = block_rd(&blk_swr2, SWRM_MCP_STATUS) & 1u;
	if (cur_bank != next_bank) {
		say("mic_wcd9395: swr2 bank switch to bank %u FAILED (MCP_STATUS=%#x)\n",
		    next_bank, block_rd(&blk_swr2, SWRM_MCP_STATUS));
		mic_broken = true;
		return false;
	}
	return true;
}

static bool
swr2_datapath_on(void)
{
	uint32_t cur_bank = block_rd(&blk_swr2, SWRM_MCP_STATUS) & 1u;
	uint32_t next_bank = cur_bank ^ 1u;
	/* 50 rows x 16 cols @ 9.6 MHz, 4 kHz fs -> ssp = (9600000*2)/(50*16*4000) = 6 -> (6-1)<<16. */
	uint32_t frame_active = (1u << 3) | 7u | ((6u - 1u) << 16);
	uint8_t clk_mask = (next_bank == 0u) ? 0x0fu : 0xf0u;
	uint8_t act_mask = (next_bank == 0u) ? 0xf0u : 0x0fu;
	uint32_t port = mic_swr_port;
	bool is_lp = (mic_adc_mode == WCD9395_ADC_MODE_LP);
	/* 4.8 Mbits/s (OSR=100, ADC_NORMAL): master_si=3, slave_si=1 (div2=1); 2.4 Mbits/s (ADC_LP): master_si=7, slave_si=3. */
	uint32_t master_si = is_lp ? 7u : 3u;
	uint8_t slave_si = is_lp ? 3u : 1u;

	/* Program inactive bank WCD9395 TX SWR clock rate = 9.6 MHz (0x0). */
	if (!codec_bits("DIGITAL_SWR_TX_CLK_RATE (inactive)", WCD9395_DIGITAL_SWR_TX_CLK_RATE, clk_mask, 0x00u)) {
		return false;
	}

	/* Program swr2 Master DP `port` (default 2, phone.dts ch_type 0x2e) on inactive bank. */
	if (!block_wr_checked(&blk_swr2, "MCP_FRAME_CTRL (active 50x16)", SWRM_MCP_FRAME_CTRL_BANK(next_bank),
	    frame_active, 0x000000ffu) ||
	    !block_wr_checked(&blk_swr2, "DP_PORT_CTRL", SWRM_DP_PORT_CTRL_BANK(port, next_bank),
	    (0x01u << 24) | master_si, 0xffffffffu) ||
	    !block_wr_checked(&blk_swr2, "DP_PORT_CTRL_2 (lane 1)", SWRM_DP_PORT_CTRL_2_BANK(port, next_bank),
	    1u, 0xffffffffu) ||
	    !block_wr_checked(&blk_swr2, "DP_PORT_HCTRL", SWRM_DP_PORT_HCTRL_BANK(port, next_bank),
	    0xf0u, 0u) ||
	    !block_wr_checked(&blk_swr2, "DP_SAMPLECTRL2", SWRM_DP_SAMPLECTRL2_BANK(port, next_bank),
	    0u, 0xffffffffu)) {
		return false;
	}

	/* Program WCD9395 TX Slave DP1 (port 0) on inactive bank: div2=1, slave_si matching master_si, lane 1, ch0. */
	if (!codec_put("SCP_HOST_CLK_DIV2_CTL", SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(next_bank), 0x01u, true) ||
	    !codec_put("DP1_SAMPLE_CONTROL_1", SWRS_DP_SAMPLE_CONTROL_1_BANK(0u, next_bank), slave_si, true) ||
	    !codec_put("DP1_SAMPLE_CONTROL_2", SWRS_DP_SAMPLE_CONTROL_2_BANK(0u, next_bank), 0u, true) ||
	    !codec_put("DP1_OFFSET_CONTROL_1", SWRS_DP_OFFSET_CONTROL_1_BANK(0u, next_bank), 0u, true) ||
	    !codec_put("DP1_OFFSET_CONTROL_2", SWRS_DP_OFFSET_CONTROL_2_BANK(0u, next_bank), 0u, true) ||
	    !codec_put("DP1_LANE_CONTROL", SWRS_DP_LANE_CONTROL_BANK(0u, next_bank), 1u, true) ||
	    !codec_put("DP1_CHANNEL_ENABLE", SWRS_DP_CHANNEL_ENABLE_BANK(0u, next_bank), 0x01u, true)) {
		return false;
	}

	if (!swr2_bank_switch(next_bank, (uint8_t)((1u << 3) | 7u))) {
		return false;
	}
	swr_dp_on = true;

	/* Update remaining clock rate nibble; keep HPF1_INIT held until analog settle completes. */
	if (!codec_bits("DIGITAL_SWR_TX_CLK_RATE (other)", WCD9395_DIGITAL_SWR_TX_CLK_RATE, act_mask, 0x00u)) {
		return false;
	}
	say("mic_wcd9395: swr2 DP active on bank %u (master port %u si=%u <- WCD9395 dev %u DP1 ch0 si=%u, "
	    "%s PDM, 50x16 @ 9.6 MHz)\n",
	    next_bank, port, master_si, codec_dev, slave_si, is_lp ? "2.4 MHz" : "4.8 MHz");
	return true;
}

static void
swr2_datapath_off(void)
{
	uint32_t cur_bank, next_bank, ssp, frame_idle;

	if (!swr_dp_on || !swr2_started || blk_swr2.base == 0 || codec_dev == 0) {
		swr_dp_on = false;
		return;
	}
	mic_broken = false;
	cur_bank = block_rd(&blk_swr2, SWRM_MCP_STATUS) & 1u;
	next_bank = cur_bank ^ 1u;
	ssp = (SWR_BUS_HZ * 2u) / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ);
	frame_idle = (1u << 3) | ((ssp - 1u) << 16);

	(void)block_wr_checked(&blk_swr2, "MCP_FRAME_CTRL (idle 50x2)", SWRM_MCP_FRAME_CTRL_BANK(next_bank),
	    frame_idle, 0u);
	(void)block_wr_checked(&blk_swr2, "DP_PORT_CTRL (off)", SWRM_DP_PORT_CTRL_BANK(mic_swr_port, next_bank),
	    0u, 0u);
	(void)codec_put("DP1_CHANNEL_ENABLE (off)", SWRS_DP_CHANNEL_ENABLE_BANK(0u, next_bank), 0u, false);
	(void)swr2_v2_broadcast(SWRS_SCP_FRAME_CTRL_BANK(next_bank), (uint8_t)(1u << 3));
	sleep_ms(10);
	swr_dp_on = false;
}

/* ---- VA-macro DEC0 (0x07660000) ------------------------------------------------------------------- */

static const char *
va_hpf_name(uint32_t hpf)
{
	switch (hpf) {
	case VA_HPF_4HZ:
		return "4 Hz";
	case VA_HPF_75HZ:
		return "75 Hz";
	case VA_HPF_150HZ:
		return "150 Hz";
	default:
		return "75 Hz";
	}
}

static bool
va_dec0_on(void)
{
	uint32_t adc_cfg = (mic_adc_mode == WCD9395_ADC_MODE_LP) ? VA_ADC_MODE_LOW_PWR : VA_ADC_MODE_DEFAULT;
	uint8_t vol_reg = (uint8_t)mic_dig_gain; /* signed 8-bit dB: 0x00=0 dB, +1 dB/step */

	if (!block_map(&blk_va)) {
		return false;
	}
	saved_va_swr_mic[0] = rd(blk_va.base + VA_SWR_MIC_CTL0);
	saved_va_swr_mic[1] = rd(blk_va.base + VA_SWR_MIC_CTL1);
	saved_va_swr_mic[2] = rd(blk_va.base + VA_SWR_MIC_CTL2);
	saved_va_mux0_cfg0 = rd(blk_va.base + VA_ADC_MUX0_CFG0);
	saved_va_mux0_cfg1 = rd(blk_va.base + VA_ADC_MUX0_CFG1);
	saved_va_tx0_ctl = rd(blk_va.base + VA_TX0_PATH_CTL);
	saved_va_tx0_cfg0 = rd(blk_va.base + VA_TX0_PATH_CFG0);
	saved_va_tx0_vol = rd(blk_va.base + VA_TX0_VOL_CTL);
	saved_va_tx0_sec2 = rd(blk_va.base + VA_TX0_PATH_SEC2);
	va_dec0_taken = true;

	/*
	 * Route swr2 Master Port 2 ch0 (SWR_MIC0, mux=1) into VA DEC0 @ 48 kHz.
	 * Keep VA_TX0_PATH_CTL MUTED (bit 4 = 1) with fast 150 Hz HPF ([6:5] = 2) and immediately
	 * open VA_TX0_PATH_SEC2 zero-gate (0x02 pulse -> 0x01 open) so the 150 Hz HPF actively drains
	 * analog/DC bias transients while muted (fixing the 300 ms zero-gate-closed startup pop bug).
	 */
	if (!block_rmw(&blk_va, "VA_SWR_MIC_CTL0", VA_SWR_MIC_CTL0, 0xeeu, 0xccu) ||
	    !block_rmw(&blk_va, "VA_SWR_MIC_CTL1", VA_SWR_MIC_CTL1, 0xeeu, 0xccu) ||
	    !block_rmw(&blk_va, "VA_SWR_MIC_CTL2", VA_SWR_MIC_CTL2, 0xeeu, 0xccu) ||
	    !block_rmw(&blk_va, "VA_ADC_MUX0_CFG0", VA_ADC_MUX0_CFG0, 0x0fu, mic_input) ||
	    !block_rmw(&blk_va, "VA_ADC_MUX0_CFG1 (SWR)", VA_ADC_MUX0_CFG1, 0x03u, 0x01u) ||
	    !block_rmw(&blk_va, "VA_TX0_PATH_CFG0", VA_TX0_PATH_CFG0, 0xe6u,
	    (VA_HPF_150HZ << 5) | (adc_cfg << 1)) ||
	    !block_rmw(&blk_va, "VA_TX0_PATH_CTL (48k muted+clk)", VA_TX0_PATH_CTL, 0x3fu, 0x34u) ||
	    !block_rmw(&blk_va, "VA_TX0_PATH_SEC2 (hpf pulse)", VA_TX0_PATH_SEC2, 0x03u, 0x02u)) {
		return false;
	}
	sleep_ms(6);
	if (!block_rmw(&blk_va, "VA_TX0_PATH_SEC2 (gate open)", VA_TX0_PATH_SEC2, 0x03u, 0x01u) ||
	    !block_wr_checked(&blk_va, "VA_TX0_VOL_CTL", VA_TX0_VOL_CTL, vol_reg, 0xffu)) {
		return false;
	}
	say("mic_wcd9395: va-macro DEC0 enabled (SWR_MIC%u mux=%u, %s -> 48 kHz, muted, "
	    "150 Hz HPF gate OPEN, dig_gain=+%u dB [0x%02x])\n",
	    mic_input > 0 ? mic_input - 1u : 0u, mic_input,
	    adc_cfg == VA_ADC_MODE_LOW_PWR ? "ADC_LOW_PWR" : "ADC_DEFAULT",
	    mic_dig_gain, vol_reg);
	return true;
}

static bool
va_dec0_settled(void)
{
	/* Switch to voice-band steady HPF (default 75 Hz) while STILL MUTED so no switch pop leaks. */
	if (mic_hpf != VA_HPF_150HZ) {
		if (!block_rmw(&blk_va, "VA_TX0_PATH_CFG0 (voice hpf)", VA_TX0_PATH_CFG0,
		    0x60u, mic_hpf << 5) ||
		    !block_rmw(&blk_va, "VA_TX0_PATH_SEC2 (cut pulse)", VA_TX0_PATH_SEC2, 0x03u, 0x02u)) {
			return false;
		}
		spin_us(21);
		if (!block_rmw(&blk_va, "VA_TX0_PATH_SEC2 (gate open)", VA_TX0_PATH_SEC2, 0x03u, 0x01u)) {
			return false;
		}
	}
	say("mic_wcd9395: va-macro DEC0 HPF settled -> %s (%u ms, still muted)\n",
	    va_hpf_name(mic_hpf), MIC_HPF_SETTLE_MS);
	return true;
}

static bool
va_dec0_unmute(void)
{
	if (!block_rmw(&blk_va, "VA_TX0_PATH_CTL (unmute)", VA_TX0_PATH_CTL, 0x10u, 0x00u)) {
		return false;
	}
	say("mic_wcd9395: va-macro DEC0 unmuted (%u ms)\n", MIC_UNMUTE_MS);
	return true;
}

static void
va_dec0_off(void)
{
	if (!va_dec0_taken || blk_va.base == 0) {
		return;
	}
	mic_broken = false;
	(void)block_wr_checked(&blk_va, "restore VA_TX0_PATH_CTL", VA_TX0_PATH_CTL, saved_va_tx0_ctl, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_TX0_PATH_CFG0", VA_TX0_PATH_CFG0, saved_va_tx0_cfg0, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_TX0_VOL_CTL", VA_TX0_VOL_CTL, saved_va_tx0_vol, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_TX0_PATH_SEC2", VA_TX0_PATH_SEC2, saved_va_tx0_sec2, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_ADC_MUX0_CFG0", VA_ADC_MUX0_CFG0, saved_va_mux0_cfg0, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_ADC_MUX0_CFG1", VA_ADC_MUX0_CFG1, saved_va_mux0_cfg1, 0u);
	(void)block_wr_checked(&blk_va, "restore VA_SWR_MIC_CTL0", VA_SWR_MIC_CTL0, saved_va_swr_mic[0], 0u);
	(void)block_wr_checked(&blk_va, "restore VA_SWR_MIC_CTL1", VA_SWR_MIC_CTL1, saved_va_swr_mic[1], 0u);
	(void)block_wr_checked(&blk_va, "restore VA_SWR_MIC_CTL2", VA_SWR_MIC_CTL2, saved_va_swr_mic[2], 0u);
	va_dec0_taken = false;
}

/* ---- AudioReach GPR capture graph (CODEC_DMA_SOURCE -> PCM_CNV -> RD_SHMEM) ----------------------- */

static uintptr_t mic_mem;
static uint64_t mic_dsp_addr;
static uint32_t mic_mem_bytes;
static bool mic_mem_taken;
static bool mic_mapped;
static uint32_t mic_map_handle;
static bool mic_graph_open;
static bool mic_graph_started;
static bool mic_done_logged;

static volatile uint32_t mic_stream_gen;
static volatile uint32_t mic_outstanding;
static volatile uint32_t mic_ready_mask;
static uint32_t mic_read_sizes[MIC_PERIODS];
static volatile uint32_t mic_reads_done;
static volatile uint32_t mic_read_errors;

static bool
gpr_command(const char *what, uint32_t src_port, uint32_t dst_port, uint32_t opcode,
    const void *payload, uint32_t length, uint32_t expect_rsp, uint32_t min_bytes,
    struct hakios_gpr_answer *out)
{
	struct hakios_gpr_answer answer;

	if (!hakios_adsp_gpr_ready()) {
		say("mic_wcd9395: %s: ADSP GPR not ready\n", what);
		return false;
	}
	if (!hakios_adsp_gpr(src_port, dst_port, 0u, opcode, payload, length, GPR_WAIT_MS, &answer)) {
		say("mic_wcd9395: %s (opcode %#x): NO ANSWER\n", what, opcode);
		return false;
	}
	if (expect_rsp != 0u) {
		if (answer.opcode == GPR_BASIC_RSP_RESULT && answer.copied >= 8u && answer.words[0] == opcode) {
			say("mic_wcd9395: %s: REFUSED (%s)\n", what, hakios_apr_status_name(answer.words[1]));
			return false;
		}
		if (answer.opcode != expect_rsp || answer.copied < min_bytes) {
			say("mic_wcd9395: %s: unexpected rsp opcode %#x (%u B)\n",
			    what, answer.opcode, answer.length);
			return false;
		}
	} else {
		if (answer.opcode != GPR_BASIC_RSP_RESULT || answer.copied < 8u || answer.words[0] != opcode) {
			say("mic_wcd9395: %s: unexpected basic rsp opcode %#x (%u B)\n",
			    what, answer.opcode, answer.length);
			return false;
		}
		if (answer.words[1] != 0u) {
			say("mic_wcd9395: %s: REFUSED (%#x: %s)\n",
			    what, answer.words[1], hakios_apr_status_name(answer.words[1]));
			return false;
		}
	}
	if (out != NULL) {
		*out = answer;
	}
	say("mic_wcd9395: %s: ok\n", what);
	return true;
}

static bool
gpr_sg_cmd(const char *what, uint32_t opcode)
{
	uint8_t buf[16 + 24];

	bzero(buf, sizeof(buf));
	put_le32(buf + 12, 24u);
	put_le32(buf + 16, GPR_APM_MODULE_IID);
	put_le32(buf + 20, APM_PARAM_ID_SUB_GRAPH_LIST);
	put_le32(buf + 24, 8u);
	put_le32(buf + 32, 1u);
	put_le32(buf + 36, AR_MIC_SG_ID);
	return gpr_command(what, GPR_HOST_MIC_APM_PORT, GPR_APM_MODULE_IID, opcode,
	    buf, sizeof(buf), 0u, 0u, NULL);
}

static bool
gpr_capture_graph_open_try(uint32_t dev_cap, uint32_t stream_cap)
{
	/* 16B header + 64B SG + 144B CONT + 72B MOD_LIST + 96B MOD_PROP + 56B MOD_CONN = 448B */
	uint8_t buf[16 + 64 + 144 + 72 + 96 + 56];
	uint8_t *p;

	bzero(buf, sizeof(buf));
	put_le32(buf + 12, sizeof(buf) - 16u);

	/* 1. SUB_GRAPH_CONFIG (64B, param_size=48): LOW_LATENCY (2), TX (1), AUDIO_RECORD (2) */
	p = buf + 16;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_SUB_GRAPH_CONFIG);
	put_le32(p + 8, 48u);
	put_le32(p + 16, 1u);
	put_le32(p + 20, AR_MIC_SG_ID);
	put_le32(p + 24, 3u);
	put_le32(p + 28, APM_SG_PROP_ID_PERF_MODE);
	put_le32(p + 32, 4u);
	put_le32(p + 36, 2u); /* LOW_LATENCY */
	put_le32(p + 40, APM_SG_PROP_ID_DIRECTION);
	put_le32(p + 44, 4u);
	put_le32(p + 48, 1u); /* TX */
	put_le32(p + 52, APM_SG_PROP_ID_SCENARIO_ID);
	put_le32(p + 56, 4u);
	put_le32(p + 60, 2u); /* AUDIO_RECORD */

	/* 2. CONTAINER_CONFIG (144B, param_size=128) */
	p = buf + 16 + 64;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_CONTAINER_CONFIG);
	put_le32(p + 8, 128u);
	put_le32(p + 16, 2u);
	/* Container 0: device endpoint (GLOBAL_DEV=4, stack 4096, ADSP=2) */
	put_le32(p + 20, AR_MIC_CONT_DEV_ID);
	put_le32(p + 24, 4u);
	put_le32(p + 28, APM_CONT_PROP_ID_CAPABILITY_LIST);
	put_le32(p + 32, 8u);
	put_le32(p + 36, 1u);
	put_le32(p + 40, dev_cap);
	put_le32(p + 44, APM_CONT_PROP_ID_GRAPH_POS);
	put_le32(p + 48, 4u);
	put_le32(p + 52, 4u); /* GRAPH_POS_GLOBAL_DEV */
	put_le32(p + 56, APM_CONT_PROP_ID_STACK_SIZE);
	put_le32(p + 60, 4u);
	put_le32(p + 64, 4096u);
	put_le32(p + 68, APM_CONT_PROP_ID_PROC_DOMAIN);
	put_le32(p + 72, 4u);
	put_le32(p + 76, 2u); /* ADSP */
	/* Container 1: stream (STREAM=1, stack 8192, ADSP=2) */
	put_le32(p + 80, AR_MIC_CONT_STREAM_ID);
	put_le32(p + 84, 4u);
	put_le32(p + 88, APM_CONT_PROP_ID_CAPABILITY_LIST);
	put_le32(p + 92, 8u);
	put_le32(p + 96, 1u);
	put_le32(p + 100, stream_cap);
	put_le32(p + 104, APM_CONT_PROP_ID_GRAPH_POS);
	put_le32(p + 108, 4u);
	put_le32(p + 112, 1u); /* GRAPH_POS_STREAM */
	put_le32(p + 116, APM_CONT_PROP_ID_STACK_SIZE);
	put_le32(p + 120, 4u);
	put_le32(p + 124, 8192u);
	put_le32(p + 128, APM_CONT_PROP_ID_PROC_DOMAIN);
	put_le32(p + 132, 4u);
	put_le32(p + 136, 2u); /* ADSP */

	/* 3. MODULE_LIST (72B, param_size=56) */
	p = buf + 16 + 64 + 144;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_LIST);
	put_le32(p + 8, 56u);
	put_le32(p + 16, 2u);
	/* list 0: DEV container -> CODEC_DMA_SOURCE */
	put_le32(p + 20, AR_MIC_SG_ID);
	put_le32(p + 24, AR_MIC_CONT_DEV_ID);
	put_le32(p + 28, 1u);
	put_le32(p + 32, AR_MODULE_ID_CODEC_DMA_SOURCE);
	put_le32(p + 36, AR_MIC_MOD_DMA_IID);
	/* list 1: STREAM container -> PCM_CNV, RD_SHARED_MEM_EP */
	put_le32(p + 40, AR_MIC_SG_ID);
	put_le32(p + 44, AR_MIC_CONT_STREAM_ID);
	put_le32(p + 48, 2u);
	put_le32(p + 52, AR_MODULE_ID_PCM_CNV);
	put_le32(p + 56, AR_MIC_MOD_CNV_IID);
	put_le32(p + 60, AR_MODULE_ID_RD_SHARED_MEM_EP);
	put_le32(p + 64, AR_MIC_MOD_RD_SHMEM_IID);

	/* 4. MODULE_PROP (96B, param_size=80) */
	p = buf + 16 + 64 + 144 + 72;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_PROP);
	put_le32(p + 8, 80u);
	put_le32(p + 16, 3u);
	/* CODEC_DMA_SOURCE: 0 in, 1 out */
	put_le32(p + 20, AR_MIC_MOD_DMA_IID);
	put_le32(p + 24, 1u);
	put_le32(p + 28, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 32, 8u);
	put_le32(p + 36, 0u);
	put_le32(p + 40, 1u);
	/* PCM_CNV: 1 in, 1 out */
	put_le32(p + 44, AR_MIC_MOD_CNV_IID);
	put_le32(p + 48, 1u);
	put_le32(p + 52, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 56, 8u);
	put_le32(p + 60, 1u);
	put_le32(p + 64, 1u);
	/* RD_SHARED_MEM_EP: 1 in, 0 out */
	put_le32(p + 68, AR_MIC_MOD_RD_SHMEM_IID);
	put_le32(p + 72, 1u);
	put_le32(p + 76, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 80, 8u);
	put_le32(p + 84, 1u);
	put_le32(p + 88, 0u);

	/* 5. MODULE_CONN (56B, param_size=40) */
	p = buf + 16 + 64 + 144 + 72 + 96;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_CONN);
	put_le32(p + 8, 40u);
	put_le32(p + 16, 2u);
	/* CODEC_DMA_SOURCE(out=1) -> PCM_CNV(in=2) */
	put_le32(p + 20, AR_MIC_MOD_DMA_IID);
	put_le32(p + 24, AR_PORT_OUT);
	put_le32(p + 28, AR_MIC_MOD_CNV_IID);
	put_le32(p + 32, AR_PORT_IN);
	/* PCM_CNV(out=1) -> RD_SHMEM(in=2) */
	put_le32(p + 36, AR_MIC_MOD_CNV_IID);
	put_le32(p + 40, AR_PORT_OUT);
	put_le32(p + 44, AR_MIC_MOD_RD_SHMEM_IID);
	put_le32(p + 48, AR_PORT_IN);

	return gpr_command("AudioReach capture graph opened (CODEC_DMA_SOURCE -> PCM_CNV -> RD_SHMEM)",
	    GPR_HOST_MIC_APM_PORT, GPR_APM_MODULE_IID, APM_CMD_GRAPH_OPEN, buf, sizeof(buf), 0u, 0u, NULL);
}

static bool
gpr_capture_configure(void)
{
	/* 1. CODEC_DMA_SOURCE: HW_EP_MF (32B) + FRAME_SIZE_FACTOR (24B) + INTF_CFG (32B) + PWR_MODE (24B) = 112B */
	uint8_t dma_pkt[16 + 112];
	/* 2. PCM_CNV: PCM_OUTPUT_FORMAT_CFG (48B) */
	uint8_t cnv_pkt[16 + 48];
	uint8_t *p;

	bzero(dma_pkt, sizeof(dma_pkt));
	put_le32(dma_pkt + 12, 112u);
	/* HW_EP_MF_CFG (32B slot, param_size=12): 48 kHz, 16-bit, 1 ch, fixed-point */
	p = dma_pkt + 16;
	put_le32(p + 0, AR_MIC_MOD_DMA_IID);
	put_le32(p + 4, AR_PARAM_ID_HW_EP_MF_CFG);
	put_le32(p + 8, 12u);
	put_le32(p + 16, MIC_RATE);
	put_le16(p + 20, 16u);
	put_le16(p + 22, 1u);
	put_le32(p + 24, AR_DATA_FMT_FIXED_POINT);
	/* HW_EP_FRAME_SIZE_FACTOR (24B slot, param_size=4) */
	p = dma_pkt + 16 + 32;
	put_le32(p + 0, AR_MIC_MOD_DMA_IID);
	put_le32(p + 4, AR_PARAM_ID_HW_EP_FRAME_SIZE_FACTOR);
	put_le32(p + 8, 4u);
	put_le32(p + 16, 1u);
	/* CODEC_DMA_INTF_CFG (32B slot, param_size=12): LPAIF_VA (3), VA_CODEC_DMA_TX_0 (1), ch_mask=0x1 */
	p = dma_pkt + 16 + 56;
	put_le32(p + 0, AR_MIC_MOD_DMA_IID);
	put_le32(p + 4, AR_PARAM_ID_CODEC_DMA_INTF_CFG);
	put_le32(p + 8, 12u);
	put_le32(p + 16, AR_LPAIF_TYPE_VA);
	put_le32(p + 20, AR_CODEC_DMA_VA_TX0);
	put_le32(p + 24, 0x1u);
	/* HW_EP_POWER_MODE_CFG (24B slot, param_size=4): 0 */
	p = dma_pkt + 16 + 88;
	put_le32(p + 0, AR_MIC_MOD_DMA_IID);
	put_le32(p + 4, AR_PARAM_ID_HW_EP_POWER_MODE_CFG);
	put_le32(p + 8, 4u);
	put_le32(p + 16, 0u);
	if (!gpr_command("CODEC_DMA_SOURCE configured (LPAIF_VA TX0, 48 kHz 16-bit mono)",
	    GPR_HOST_MIC_APM_PORT, GPR_APM_MODULE_IID, APM_CMD_SET_CFG, dma_pkt, sizeof(dma_pkt), 0u, 0u, NULL)) {
		return false;
	}

	bzero(cnv_pkt, sizeof(cnv_pkt));
	put_le32(cnv_pkt + 12, 48u);
	p = cnv_pkt + 16;
	put_le32(p + 0, AR_MIC_MOD_CNV_IID);
	put_le32(p + 4, AR_PARAM_ID_PCM_OUTPUT_FORMAT_CFG);
	put_le32(p + 8, 32u);                           /* 12B hdr + 20B 4-byte padded mono fmt */
	put_le32(p + 16, AR_DATA_FMT_FIXED_POINT);
	put_le32(p + 20, AR_MEDIA_FMT_PCM);
	put_le32(p + 24, 20u);                          /* (16 + 1 + 3) & ~3 */
	put_le16(p + 28, 16u);                          /* bit_width */
	put_le16(p + 30, 1u);                           /* PCM_LSB_ALIGNED */
	put_le16(p + 32, 16u);                          /* bits_per_sample */
	put_le16(p + 34, 15u);                          /* q_factor */
	put_le16(p + 36, 1u);                           /* PCM_LITTLE_ENDIAN */
	put_le16(p + 38, AR_PCM_INTERLEAVED);
	put_le16(p + 40, 0u);                           /* reserved */
	put_le16(p + 42, 1u);                           /* num_channels = 1 */
	p[44] = AR_PCM_CHANNEL_FL;
	return gpr_command("PCM_CNV configured (16-bit Q15 mono LE interleaved)",
	    GPR_HOST_MIC_APM_PORT, GPR_APM_MODULE_IID, APM_CMD_SET_CFG, cnv_pkt, sizeof(cnv_pkt), 0u, 0u, NULL);
}

static bool
gpr_capture_events(uint32_t src_port, uint32_t dest_port, uint32_t opcode, uint32_t token,
    const uint32_t *payload, uint32_t length)
{
	uint32_t gen, period, bit;

	if (dest_port != GPR_HOST_MIC_DATA_PORT || src_port != AR_MIC_MOD_RD_SHMEM_IID) {
		return false;
	}
	if ((token & GPR_MIC_TOKEN_MASK) != GPR_MIC_TOKEN_TAG) {
		return false;
	}
	gen = (token & GPR_MIC_GEN_MASK) >> GPR_MIC_GEN_SHIFT;
	period = token & GPR_MIC_PERIOD_MASK;
	if (gen == 0u || gen != (__atomic_load_n(&mic_stream_gen, __ATOMIC_ACQUIRE) & 0xffffu) ||
	    period >= MIC_PERIODS) {
		return true; /* stale or out-of-range completion: drop safely */
	}
	bit = 1u << period;
	if (opcode == AR_DATA_RSP_RD_SHMEM_BUFFER_DONE_V2) {
		uint64_t expected_addr = mic_dsp_addr + (uint64_t)MIC_PERIOD_STRIDE * period;
		uint32_t status, data_size;
		bool bad;

		if ((__atomic_load_n(&mic_outstanding, __ATOMIC_ACQUIRE) & bit) == 0u) {
			return true;
		}
		/* SPF V2 RD_DONE has NO offset word (56B = 14 u32):
		 * [0]=status [1..2]=addr [3]=handle [4]=data_size [5..6]=ts [7]=flags [8]=num_frames */
		status = (length >= 4u) ? payload[0] : 1u;
		data_size = (length >= 20u) ? payload[4] : 0u;
		if (!mic_done_logged) {
			mic_done_logged = true;
			say("mic_wcd9395: first RD_DONE_V2 (%u B): status=%#x addr=%#x:%#x handle=%#x size=%u frames=%u\n",
			    length, status, length >= 8u ? payload[1] : 0u, length >= 12u ? payload[2] : 0u,
			    length >= 16u ? payload[3] : 0u, data_size, length >= 36u ? payload[8] : 0u);
		}
		bad = length < AR_READ_DONE_V2_BYTES || status != 0u ||
		    payload[1] != (uint32_t)expected_addr || payload[2] != (uint32_t)(expected_addr >> 32) ||
		    payload[3] != mic_map_handle;
		if (bad) {
			mic_read_sizes[period] = 0u;
			OSIncrementAtomic((volatile SInt32 *)&mic_read_errors);
		} else {
			mic_read_sizes[period] = data_size > MIC_PERIOD_BYTES ? MIC_PERIOD_BYTES : data_size;
		}
		OSBitAndAtomic(~bit, &mic_outstanding);
		OSIncrementAtomic((volatile SInt32 *)&mic_reads_done);
		OSBitOrAtomic(bit, &mic_ready_mask);
		return true;
	}
	if (opcode == GPR_BASIC_RSP_RESULT && length >= 8u && payload[0] == AR_DATA_CMD_RD_SHMEM_BUFFER_V2) {
		if ((__atomic_load_n(&mic_outstanding, __ATOMIC_ACQUIRE) & bit) == 0u) {
			return true;
		}
		mic_read_sizes[period] = 0u;
		OSBitAndAtomic(~bit, &mic_outstanding);
		OSIncrementAtomic((volatile SInt32 *)&mic_read_errors);
		OSIncrementAtomic((volatile SInt32 *)&mic_reads_done);
		OSBitOrAtomic(bit, &mic_ready_mask);
		return true;
	}
	return false;
}

static bool
gpr_capture_read(unsigned period)
{
	uint32_t gen = __atomic_load_n(&mic_stream_gen, __ATOMIC_ACQUIRE) & 0xffffu;
	uint32_t tok = GPR_MIC_TOKEN_TAG | (gen << GPR_MIC_GEN_SHIFT) | (period & GPR_MIC_PERIOD_MASK);
	uint32_t bit = 1u << period;
	uint64_t addr = mic_dsp_addr + (uint64_t)MIC_PERIOD_STRIDE * period;
	uint32_t read_cmd[8] = {
		(uint32_t)addr, (uint32_t)(addr >> 32),
		mic_map_handle, MIC_PERIOD_BYTES,
		0u, 0u, 0u, 0u,
	};
	bool ok;

	if (gen == 0u || period >= MIC_PERIODS || !mic_mapped) {
		return false;
	}
	OSBitOrAtomic(bit, &mic_outstanding);
	ok = hakios_adsp_gpr(GPR_HOST_MIC_DATA_PORT, AR_MIC_MOD_RD_SHMEM_IID, tok,
	    AR_DATA_CMD_RD_SHMEM_BUFFER_V2, read_cmd, sizeof(read_cmd), 0u, NULL);
	if (!ok) {
		OSBitAndAtomic(~bit, &mic_outstanding);
	}
	return ok;
}

static bool
gpr_capture_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) map;
	struct hakios_gpr_answer answer;
	uint32_t next_gen;

	if (!hakios_audio_dsp_memory(&mic_mem, &mic_dsp_addr, &mic_mem_bytes)) {
		say("mic_wcd9395: failed to acquire shared DSP mic DMA slice from sound.c\n");
		return false;
	}
	mic_mem_taken = true;
	if (mic_mem_bytes < MIC_PERIODS * MIC_PERIOD_STRIDE) {
		say("mic_wcd9395: shared DSP mic slice too small (%u B < %u B)\n",
		    mic_mem_bytes, MIC_PERIODS * MIC_PERIOD_STRIDE);
		return false;
	}

	next_gen = (__atomic_load_n(&mic_stream_gen, __ATOMIC_ACQUIRE) + 1u) & 0xffffu;
	if (next_gen == 0u) {
		next_gen = 1u;
	}
	__atomic_store_n(&mic_stream_gen, next_gen, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_outstanding, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_ready_mask, 0u, __ATOMIC_RELEASE);
	mic_reads_done = 0u;
	mic_read_errors = 0u;
	mic_done_logged = false;
	hakios_adsp_gpr_events_second(gpr_capture_events);

	map.pool = APM_SHMEM_4K_POOL;
	map.regions = 1u;
	map.property = 0u;
	map.low = (uint32_t)mic_dsp_addr;
	map.high = (uint32_t)(mic_dsp_addr >> 32);
	map.size = mic_mem_bytes;
	if (!gpr_command("mic DMA periods mapped for APM", GPR_HOST_MIC_APM_PORT, GPR_APM_MODULE_IID,
	    APM_CMD_SHARED_MEM_MAP_REGIONS, &map, sizeof(map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, 4u, &answer)) {
		return false;
	}
	mic_mapped = true;
	mic_map_handle = answer.words[0];
	say("mic_wcd9395: mapped %u KiB mic DMA at IOVA %#llx -> APM handle %#x\n",
	    mic_mem_bytes / 1024u, mic_dsp_addr, mic_map_handle);

	if (!gpr_capture_graph_open_try(AR_CONTAINER_TYPE_GENERIC, AR_CONTAINER_TYPE_GENERIC)) {
		if (!hakios_adsp_gpr_ready()) {
			return false;
		}
		say("mic_wcd9395: retrying capture GRAPH_OPEN with legacy container capability IDs (3/1)\n");
		if (!gpr_capture_graph_open_try(3u, 1u)) {
			return false;
		}
	}
	mic_graph_open = true;

	if (!gpr_capture_configure() ||
	    !gpr_sg_cmd("AudioReach capture graph prepared", APM_CMD_GRAPH_PREPARE)) {
		return false;
	}
	return true;
}

static void
gpr_capture_off(bool allow_gpr)
{
	uint32_t handle = mic_map_handle;

	__atomic_store_n(&mic_stream_gen, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_outstanding, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_ready_mask, 0u, __ATOMIC_RELEASE);
	if (allow_gpr && hakios_adsp_gpr_ready()) {
		if (mic_graph_started) {
			(void)gpr_sg_cmd("AudioReach capture graph stopped", APM_CMD_GRAPH_STOP);
		}
		if (mic_graph_open) {
			(void)gpr_sg_cmd("AudioReach capture graph closed", APM_CMD_GRAPH_CLOSE);
		}
		if (mic_mapped) {
			(void)gpr_command("mic DMA periods unmapped from APM", GPR_HOST_MIC_APM_PORT,
			    GPR_APM_MODULE_IID, APM_CMD_SHARED_MEM_UNMAP_REGIONS, &handle, sizeof(handle),
			    0u, 0u, NULL);
		}
	}
	mic_graph_started = false;
	mic_graph_open = false;
	mic_mapped = false;
	if (allow_gpr) {
		hakios_adsp_gpr_events_second(NULL);
		if (mic_mem_taken) {
			hakios_audio_dsp_memory_put();
			mic_mem_taken = false;
		}
	}
}

/* ---- Stage M2.4: /dev/hakios-mic ring feeding Darwin audiomxd 'Codec' HAL input ------------------- */

#define RING_FRAMES                     16384u  /* 341 ms at 48 kHz mono; power of two */
#define RING_KEEP                       1920u   /* 40 ms: target reader lag behind DSP */
#define RING_MOST                       4800u   /* 100 ms: skip oldest if reader falls behind */
#define DARWIN_RETRY_MS                 500u

static int16_t *mic_ring;
static volatile uint64_t ring_written;
static uint64_t ring_read;
static bool ring_primed;
static uint64_t ring_skipped, ring_dry;
static volatile uint32_t darwin_wants;
static int mic_cdev_major = -1;
static void *mic_devfs_node;

static void
ring_put(const int16_t *samples, uint32_t count)
{
	uint64_t at = ring_written;

	if (mic_ring == NULL || count == 0u) {
		return;
	}
	for (uint32_t i = 0; i < count; i++) {
		mic_ring[(at + i) % RING_FRAMES] = samples[i];
	}
	__atomic_store_n(&ring_written, at + count, __ATOMIC_RELEASE);
}

static int
mic_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t written = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE), avail, want;
	int error = 0;
	bool dry;

	if (mic_ring == NULL || uio_resid(uio) < 2) {
		return 0;
	}
	want = (uint64_t)uio_resid(uio) / 2u;
	avail = written - ring_read;
	if (avail > RING_MOST) {
		ring_skipped += avail - RING_KEEP;
		ring_read = written - RING_KEEP;
		avail = RING_KEEP;
	}
	if (!ring_primed && avail < RING_KEEP) {
		return 0;
	}
	dry = avail < want;
	while (want > 0u && avail > 0u) {
		uint64_t at = ring_read % RING_FRAMES;
		uint64_t n = want < avail ? want : avail;

		if (n > RING_FRAMES - at) {
			n = RING_FRAMES - at;
		}
		error = uiomove((caddr_t)&mic_ring[at], (int)(n * 2u), uio);
		if (error != 0) {
			return error;
		}
		ring_read += n;
		want -= n;
		avail -= n;
	}
	ring_dry += dry ? 1u : 0u;
	ring_primed = !dry;
	return 0;
}

static int
mic_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	__atomic_store_n(&darwin_wants, 1u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&darwin_wants);
	return 0;
}

static int
mic_dev_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	__atomic_store_n(&darwin_wants, 0u, __ATOMIC_RELEASE);
	return 0;
}

static const struct cdevsw mic_wcd_cdevsw = {
	.d_open = mic_dev_open, .d_close = mic_dev_close, .d_read = mic_dev_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static void
mic_dev_cleanup(void)
{
	__atomic_store_n(&darwin_wants, 0u, __ATOMIC_RELEASE);
	if (mic_devfs_node != NULL) {
		devfs_remove(mic_devfs_node);
		mic_devfs_node = NULL;
	}
	if (mic_cdev_major >= 0) {
		(void)cdevsw_remove(mic_cdev_major, &mic_wcd_cdevsw);
		mic_cdev_major = -1;
	}
	if (mic_ring != NULL) {
		kfree_data(mic_ring, RING_FRAMES * sizeof(int16_t));
		mic_ring = NULL;
	}
	__atomic_store_n(&ring_written, 0u, __ATOMIC_RELEASE);
	ring_read = 0u;
	ring_primed = false;
}

/* ---- PCM capture & RMS/dBFS analysis -------------------------------------------------------------- */

static uint32_t
isqrt64(uint64_t x)
{
	uint64_t r = 0, bit = 1ull << 62;

	while (bit > x) {
		bit >>= 2;
	}
	while (bit != 0u) {
		if (x >= r + bit) {
			x -= r + bit;
			r = (r >> 1) + bit;
		} else {
			r >>= 1;
		}
		bit >>= 2;
	}
	return (uint32_t)r;
}

/* 20 log10(level / 32768) in tenths of a dB (piecewise linear per octave; -99.9 for 0). */
static int
level_dbfs10(uint32_t level)
{
	uint32_t r = level;
	int tenths = 0;

	if (level == 0u) {
		return -999;
	}
	if (r >= 32768u) {
		return 0;
	}
	while (r < 16384u) {
		r *= 2u;
		tenths -= 60;
	}
	return tenths - (int)((32768u - r) * 60u / 16384u);
}

static bool
mic_capture_loop(bool for_darwin)
{
	uint32_t sec_frames = 0, sec_nonzero = 0, sec_peak = 0, sec_periods = 0, sec_empty = 0;
	int64_t sec_sum = 0;
	uint64_t sec_sq = 0;
	uint64_t total_frames = 0, total_nonzero = 0, total_sq = 0;
	int64_t total_sum = 0;
	uint32_t total_peak = 0, seconds = 0;
	unsigned next = 0, discarded_periods = 0, post_unmute_discard = 0;
	uint32_t fade_pos = 0;
	bool hpf1_released = false, settled = false, unmuted = false, emitting = false;
	bool heard_nothing = false, t1_snapped = false;
	int16_t t1_snap[12] = { 0 };
	uint64_t began = mach_absolute_time(), emit_began = 0;
	uint64_t now_ns = 0, emit_ns = 0, elapsed_ms = 0, emit_elapsed_ms = 0, heard_ms = 0;

	if (!gpr_sg_cmd("AudioReach capture graph started", APM_CMD_GRAPH_START)) {
		return false;
	}
	mic_graph_started = true;

	for (unsigned p = 0; p < MIC_PERIODS; p++) {
		if (!gpr_capture_read(p)) {
			say("mic_wcd9395: initial RD_SHMEM period %u could not be queued\n", p);
			return false;
		}
	}
	if (for_darwin) {
		say("mic_wcd9395: CAPTURING for /dev/hakios-mic (%u periods x 20 ms queued)\n", MIC_PERIODS);
	} else {
		say("mic_wcd9395: CAPTURING self-test for %u s (%u periods x 20 ms queued)\n", mic_secs, MIC_PERIODS);
	}

	for (;;) {
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &now_ns);
		elapsed_ms = now_ns / NSEC_PER_MSEC;
		if (emitting) {
			absolutetime_to_nanoseconds(mach_absolute_time() - emit_began, &emit_ns);
			emit_elapsed_ms = emit_ns / NSEC_PER_MSEC;
		}

		/* Ordered settle while muted: release analog HPF1_INIT -> switch to voice HPF -> unmute. */
		if (!hpf1_released && elapsed_ms >= MIC_HPF1_RELEASE_MS) {
			hpf1_released = wcd9395_hpf1_release();
		}
		if (!settled && hpf1_released && elapsed_ms >= MIC_HPF_SETTLE_MS) {
			settled = va_dec0_settled();
		}
		if (!unmuted && settled && elapsed_ms >= MIC_UNMUTE_MS) {
			unmuted = va_dec0_unmute();
			if (unmuted) {
				post_unmute_discard = MIC_POST_UNMUTE_DISCARD;
			}
		}
		if ((for_darwin ? __atomic_load_n(&darwin_wants, __ATOMIC_ACQUIRE) == 0u
		    : ((emitting && emit_elapsed_ms >= (uint64_t)mic_secs * 1000ull) ||
		    elapsed_ms >= (uint64_t)mic_secs * 1000ull + 2000ull)) ||
		    mic_stopping || mic_broken) {
			break;
		}
		if (elapsed_ms - heard_ms > 1500u) {
			if (mic_reads_done == 0u) {
				say("mic_wcd9395: NO RD_DONE_V2 received in 1.5 s: STOPPED\n");
			} else {
				say("mic_wcd9395: NOTHING HEARD in 1.5 s (%u reads, %u errors): STOPPED\n",
				    mic_reads_done, mic_read_errors);
			}
			heard_nothing = true;
			break;
		}
		if ((__atomic_load_n(&mic_ready_mask, __ATOMIC_ACQUIRE) & (1u << next)) == 0u) {
			sleep_ms(2);
			continue;
		}
		OSBitAndAtomic(~(1u << next), &mic_ready_mask);
		{
			int16_t *samples = (int16_t *)(mic_mem + (uintptr_t)MIC_PERIOD_STRIDE * next);
			uint32_t got = mic_read_sizes[next] / 2u;
			bool discard = false;

			hakios_cache_invalidate((uintptr_t)samples, (uintptr_t)samples + MIC_PERIOD_BYTES);
			if (got > MIC_PERIOD_FRAMES) {
				got = MIC_PERIOD_FRAMES;
			}
			if (got > 0u) {
				heard_ms = elapsed_ms;
			}

			/* Discard all muted settle periods and 2 post-unmute boundary periods before emitting. */
			if (!unmuted) {
				discard = true;
			} else if (post_unmute_discard > 0u) {
				post_unmute_discard--;
				discard = true;
			}
			if (discard) {
				discarded_periods++;
			} else {
				if (!emitting) {
					emit_began = mach_absolute_time();
					emitting = true;
					say("mic_wcd9395: settle complete after %llu ms (%u periods discarded); "
					    "applying %u-sample fade-in\n",
					    elapsed_ms, discarded_periods, MIC_FADEIN_FRAMES);
				}
				if (fade_pos < MIC_FADEIN_FRAMES && got > 0u) {
					for (uint32_t i = 0; i < got && fade_pos < MIC_FADEIN_FRAMES; i++, fade_pos++) {
						samples[i] = (int16_t)(((int32_t)samples[i] *
						    (int32_t)(fade_pos + 1u)) / (int32_t)MIC_FADEIN_FRAMES);
					}
				}
				if (got == 0u) {
					sec_empty++;
				}
				for (uint32_t i = 0; i < got; i++) {
					int32_t v = samples[i];
					uint32_t a = (uint32_t)(v < 0 ? -v : v);

					if (v != 0) {
						sec_nonzero++;
						total_nonzero++;
					}
					sec_sum += v;
					total_sum += v;
					sec_sq += (uint64_t)((int64_t)v * v);
					total_sq += (uint64_t)((int64_t)v * v);
					if (a > sec_peak) {
						sec_peak = a;
					}
					if (a > total_peak) {
						total_peak = a;
					}
				}
				sec_frames += got;
				total_frames += got;
				if (!for_darwin && !t1_snapped && seconds == 0u && sec_frames >= MIC_RATE) {
					for (uint32_t i = 0; i < 12u; i++) {
						t1_snap[i] = (i < got) ? samples[i] : 0;
					}
					t1_snapped = true;
				}
				if (for_darwin) {
					ring_put(samples, got);
				}
				if (hakios_audio_recording_mic() && got > 0u) {
					int16_t stereo[2 * 240];

					for (uint32_t i = 0; i < got; i += 240u) {
						uint32_t n = (got - i < 240u) ? (got - i) : 240u;

						for (uint32_t j = 0; j < n; j++) {
							stereo[2u * j] = stereo[2u * j + 1u] = samples[i + j];
						}
						hakios_audio_record_fed(stereo, n);
					}
				}
				sec_periods++;
			}
		}
		if (!gpr_capture_read(next)) {
			say("mic_wcd9395: RD_SHMEM requeue failed for period %u: STOPPED\n", next);
			mic_broken = true;
			break;
		}
		next = (next + 1u) % MIC_PERIODS;

		if (sec_frames >= MIC_RATE) {
			uint32_t rms = isqrt64(sec_sq / sec_frames);
			int rms_db = level_dbfs10(rms);
			int pk_db = level_dbfs10(sec_peak);

			seconds++;
			if (!for_darwin || seconds <= 3u || seconds % 30u == 0u) {
				say("mic_wcd9395: second %u: %u frames (%u nonzero, %u periods, %u empty), "
				    "rms %u (%d.%d dBFS), peak %u (%d.%d dBFS), dc %lld; reads %u, errors %u%s%s\n",
				    seconds, sec_frames, sec_nonzero, sec_periods, sec_empty,
				    rms, rms_db / 10, rms_db < 0 ? -rms_db % 10 : rms_db % 10,
				    sec_peak, pk_db / 10, pk_db < 0 ? -pk_db % 10 : pk_db % 10,
				    sec_sum / (int64_t)sec_frames, mic_reads_done, mic_read_errors,
				    unmuted ? "" : " (muted)", settled ? "" : " (settling)");
				if (!for_darwin && seconds == 1u && t1_snapped) {
					say("mic_wcd9395: t=1s samples[0..11]: %d %d %d %d %d %d %d %d %d %d %d %d\n",
					    t1_snap[0], t1_snap[1], t1_snap[2], t1_snap[3],
					    t1_snap[4], t1_snap[5], t1_snap[6], t1_snap[7],
					    t1_snap[8], t1_snap[9], t1_snap[10], t1_snap[11]);
				}
			}
			sec_frames = sec_nonzero = sec_periods = sec_empty = sec_peak = 0u;
			sec_sum = 0;
			sec_sq = 0u;
		}
	}

	if (total_frames > 0u) {
		uint32_t rms = isqrt64(total_sq / total_frames);
		int rms_db = level_dbfs10(rms);
		int pk_db = level_dbfs10(total_peak);

		say("mic_wcd9395: summary: %llu frames (%llu nonzero), dc %lld, rms %u (%d.%d dBFS), "
		    "peak %u (%d.%d dBFS), reads %u, errors %u, discarded %u periods\n",
		    total_frames, total_nonzero, total_sum / (int64_t)total_frames,
		    rms, rms_db / 10, rms_db < 0 ? -rms_db % 10 : rms_db % 10,
		    total_peak, pk_db / 10, pk_db < 0 ? -pk_db % 10 : pk_db % 10,
		    mic_reads_done, mic_read_errors, discarded_periods);
	}
	return !heard_nothing && !mic_broken && (for_darwin || total_frames > 0u);
}

static bool
stage_m23_path_up(void)
{
	if (!stage_m22_enum_and_scp_id()) {
		return false;
	}
	if (!wcd9395_codec_init()) {
		return false;
	}
	if (!gpr_capture_on()) {
		return false;
	}
	if (!va_dec0_on()) {
		return false;
	}
	if (!wcd9395_amic1_on()) {
		return false;
	}
	if (!swr2_datapath_on()) {
		return false;
	}
	return true;
}

/* ---- teardown & lifecycle ------------------------------------------------------------------------- */

static void
teardown(bool allow_gpr)
{
	gpr_capture_off(allow_gpr);
	if (allow_gpr) {
		swr2_datapath_off();
		wcd9395_amic1_off();
	} else {
		swr_dp_on = false;
		wcd_amic_on = false;
	}
	va_dec0_off();
	swr2_master_stop();
	va_fsgen_restore();
	lpi_pins_restore();
	codec_reset_restore();
	codec_dev = 0;
	prm_votes_off(allow_gpr);
}

static bool
blocks_from_board(void)
{
	const struct hakios_board *b = hakios_board();

	if (b == NULL || !hakios_board_has(HAKIOS_HAS_MIC_WCD9395)) {
		say("mic_wcd9395: disabled: board lacks feature \"mic-wcd9395\"\n");
		return false;
	}
	if (!b->mic.wired || b->pins.tlmm == 0 || b->lpass.va_macro == 0 || b->lpass.tx_macro == 0 ||
	    b->lpass.rx_macro == 0 || b->lpass.swr2 == 0 || b->lpass.swr1 == 0 ||
	    b->lpass.lpi_tlmm == 0 || b->lpass.wakeup_reg == 0) {
		say("mic_wcd9395: disabled: incomplete lpass/mic/pins wiring in board table\n");
		return false;
	}
	if (pin_is_forbidden(b->mic.codec_reset)) {
		say("mic_wcd9395: REFUSING forbidden codec-reset GPIO %u\n", b->mic.codec_reset);
		return false;
	}
	if (swr_addr_is_forbidden(b->lpass.swr2) || swr_addr_is_forbidden(b->lpass.swr1)) {
		say("mic_wcd9395: REFUSING forbidden SoundWire master address (swr2=%#x swr1=%#x)\n",
		    b->lpass.swr2, b->lpass.swr1);
		return false;
	}
	reset_pin = b->mic.codec_reset;
	blk_tlmm.phys = b->pins.tlmm;
	blk_tlmm.base = 0;
	blk_wakeup.phys = b->lpass.wakeup_reg & ~0xfffu;
	blk_wakeup.base = 0;
	wakeup_off = b->lpass.wakeup_reg & 0xfffu;
	blk_lpi.phys = b->lpass.lpi_tlmm;
	blk_lpi.base = 0;
	blk_va.phys = b->lpass.va_macro;
	blk_va.base = 0;
	blk_tx.phys = b->lpass.tx_macro;
	blk_tx.base = 0;
	blk_swr2.phys = b->lpass.swr2;
	blk_swr2.base = 0;
	return true;
}

static void
run_darwin_mic(void)
{
	unsigned recordings = 0, failures = 0;

	mic_ring = kalloc_data(RING_FRAMES * sizeof(int16_t), Z_WAITOK | Z_ZERO);
	mic_cdev_major = cdevsw_add(-1, &mic_wcd_cdevsw);
	if (mic_ring == NULL || mic_cdev_major < 0 ||
	    (mic_devfs_node = devfs_make_node(makedev(mic_cdev_major, 0), DEVFS_CHAR,
	    UID_ROOT, GID_WHEEL, 0666, "hakios-mic")) == NULL) {
		say("mic_wcd9395: /dev/hakios-mic cannot be created\n");
		mic_dev_cleanup();
		return;
	}
	say("mic_wcd9395: /dev/hakios-mic ready (48 kHz 16-bit LE mono ring, feeding Darwin 'Codec' HAL)\n");

	while (!mic_stopping) {
		uint64_t began, ns = 0;
		bool failed;

		if (__atomic_load_n(&darwin_wants, __ATOMIC_ACQUIRE) == 0u) {
			assert_wait_timeout((event_t)&darwin_wants, THREAD_UNINT, 200, NSEC_PER_MSEC);
			if (mic_stopping || __atomic_load_n(&darwin_wants, __ATOMIC_ACQUIRE) != 0u) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
			continue;
		}
		lck_mtx_lock(&mic_wcd_lock);
		if (mic_stopping) {
			lck_mtx_unlock(&mic_wcd_lock);
			break;
		}
		mic_broken = false;
		cmd_read_id = 0;
		recordings++;
		ring_primed = false;
		ring_skipped = ring_dry = 0u;
		ring_read = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE);
		began = mach_absolute_time();
		say("mic_wcd9395: Darwin capture %u starting\n", recordings);

		failed = !prm_votes_on() || !stage_m23_path_up() || !mic_capture_loop(true) || mic_broken;
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		say("mic_wcd9395: Darwin capture %u %s after %llu.%llu s (%llu skipped, %llu dry)\n",
		    recordings, failed ? "BROKE OFF" : "ended",
		    ns / NSEC_PER_SEC, (ns % NSEC_PER_SEC) / (NSEC_PER_SEC / 10u),
		    ring_skipped, ring_dry);
		teardown(true);
		lck_mtx_unlock(&mic_wcd_lock);

		if (failed) {
			if (++failures >= 3u) {
				say("mic_wcd9395: three Darwin captures failed; staying off until shutdown\n");
				break;
			}
			for (unsigned waited = 0; waited < DARWIN_RETRY_MS && !mic_stopping; waited += 20u) {
				sleep_ms(20);
			}
		} else {
			failures = 0u;
		}
	}
}

static void
run_wcd9395(void)
{
	if (mic_level == 4u) {
		run_darwin_mic();
		return;
	}

	lck_mtx_lock(&mic_wcd_lock);
	mic_broken = false;
	cmd_read_id = 0;

	say("mic_wcd9395: starting stage mic=%u (swr2=%#x lpi-tlmm=%#x reset-gpio=%u)\n",
	    mic_level, blk_swr2.phys, blk_lpi.phys, reset_pin);

	if (!prm_votes_on()) {
		say("mic_wcd9395: PRM resource voting failed; aborting without MMIO access\n");
		teardown(true);
		lck_mtx_unlock(&mic_wcd_lock);
		return;
	}

	probe_readonly();

	if (mic_level == 1u) {
		say("mic_wcd9395: stage M2.1 (RO probe) complete\n");
	} else if (mic_level == 2u) {
		bool ok = stage_m22_enum_and_scp_id();

		say("mic_wcd9395: stage M2.2 (SWR v2.0.2 enum + SCP ID) %s\n", ok ? "complete" : "FAILED");
	} else if (mic_level == 3u) {
		bool ok = stage_m23_path_up() && mic_capture_loop(false);

		say("mic_wcd9395: stage M2.3 (AMIC1 + AudioReach capture self-test) %s\n",
		    ok ? "complete" : "FAILED");
	}

	teardown(true);
	lck_mtx_unlock(&mic_wcd_lock);
}

static void
mic_wcd9395_thread(__unused void *parameter, __unused wait_result_t result)
{
	run_wcd9395();
	mic_running = false;
	thread_terminate(current_thread());
}

void
hakios_mic_wcd9395_dsp_up(void)
{
	int32_t asked = 0;
	uint32_t v;
	thread_t thread;

	if (!PE_parse_boot_argn("mic", &asked, sizeof(asked)) || asked == 0) {
		return;
	}
	if (asked < 0 || asked > 4) {
		say("mic_wcd9395: mic=%d unsupported (use mic=1 RO probe, mic=2 SWR enum, mic=3 self-test, mic=4 /dev/hakios-mic)\n",
		    asked);
		return;
	}
	if (!blocks_from_board()) {
		return;
	}
	mic_secs = 3u;
	mic_gain = 6u;
	mic_dig_gain = MIC_DIG_GAIN_DEFAULT;
	mic_adc_mode = WCD9395_ADC_MODE_NORMAL;
	mic_hpf = VA_HPF_150HZ;
	mic_swr_port = 2u;
	mic_input = 1u;
	if (PE_parse_boot_argn("mic_secs", &v, sizeof(v))) {
		mic_secs = v < 1u ? 1u : v > 600u ? 600u : v;
	}
	/* mic_gain=N: WCD9395 ADC1 analog PGA gain (0..20, 1.5 dB/step; default 6 = +9.0 dB). */
	if (PE_parse_boot_argn("mic_gain", &v, sizeof(v))) {
		mic_gain = v > 20u ? 20u : v;
	}
	/* mic_dig_gain=N: VA-macro DEC0 digital gain in VA_TX0_VOL_CTL (0..24 dB, 1 dB/step; default 12 = +12 dB). */
	if (PE_parse_boot_argn("mic_dig_gain", &v, sizeof(v))) {
		mic_dig_gain = v > MIC_DIG_GAIN_MAX ? MIC_DIG_GAIN_MAX : v;
	}
	/* mic_adc_mode=N: WCD9395 ADC1 mode in 0x3410[3:0] (3=ADC_NORMAL 4.8 MHz default, 5=ADC_LP 2.4 MHz). */
	if (PE_parse_boot_argn("mic_adc_mode", &v, sizeof(v))) {
		if (v == WCD9395_ADC_MODE_NORMAL || v == WCD9395_ADC_MODE_LP) {
			mic_adc_mode = v;
		}
	}
	/* mic_hpf=N: VA-macro DEC0 steady HPF cutoff in VA_TX0_PATH_CFG0[6:5] (0=4 Hz, 1=75 Hz, 2=150 Hz default). */
	if (PE_parse_boot_argn("mic_hpf", &v, sizeof(v))) {
		mic_hpf = v > VA_HPF_150HZ ? VA_HPF_150HZ : v;
	}
	/* mic_swr_port=N: swr2 Master DP port for ADC1 (1..5; default 2 from phone.dts ch_type 0x2e). */
	if (PE_parse_boot_argn("mic_swr_port", &v, sizeof(v))) {
		mic_swr_port = v < 1u ? 1u : v > 5u ? 5u : v;
	}
	/* mic_input=N: VA_ADC_MUX0_CFG0 input (default 1 = SWR_MIC0 / swr2 Master Port 2 ch0; 0 = ZERO). */
	if (PE_parse_boot_argn("mic_input", &v, sizeof(v))) {
		mic_input = v > 15u ? 15u : v;
	}

	mic_level = (uint32_t)asked;
	mic_stopping = false;
	mic_running = true;
	if (kernel_thread_start(mic_wcd9395_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		mic_running = false;
		say("mic_wcd9395: failed to start worker thread\n");
	}
}

void
hakios_mic_wcd9395_dsp_down(void)
{
	mic_stopping = true;
	thread_wakeup((event_t)&darwin_wants);
	for (unsigned waited = 0; waited < 5000u && mic_running; waited += 10u) {
		sleep_ms(10);
	}
	lck_mtx_lock(&mic_wcd_lock);
	teardown(true);
	mic_dev_cleanup();
	lck_mtx_unlock(&mic_wcd_lock);
}

void
hakios_mic_wcd9395_quiesce(void)
{
	/* Panic / loader-return path: no locks, no sleeping, no GPR; restore touched MMIO cleanly. */
	mic_stopping = true;
	teardown(false);
	kept_replay();
}

void
hakios_mic_wcd9395_init(void)
{
	if (!hakios_board_has(HAKIOS_HAS_MIC_WCD9395)) {
		return;
	}
	hakios_adsp_register_mic(hakios_mic_wcd9395_dsp_up, hakios_mic_wcd9395_dsp_down, hakios_mic_wcd9395_quiesce);
}
