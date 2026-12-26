/* SPDX-License-Identifier: MIT
 * SM8850 (OnePlus 15 infiniti / Xiaomi 17 Pro Max popsicle) USB DWC3 + APPS SMMU profile.
 * Verified against SM8850 DT:
 *   ssusb@a600000/dwc3@a600000  reg = <0x0a600000 0xd93c>, interrupts = SPI 0x85 (INTID 165)
 *   apps-smmu@15000000          iommus = <&apps_smmu 0x40 0x0> (SID 0x40)
 *   clock-controller@100000     qcom,canoe-gcc (inherited-state only; zero unverified GCC/PMIC writes)
 */
#ifndef QUD_SM8850_H
#define QUD_SM8850_H

#define QUD_SOC_NAME "sm8850"

#ifndef QUD_SCREENSHOT_MAX_BYTES
#define QUD_SCREENSHOT_MAX_BYTES 4096u
#endif

#define QUD_USB_VID 0x1209u
#define QUD_USB_PID 0x316eu
#define QUD_USB_SERIAL "HakiosUsbMux"
#define QUD_USB_PRODUCT "HakiOS USB"

#define QUD_GCC_BASE 0x00100000ULL
#define QUD_GCC_BYTES 0x60000u

#define QUD_DWC3_BASE 0x0a600000ULL
#define QUD_DWC3_BYTES 0x100000u
#define QUD_SMMU_BASE 0x15000000ULL
#define QUD_SMMU_BYTES 0x100000ULL

#define QUD_STREAM_ID 0x40u
#define QUD_DMA_PREFER_IDENTITY 1
#define QUD_DMA_BYPASS_BANK 1
#define QUD_DMA_IOVA 0x90000000ULL

/* Inherited-state clock/GDSC offsets (read-only qualification unless qcom-usb-prepare=1). */
#define QUD_GCC_CBCR_OFFSETS {0x39018u, 0x39028u, 0x3902cu, 0x3908cu, 0x39090u}
#define QUD_GCC_CLOCK_OFFSETS {0x39018u, 0x39028u, 0x3902cu, 0x3908cu, 0x39090u}
#define QUD_GCC_CLOCK_NO_POLL_OFFSETS {0u}
#define QUD_GCC_QUSB2PHY_BCR_OFFSET 0x12000u
#define QUD_GCC_AHB2PHY_BCR_OFFSET 0x12000u
#define QUD_GCC_BCR_OFFSET 0x39000u
#define QUD_GCC_GDSCR_OFFSET 0x39004u
#define QUD_GCC_CFG_GDSCR_OFFSET 0x39008u
#define QUD_GDSC_LEGACY_PWR_ON 0

#define QUD_QSCRATCH_HS_PHY_CTRL_OFFSET 0xf8810u
#define QUD_QSCRATCH_VBUS_MASK ((1u << 20) | (1u << 28))
#define QUD_SM8750_PHY_WAKE 0
#define QUD_PSCI_SMC_RESET 0

#endif
