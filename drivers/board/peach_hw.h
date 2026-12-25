/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) hardware register offsets, protocol
 * constants, shared structs, and CE/HTC/HTT/WMI cross-file APIs.
 *
 * Strictly self-contained (depends only on <stdbool.h>, <stddef.h>, <stdint.h>)
 * so every driver module compiles identically in XNU kernel and host unit tests.
 */
#ifndef _HAKIOS_BOARD_PEACH_HW_H
#define _HAKIOS_BOARD_PEACH_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- portable DMA barriers & unaligned-safe LE accessors ------------------------------------------ */

static inline void
peach_dma_rmb(void)
{
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ volatile("dmb oshld" ::: "memory");
#else
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
#endif
}

static inline void
peach_dma_wmb(void)
{
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ volatile("dmb oshst" ::: "memory");
#else
	__atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

static inline void
peach_dma_mb(void)
{
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ volatile("dmb osh" ::: "memory");
#else
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

static inline void
peach_mb(void)
{
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ volatile("dsb sy" ::: "memory");
#else
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

static inline uint16_t
peach_rd16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void
peach_wr16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline uint32_t
peach_rd32(const uint8_t *p)
{
	return (uint32_t)p[0] |
	    ((uint32_t)p[1] << 8) |
	    ((uint32_t)p[2] << 16) |
	    ((uint32_t)p[3] << 24);
}

static inline void
peach_wr32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline uint64_t
peach_rd64(const uint8_t *p)
{
	return (uint64_t)peach_rd32(p) | ((uint64_t)peach_rd32(p + 4) << 32);
}

static inline void
peach_wr64(uint8_t *p, uint64_t v)
{
	peach_wr32(p, (uint32_t)(v & 0xffffffffu));
	peach_wr32(p + 4, (uint32_t)(v >> 32));
}

/* ---- chip register unit bases & common SRNG/CE register layout ------------------------------------ */

#define PEACH_UNIT_WBM                      0x00a34000u
#define PEACH_UNIT_REO                      0x00a38000u
#define PEACH_UNIT_TCL                      0x00a44000u
#define PEACH_UNIT_CE0_SRC                  0x01b80000u
#define PEACH_UNIT_CE0_DST                  0x01b81000u
#define PEACH_CE_UNIT_STRIDE                0x2000u

/* Common SRNG/CE R0 offsets */
#define PEACH_RING_BASE_LSB                 0x00u
#define PEACH_RING_BASE_MSB                 0x04u
#define PEACH_RING_ID                       0x08u
#define PEACH_RING_MISC                     0x10u
#define PEACH_DST_RING_HP_ADDR_LO           0x14u
#define PEACH_DST_RING_HP_ADDR_HI           0x18u
#define PEACH_SRC_RING_TP_ADDR_LO           0x1cu
#define PEACH_SRC_RING_TP_ADDR_HI           0x20u
#define PEACH_DST_RING_PRODUCER_INT         0x24u
#define PEACH_SRC_RING_CONSUMER_INT0        0x30u
#define PEACH_SRC_RING_CONSUMER_INT1        0x34u

#define PEACH_RING_BASE_MSB_ADDR_HI_MASK    0xffu
#define PEACH_RING_BASE_MSB_SIZE_SHIFT      8u
#define PEACH_RING_BASE_MSB_SIZE_MASK       0xfffffu
#define PEACH_RING_ID_ENTRY_SIZE_MASK       0xffu
#define PEACH_RING_ID_RING_ID_SHIFT         8u
#define PEACH_RING_MISC_NO_RING_ID          (1u << 0)
#define PEACH_RING_MISC_LOOP_CNT_DIS        (1u << 1)
#define PEACH_RING_MISC_ENABLE              (1u << 6)

/* ---- Copy Engine (CE) constants ------------------------------------------------------------------- */

#define PEACH_CE_STATUS_RING_BASE           0x58u
#define PEACH_CE_DST_RING_CTRL              0xb0u
#define PEACH_CE_DST_RING_CTRL_MAX_LEN      0xffffu
#define PEACH_CE_R2_HP                      0x400u
#define PEACH_CE_R2_TP                      0x404u
#define PEACH_CE_STATUS_R2_HP               0x408u
#define PEACH_CE_STATUS_R2_TP               0x40cu
#define PEACH_CE_RING_SIZE_MAX_WORDS        0xffffu

#define PEACH_RING_ID_CE0_SRC               64u
#define PEACH_RING_ID_CE0_DST               81u
#define PEACH_RING_ID_CE0_DST_STATUS        100u

#define PEACH_CE_SRC_DESC_WORDS             4u
#define PEACH_CE_DST_DESC_WORDS             2u
#define PEACH_CE_STATUS_DESC_WORDS          4u

#define PEACH_CE_DESC_ADDR_HI_MASK          0xffu
#define PEACH_CE_DESC_BYTE_SWAP             (1u << 9)
#define PEACH_CE_DESC_GATHER                (1u << 11)
#define PEACH_CE_DESC_LEN_SHIFT             16u
#define PEACH_CE_DESC_LEN_MASK              0xffffu
#define PEACH_CE_DESC_META_MASK             0xffffu
#define PEACH_CE_DESC_RING_ID_SHIFT         20u
#define PEACH_CE_STATUS_LEN_SHIFT           16u
#define PEACH_CE_STATUS_LEN_MASK            0xffffu

#define PEACH_CE_HOST_PIPE_COUNT            5u
#define PEACH_CE_PIPE_CTRL_OUT              0u
#define PEACH_CE_PIPE_DATA_IN               1u
#define PEACH_CE_PIPE_MSG_IN                2u
#define PEACH_CE_PIPE_MSG_OUT               3u
#define PEACH_CE_PIPE_HTT_OUT               4u

#define PEACH_CE_PIPE0_SRC_ENTRIES          16u
#define PEACH_CE_PIPE1_DST_ENTRIES          32u
#define PEACH_CE_PIPE2_DST_ENTRIES          64u
#define PEACH_CE_PIPE3_SRC_ENTRIES          32u
#define PEACH_CE_PIPE4_SRC_ENTRIES          32u
#define PEACH_CE_DST_KEEP_FREE              2u
#define PEACH_CE_RX_BUFS_MAX                64u
#define PEACH_CE_TX_BUFS                    8u
#define PEACH_CE_TX_SLOTS_MAX               32u
#define PEACH_CE_HTT_BUF_BYTES              256u
#define PEACH_CE_BUF_BYTES                  2048u
#define PEACH_CE_WMI_BUF_BYTES              3520u

#define PEACH_CE_NC_SLAB_BYTES              (16u * 1024u)
#define PEACH_CE_BUF_POOL_BYTES             (320u * 1024u)

/* HTC service IDs */
#define PEACH_SVC_CTRL                      0x0001u
#define PEACH_SVC_WMI_CONTROL               0x0100u
#define PEACH_SVC_WMI_DATA_BE               0x0101u
#define PEACH_SVC_WMI_DATA_BK               0x0102u
#define PEACH_SVC_WMI_DATA_VI               0x0103u
#define PEACH_SVC_WMI_DATA_VO               0x0104u
#define PEACH_SVC_HTT_DATA                  0x0300u

/* ---- Host Target Communications (HTC) constants --------------------------------------------------- */

#define PEACH_HTC_HDR_BYTES                 8u
#define PEACH_HTC_ENDPOINTS                 9u
#define PEACH_HTC_MAX_CTRL_MSG              256u
#define PEACH_HTC_MAX_MSG                   4096u

#define PEACH_HTC_HDR_EP_MASK               0xffu
#define PEACH_HTC_HDR_FLAGS_SHIFT           8u
#define PEACH_HTC_HDR_LEN_SHIFT             16u
#define PEACH_HTC_FLAG_NEED_CREDIT_UPDATE   0x01u
#define PEACH_HTC_FLAG_TRAILER_PRESENT      0x02u
#define PEACH_HTC_CTRL_TRAILER_SHIFT        0u
#define PEACH_HTC_CTRL_SEQ_SHIFT            8u

#define PEACH_HTC_MSG_READY                 1u
#define PEACH_HTC_MSG_CONNECT_SERVICE       2u
#define PEACH_HTC_MSG_CONNECT_SERVICE_RESP  3u
#define PEACH_HTC_MSG_SETUP_COMPLETE        4u
#define PEACH_HTC_MSG_SETUP_COMPLETE_EX     5u

#define PEACH_HTC_MSG_ID_MASK               0xffffu
#define PEACH_HTC_SERVICE_SHIFT             16u
#define PEACH_HTC_READY_CREDITS_SHIFT       16u
#define PEACH_HTC_READY_CREDIT_SIZE_MASK    0xffffu
#define PEACH_HTC_READY_EP_SHIFT            16u
#define PEACH_HTC_CONN_FLAGS_MASK           0xffffu
#define PEACH_HTC_CONN_RECV_ALLOC_SHIFT     8u
#define PEACH_HTC_CONN_FLAG_DIS_CREDIT_FLOW (1u << 3)
#define PEACH_HTC_RESP_STATUS_MASK          0xffu
#define PEACH_HTC_RESP_EP_SHIFT             8u
#define PEACH_HTC_RESP_MAX_MSG_SHIFT        16u
#define PEACH_HTC_CONN_STATUS_SUCCESS       0u

#define PEACH_HTC_RECORD_CREDITS            1u
#define PEACH_HTC_RECORD_HDR_BYTES          4u
#define PEACH_HTC_CREDIT_REPORT_BYTES       4u

/* ---- Host Target Transport (HTT) constants -------------------------------------------------------- */

#define PEACH_HTT_H2T_VERSION_REQ           0x00u
#define PEACH_HTT_H2T_SRING_SETUP           0x0bu
#define PEACH_HTT_H2T_RX_RING_SELECTION_CFG 0x0cu

#define PEACH_HTT_T2H_VERSION_CONF          0x00u
#define PEACH_HTT_T2H_PEER_MAP              0x03u
#define PEACH_HTT_T2H_PEER_UNMAP            0x04u
#define PEACH_HTT_T2H_PEER_MAP2             0x1eu
#define PEACH_HTT_T2H_PEER_UNMAP2           0x1fu
#define PEACH_HTT_T2H_PEER_MAP3             0x2bu

#define PEACH_HTT_OPT_TCL_METADATA_VER      5u
#define PEACH_HTT_OPT_TCL_METADATA_LEN      4u
#define PEACH_HTT_TCL_METADATA_V2           2u

#define PEACH_HTT_SRNG_SETUP_WORDS          13u
#define PEACH_HTT_SRNG_LOOP_CNT_DIS         (1u << 25)
#define PEACH_HTT_HW_TO_SW                  0u
#define PEACH_HTT_SW_TO_HW                  1u
#define PEACH_HTT_SW_TO_SW                  2u

#define PEACH_HTT_RING_RXDMA_HOST_BUF       0u
#define PEACH_HTT_RING_RXDMA_MON_STATUS     1u
#define PEACH_HTT_RING_HOST1_TO_FW_RXBUF    5u
#define PEACH_HTT_RING_RXDMA_NON_MON_DEST   7u

#define PEACH_HTT_RX_REFILL_ENTRIES         8192u
#define PEACH_HTT_RX_MAC_BUF_ENTRIES        4096u
#define PEACH_HTT_RX_ERR_DST_ENTRIES        1024u
#define PEACH_HTT_RX_MON_STATUS_ENTRIES     64u
#define PEACH_HTT_RX_BUF_BYTES              2048u
#define PEACH_HTT_RX_RADIOS                 2u
#define PEACH_HTT_RX_BUF_ENTRY_WORDS        2u
#define PEACH_HTT_RX_ERR_DST_ENTRY_WORDS    8u
#define PEACH_HTT_RX_BUF_ADDR_HI_MASK       0xffu
#define PEACH_HTT_RX_BUF_RBM_SHIFT          8u
#define PEACH_HTT_RX_BUF_COOKIE_SHIFT       12u
#define PEACH_HTT_RX_BUF_COOKIE_MASK        0xfffffu

#define PEACH_HTT_RX_SEL_WORDS              18u
#define PEACH_HTT_RX_SEL_OFFSET_VALID       (1u << 26)
#define PEACH_HTT_RX_SEL_RX_MON             (1u << 28)
#define PEACH_HTT_RX_SEL_CTRL_BAR           (1u << 24)
#define PEACH_HTT_RX_SEL_DATA_MCAST         (1u << 18)
#define PEACH_HTT_RX_SEL_DATA_UCAST         (1u << 21)
#define PEACH_HTT_RX_SEL_DATA_NULL          (1u << 24)
#define PEACH_HTT_RX_SEL_TLVS               ((1u << 0) | (1u << 2) | (1u << 3))

/* ---- WMI commands, events, tags, parameters & flags ----------------------------------------------- */

#define PEACH_WMI_HDR_BYTES                 4u
#define PEACH_WMI_TLV_HDR_BYTES             4u
#define PEACH_WMI_CMD_ID_MASK               0xffffffu
#define PEACH_WMI_TLV_LEN_MASK              0xffffu
#define PEACH_WMI_TLV_TAG_SHIFT             16u
#define PEACH_WMI_PDEV_ID_SOC               0u

/* WMI commands */
#define PEACH_WMI_CMD_INIT                      0x00001u
#define PEACH_WMI_CMD_START_SCAN                0x03001u
#define PEACH_WMI_CMD_STOP_SCAN                 0x03002u
#define PEACH_WMI_CMD_SCAN_CHAN_LIST            0x03003u
#define PEACH_WMI_CMD_PDEV_SET_PARAM            0x04003u
#define PEACH_WMI_CMD_PDEV_SET_HW_MODE          0x0401eu
#define PEACH_WMI_CMD_PDEV_SET_MAC_CONFIG       0x0401fu
#define PEACH_WMI_CMD_VDEV_CREATE               0x05001u
#define PEACH_WMI_CMD_VDEV_DELETE               0x05002u
#define PEACH_WMI_CMD_VDEV_START                0x05003u
#define PEACH_WMI_CMD_VDEV_UP                   0x05005u
#define PEACH_WMI_CMD_VDEV_STOP                 0x05006u
#define PEACH_WMI_CMD_VDEV_DOWN                 0x05007u
#define PEACH_WMI_CMD_VDEV_SET_PARAM            0x05008u
#define PEACH_WMI_CMD_VDEV_INSTALL_KEY          0x05009u
#define PEACH_WMI_CMD_PEER_CREATE               0x06001u
#define PEACH_WMI_CMD_PEER_DELETE               0x06002u
#define PEACH_WMI_CMD_PEER_SET_PARAM            0x06004u
#define PEACH_WMI_CMD_PEER_ASSOC                0x06005u
#define PEACH_WMI_CMD_PEER_REORDER_QUEUE_SETUP  0x06013u
#define PEACH_WMI_CMD_PEER_UNMAP_RESPONSE       0x0601du
#define PEACH_WMI_CMD_MGMT_TX_SEND              0x07008u
#define PEACH_WMI_CMD_STA_POWERSAVE_MODE        0x09001u
#define PEACH_WMI_CMD_STA_POWERSAVE_PARAM       0x09002u
#define PEACH_WMI_CMD_REQUEST_STATS             0x16001u
#define PEACH_WMI_CMD_SET_CURRENT_COUNTRY       0x3a001u

/* WMI events */
#define PEACH_WMI_EVT_SERVICE_READY             0x00001u
#define PEACH_WMI_EVT_READY                     0x00002u
#define PEACH_WMI_EVT_SERVICE_AVAILABLE         0x00003u
#define PEACH_WMI_EVT_SCAN                      0x03001u
#define PEACH_WMI_EVT_CHAN_INFO                 0x04002u
#define PEACH_WMI_EVT_SERVICE_READY_EXT         0x04009u
#define PEACH_WMI_EVT_PDEV_SET_HW_MODE_RESP     0x04010u
#define PEACH_WMI_EVT_PDEV_HW_MODE_TRANSITION   0x04011u /* WMI_PDEV_HW_MODE_TRANSITION_EVENTID */
#define PEACH_WMI_EVT_PDEV_SET_MAC_CONFIG_RESP  0x04012u /* WMI_PDEV_SET_MAC_CONFIG_RESP_EVENTID */
#define PEACH_WMI_EVT_SERVICE_READY_EXT2        0x04022u
#define PEACH_WMI_EVT_VDEV_START_RESP           0x05001u
#define PEACH_WMI_EVT_VDEV_STOPPED              0x05002u
#define PEACH_WMI_EVT_VDEV_INSTALL_KEY_COMPLETE 0x05003u
#define PEACH_WMI_EVT_VDEV_TSF_REPORT           0x05005u /* WMI_VDEV_TSF_REPORT_EVENTID */
#define PEACH_WMI_EVT_VDEV_DELETE_RESP          0x05006u
#define PEACH_WMI_EVT_PEER_STA_KICKOUT          0x06001u
#define PEACH_WMI_EVT_PEER_ASSOC_CONF           0x06006u
#define PEACH_WMI_EVT_PEER_DELETE_RESP          0x06007u
#define PEACH_WMI_EVT_PEER_CREATE_CONF          0x0601au /* WMI_PEER_CREATE_CONF_EVENTID */
#define PEACH_WMI_EVT_MGMT_RX                   0x07001u
#define PEACH_WMI_EVT_MGMT_TX_COMPLETION        0x07006u
#define PEACH_WMI_EVT_ROAM                      0x0b001u
#define PEACH_WMI_EVT_ROAM_INIT_INFO            0x0b00bu /* WMI_GRP_ROAM init status (evt_attr_list tag 901, 8B) */
#define PEACH_WMI_EVT_UPDATE_FW_MEM_DUMP        0x16005u /* WMI_UPDATE_FW_MEM_DUMP_EVENTID (WMI_GRP_STATS, tag 397, 12B) */
#define PEACH_WMI_EVT_DEBUG_MSG                 0x1d003u
#define PEACH_WMI_EVT_UPDATE_STATS              0x1d004u
#define PEACH_WMI_EVT_CHAN_AVOID_INDICATION     0x1d00au /* WMI_CHAN_AVOID_INDICATION_EVENTID */
#define PEACH_WMI_EVT_DIAG                      0x1d011u
#define PEACH_WMI_EVT_MISC_INIT_INFO            0x1d021u /* WMI_GRP_MISC init table (evt_attr_list tag 1075, 8B + 8x8B) */
#define PEACH_WMI_EVT_REG_CHAN_LIST_CC          0x3a001u
#define PEACH_WMI_EVT_REG_CHAN_LIST_CC_EXT      0x3a003u

/* WMI TLV tags */
#define PEACH_WMI_TAG_ARRAY_UINT32              0x010u
#define PEACH_WMI_TAG_ARRAY_BYTE                0x011u
#define PEACH_WMI_TAG_ARRAY_STRUCT              0x012u
#define PEACH_WMI_TAG_ARRAY_FIXED_STRUCT        0x013u
#define PEACH_WMI_TAG_SERVICE_READY_EVENT       0x020u
#define PEACH_WMI_TAG_HAL_REG_CAPS              0x021u
#define PEACH_WMI_TAG_HOST_MEM_REQ              0x022u
#define PEACH_WMI_TAG_READY_EVENT               0x023u
#define PEACH_WMI_TAG_SCAN_EVENT                0x024u
#define PEACH_WMI_TAG_CHAN_INFO_EVENT           0x026u
#define PEACH_WMI_TAG_VDEV_START_RESP_EVENT     0x028u
#define PEACH_WMI_TAG_VDEV_STOPPED_EVENT        0x029u
#define PEACH_WMI_TAG_VDEV_INSTALL_KEY_COMP_EV  0x02au
#define PEACH_WMI_TAG_PEER_STA_KICKOUT_EVENT    0x02bu
#define PEACH_WMI_TAG_MGMT_RX_HDR               0x02cu
#define PEACH_WMI_TAG_ROAM_EVENT                0x030u
#define PEACH_WMI_TAG_STATS_EVENT               0x046u
#define PEACH_WMI_TAG_INIT_CMD                  0x04au
#define PEACH_WMI_TAG_RESOURCE_CONFIG           0x04bu
#define PEACH_WMI_TAG_HOST_MEMORY_CHUNK         0x04cu
#define PEACH_WMI_TAG_START_SCAN_CMD            0x04du
#define PEACH_WMI_TAG_STOP_SCAN_CMD             0x04eu
#define PEACH_WMI_TAG_SCAN_CHAN_LIST_CMD        0x04fu
#define PEACH_WMI_TAG_CHANNEL                   0x050u
#define PEACH_WMI_TAG_PDEV_SET_PARAM_CMD        0x052u
#define PEACH_WMI_TAG_VDEV_CREATE_CMD           0x056u
#define PEACH_WMI_TAG_VDEV_DELETE_CMD           0x057u
#define PEACH_WMI_TAG_VDEV_START_CMD            0x058u
#define PEACH_WMI_TAG_VDEV_UP_CMD               0x05cu
#define PEACH_WMI_TAG_VDEV_STOP_CMD             0x05du
#define PEACH_WMI_TAG_VDEV_DOWN_CMD             0x05eu
#define PEACH_WMI_TAG_VDEV_SET_PARAM_CMD        0x05fu
#define PEACH_WMI_TAG_VDEV_INSTALL_KEY_CMD      0x060u
#define PEACH_WMI_TAG_PEER_CREATE_CMD           0x061u
#define PEACH_WMI_TAG_PEER_DELETE_CMD           0x062u
#define PEACH_WMI_TAG_PEER_SET_PARAM_CMD        0x064u
#define PEACH_WMI_TAG_PEER_ASSOC_CMD            0x065u
#define PEACH_WMI_TAG_VHT_RATE_SET              0x066u
#define PEACH_WMI_TAG_STA_PS_MODE_CMD           0x06cu
#define PEACH_WMI_TAG_STA_PS_PARAM_CMD          0x06du
#define PEACH_WMI_TAG_REQUEST_STATS_CMD         0x08fu
#define PEACH_WMI_TAG_VDEV_TXRX_STREAMS         0x19bu
#define PEACH_WMI_TAG_MGMT_TX_SEND_CMD          0x1a6u
#define PEACH_WMI_TAG_MGMT_TX_COMPL_EVENT       0x1a7u
#define PEACH_WMI_TAG_SERVICE_READY_EXT_EVENT   0x1acu
#define PEACH_WMI_TAG_PEER_ASSOC_CONF_EVENT     0x1b2u
#define PEACH_WMI_TAG_VDEV_DELETE_RESP_EVENT    0x1c2u
#define PEACH_WMI_TAG_PEER_DELETE_RESP_EVENT    0x1c3u
#define PEACH_WMI_TAG_PDEV_SET_HW_MODE_CMD      0x203u
#define PEACH_WMI_TAG_PDEV_SET_MAC_CONFIG_CMD   0x204u
#define PEACH_WMI_TAG_PDEV_SET_HW_MODE_RESP     0x206u
#define PEACH_WMI_TAG_MAC_PHY_CAPS              0x210u
#define PEACH_WMI_TAG_HW_MODE_CAPS              0x211u
#define PEACH_WMI_TAG_SOC_MAC_PHY_HW_MODE_CAPS  0x212u
#define PEACH_WMI_TAG_HAL_REG_CAPS_EXT          0x213u
#define PEACH_WMI_TAG_SOC_HAL_REG_CAPS          0x214u
#define PEACH_WMI_TAG_REORDER_QUEUE_SETUP_CMD   0x225u
#define PEACH_WMI_TAG_SERVICE_AVAILABLE_EVENT   0x22fu
#define PEACH_WMI_TAG_SET_CURRENT_COUNTRY_CMD   0x25fu
#define PEACH_WMI_TAG_REG_RULE                  0x260u
#define PEACH_WMI_TAG_REG_CHAN_LIST_CC_EVENT    0x261u
#define PEACH_WMI_TAG_MGMT_TX_SEND_PARAMS       0x284u
#define PEACH_WMI_TAG_HE_RATE_SET               0x285u
#define PEACH_WMI_TAG_PEER_UNMAP_RESPONSE_CMD   0x309u
#define PEACH_WMI_TAG_SERVICE_READY_EXT2_EVENT  0x334u
#define PEACH_WMI_TAG_REG_RULE_EXT              0x3a9u
#define PEACH_WMI_TAG_REG_CHAN_LIST_CC_EXT_EV   0x3aau
#define PEACH_WMI_TAG_MLO_PEER_ASSOC_PARAMS     0x3d0u
#define PEACH_WMI_TAG_MLO_PEER_CREATE_PARAMS    0x3d5u
#define PEACH_WMI_TAG_MLO_VDEV_START_PARAMS     0x3d6u

/* WMI service bits & resource config (aligned with ColorOS Peach v2 87-word schema) */
#define PEACH_WMI_SVC_11AX                      98u
#define PEACH_WMI_SVC_EXT_FIRST                 128u
#define PEACH_WMI_SVC_NEW_HTT_MSG_FMT           176u /* host enum 162 -> wire 0xb0 */
#define PEACH_WMI_SVC_PEER_UNMAP_CONF           182u /* host enum 163 -> wire 0xb6 */
#define PEACH_WMI_SVC_DB2DBM                    196u /* host enum 178 -> wire 0xc4 */
#define PEACH_WMI_SVC_EXT2_FIRST                256u
#define PEACH_WMI_SVC_290                       365u /* host enum 290 -> wire 0x16d */
#define PEACH_WMI_MAX_MEM_REQS                  32u
#define PEACH_WMI_RESOURCE_CONFIG_WORDS         87u
#define PEACH_WMI_CFG_NUM_VDEVS                 4u
#define PEACH_WMI_CFG_NUM_PEERS                 16u
#define PEACH_WMI_CFG_NUM_OFFLOAD_PEERS         3u
#define PEACH_WMI_CFG_NUM_OFFLOAD_REORDER_BUFS  3u
#define PEACH_WMI_CFG_NUM_PEER_KEYS             2u
#define PEACH_WMI_CFG_NUM_TIDS                  32u
#define PEACH_WMI_CFG_AST_SKID_LIMIT            16u
#define PEACH_WMI_CFG_RX_TIMEOUT_LO_PRI         100u
#define PEACH_WMI_CFG_RX_TIMEOUT_HI_PRI         40u
#define PEACH_WMI_CFG_DECAP_NATIVE_WIFI         1u
#define PEACH_WMI_CFG_DECAP_ETHERNET            2u
#define PEACH_WMI_CFG_SCAN_MAX_PENDING          4u
#define PEACH_WMI_CFG_BMISS_OFFLOAD_VDEV        3u
#define PEACH_WMI_CFG_ROAM_OFFLOAD_VDEV         3u
#define PEACH_WMI_CFG_ROAM_OFFLOAD_PROFILES     8u
#define PEACH_WMI_CFG_TX_DBG_LOG_SIZE           1024u
#define PEACH_WMI_CFG_VOW_CONFIG                0u
#define PEACH_WMI_CFG_GTK_OFFLOAD_VDEV          2u
#define PEACH_WMI_CFG_NUM_MSDU_DESC             0x400u
#define PEACH_WMI_CFG_MAX_FRAG_ENTRIES          0xau
#define PEACH_WMI_CFG_NUM_TDLS_VDEVS            1u
#define PEACH_WMI_CFG_NUM_TDLS_CONN_ENTRIES     8u
#define PEACH_WMI_CFG_BEACON_TX_OFFLOAD_VDEV    2u
#define PEACH_WMI_CFG_NUM_MCAST_FILTER_ENTRIES  0x20u
#define PEACH_WMI_CFG_NUM_WOW_FILTERS           0x16u
#define PEACH_WMI_CFG_FLAG1_BASE                ((1u << 9) | (1u << 10) | (1u << 18) | (1u << 30))
#define PEACH_WMI_CFG_FLAG1_NEW_HTT_MSG_FMT     (1u << 19)
#define PEACH_WMI_CFG_FLAG1_PEER_UNMAP_CONF     (1u << 20)
#define PEACH_WMI_CFG_PEER_MAP_UNMAP_VER        0x32u
#define PEACH_WMI_CFG_EMA_MAX_PROFILE_PERIOD    32u
#define PEACH_WMI_CFG_NUM_MAX_STA_VDEVS         4u
#define PEACH_WMI_CFG_FLAGS2_BASE               ((1u << 14) | (1u << 23))
#define PEACH_WMI_CFG_FLAGS2_SVC290             (2u << 4)
#define PEACH_WMI_CFG_HOST_SERVICE_FLAGS        ((1u << 1) | (1u << 5))
#define PEACH_WMI_CFG_W69                       0x10u
#define PEACH_WMI_CFG_STA_MLO_CONN_MAX_NUM      2u

/* WMI HW mode, MAC config & PDEV params */
#define PEACH_WMI_HW_MODE_DBS                   1u
#define PEACH_WMI_FW_CONFIG_ASYNC_SBS_BIT       (1u << 26)
#define PEACH_WMI_PDEV_PARAM_TX_CHAIN_MASK      0x01u
#define PEACH_WMI_PDEV_PARAM_RX_CHAIN_MASK      0x02u
#define PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_2G  0x03u
#define PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_5G  0x04u
#define PEACH_WMI_PDEV_PARAM_DYNAMIC_BW         0x0au
#define PEACH_WMI_PDEV_PARAM_PMF_QOS            0x22u
#define PEACH_WMI_PDEV_PARAM_ARP_AC_OVERRIDE    0x23u
#define PEACH_WMI_PDEV_PARAM_MESH_MCAST_ENABLE  0x8fu
#define PEACH_WMI_TX_POWER_LIMIT_DEFAULT        (30u | (1u << 8))

/* WMI VDEV types & params */
#define PEACH_WMI_VDEV_TYPE_STA                 2u
#define PEACH_WMI_VDEV_SUBTYPE_NONE             0u
#define PEACH_WMI_BAND_COUNT                    2u
#define PEACH_WMI_VDEV_STATS_ID_INVALID         0xffu
#define PEACH_WMI_VDEV_START_WORDS              34u
#define PEACH_WMI_VDEV_START_PMF                (1u << 1)
#define PEACH_WMI_VDEV_START_LDPC_RX            (1u << 3)
#define PEACH_WMI_MBSSID_NON_MBSSID_AP          (1u << 0)
#define PEACH_WMI_MLO_LINK_ID_INVALID           0xfu
#define PEACH_WMI_VDEV_UP_WORDS                 9u
#define PEACH_WMI_VDEV_PARAM_NSS                0x22u
#define PEACH_WMI_VDEV_PARAM_TX_ENCAP_TYPE      0x30u
#define PEACH_WMI_VDEV_PARAM_RX_DECAP_TYPE      0x5bu
#define PEACH_WMI_TXRX_RAW                      0u
#define PEACH_WMI_TXRX_NATIVE_WIFI              1u
#define PEACH_WMI_TXRX_ETHERNET                 2u

/* WMI STA powersave */
#define PEACH_WMI_STA_PS_OFF                    0u
#define PEACH_WMI_STA_PS_ON                     1u
#define PEACH_WMI_STA_PS_PARAM_RX_WAKE_POLICY   0u
#define PEACH_WMI_STA_PS_PARAM_TX_WAKE_THRESH   1u
#define PEACH_WMI_STA_PS_PARAM_PSPOLL_COUNT     2u
#define PEACH_WMI_STA_PS_PARAM_INACTIVITY_TIME  3u
#define PEACH_WMI_STA_PS_RX_WAKE_WAKE           0u
#define PEACH_WMI_STA_PS_TX_WAKE_ALWAYS         1u
#define PEACH_WMI_STA_PS_PSPOLL_NO_MAX          0u

/* WMI modes & channel flags */
#define PEACH_WMI_MODE_11A                      0u
#define PEACH_WMI_MODE_11G                      1u
#define PEACH_WMI_MODE_11B                      2u
#define PEACH_WMI_MODE_11NA_HT20                4u
#define PEACH_WMI_MODE_11NG_HT20                5u
#define PEACH_WMI_MODE_11NA_HT40                6u
#define PEACH_WMI_MODE_11NG_HT40                7u
#define PEACH_WMI_MODE_11AC_VHT20               8u
#define PEACH_WMI_MODE_11AC_VHT40               9u
#define PEACH_WMI_MODE_11AC_VHT80               10u
#define PEACH_WMI_MODE_11AX_HE20                16u
#define PEACH_WMI_MODE_11AX_HE40                17u
#define PEACH_WMI_MODE_11AX_HE80                18u
#define PEACH_WMI_MODE_11AX_HE160               20u

#define PEACH_WMI_CHANNEL_WORDS                 6u
#define PEACH_WMI_CHAN_INFO_MODE_MASK           0x3fu
#define PEACH_WMI_CHAN_INFO_HT40_PLUS           (1u << 6)
#define PEACH_WMI_CHAN_INFO_PASSIVE             (1u << 7)
#define PEACH_WMI_CHAN_INFO_DFS                 (1u << 10)
#define PEACH_WMI_CHAN_INFO_ALLOW_HT            (1u << 11)
#define PEACH_WMI_CHAN_INFO_ALLOW_VHT           (1u << 12)
#define PEACH_WMI_CHAN_INFO_ALLOW_HE            (1u << 17)
#define PEACH_WMI_CHAN_LIST_APPEND              (1u << 0)
#define PEACH_WMI_CHAN_LIST_MAX                 58u

/* WMI regulatory rules */
#define PEACH_WMI_REG_EVENT_WORDS               14u
#define PEACH_WMI_REG_RULE_WORDS                3u
#define PEACH_WMI_REG_RULE_EXT_WORDS            4u
#define PEACH_WMI_REG_STATUS_PASS               0u
#define PEACH_WMI_REG_FLAG_DISABLED             (1u << 0)
#define PEACH_WMI_REG_FLAG_NO_IR                (1u << 1)
#define PEACH_WMI_REG_FLAG_RADAR                (1u << 3)
#define PEACH_WMI_REG_FLAG_NO_HT40              (1u << 4)
#define PEACH_WMI_REG_FLAG_NO_OFDM              (1u << 6)
#define PEACH_WMI_REG_FLAG_NO_80MHZ             (1u << 7)
#define PEACH_WMI_REG_FLAG_NO_160MHZ            (1u << 8)
#define PEACH_WMI_REG_FLAG_INDOOR_ONLY          (1u << 9)
#define PEACH_WMI_REG_FLAG_NO_20MHZ             (1u << 11)

/* WMI scan */
#define PEACH_WMI_START_SCAN_WORDS              42u
#define PEACH_WMI_STOP_SCAN_ONE                 0u
#define PEACH_WMI_SCAN_ID_PREFIX                0xA000u
#define PEACH_WMI_SCAN_REQUESTOR_ID             0xA001u
#define PEACH_WMI_SCAN_FLAG_PASSIVE             0x01u
#define PEACH_WMI_SCAN_FLAG_BCAST_PROBE_REQ     0x02u
#define PEACH_WMI_SCAN_FLAG_CCK_RATES           0x04u
#define PEACH_WMI_SCAN_FLAG_OFDM_RATES          0x08u
#define PEACH_WMI_SCAN_FLAG_CHAN_STAT_EV        0x10u
#define PEACH_WMI_SCAN_FLAG_FILTER_PROBE_REQ    0x20u
#define PEACH_WMI_SCAN_FLAG_EXT_PASSIVE         0x04u
#define PEACH_WMI_SCAN_EV_STARTED               (1u << 0)
#define PEACH_WMI_SCAN_EV_COMPLETED             (1u << 1)
#define PEACH_WMI_SCAN_EV_BSS_CHANNEL           (1u << 2)
#define PEACH_WMI_SCAN_EV_FOREIGN_CHANNEL       (1u << 3)
#define PEACH_WMI_SCAN_EV_DEQUEUED              (1u << 4)
#define PEACH_WMI_SCAN_EV_PREEMPTED             (1u << 5)
#define PEACH_WMI_SCAN_EV_START_FAILED          (1u << 6)
#define PEACH_WMI_SCAN_EV_FOREIGN_CHAN_EXIT     (1u << 8)
#define PEACH_WMI_SCAN_REASON_COMPLETED         0u
#define PEACH_WMI_SCAN_REASON_CANCELLED         1u
#define PEACH_WMI_SCAN_REASON_PREEMPTED         2u
#define PEACH_WMI_SCAN_REASON_TIMED_OUT         3u

/* WMI mgmt RX/TX */
#define PEACH_WMI_RX_STATUS_ERR_CRC             0x01u
#define PEACH_WMI_RX_STATUS_ERR_DECRYPT         0x08u
#define PEACH_WMI_RX_STATUS_ERR_MIC             0x10u
#define PEACH_WMI_RX_STATUS_ERR_KEY_CACHE_MISS  0x20u
#define PEACH_WMI_RX_STATUS_BAD                 (PEACH_WMI_RX_STATUS_ERR_CRC | \
                                                 PEACH_WMI_RX_STATUS_ERR_DECRYPT | \
                                                 PEACH_WMI_RX_STATUS_ERR_KEY_CACHE_MISS)
#define PEACH_WMI_NOISE_FLOOR_DBM               (-95)
#define PEACH_WMI_MGMT_TX_WORDS                 10u
#define PEACH_WMI_MGMT_TX_INLINE_MAX            64u

/* WMI peer, assoc, reorder, keys, roam, stats */
#define PEACH_WMI_PEER_CREATE_WORDS             7u
#define PEACH_WMI_PEER_TYPE_DEFAULT             0u
#define PEACH_WMI_PEER_PARAM_AUTHORIZE          3u
#define PEACH_WMI_PEER_PARAM_DEFAULT_ROUTING    19u
#define PEACH_WMI_PEER_ASSOC_WORDS              69u
#define PEACH_WMI_VHT_RATE_SET_WORDS            5u
#define PEACH_WMI_REORDER_QUEUE_SETUP_WORDS     9u
#define PEACH_WMI_PEER_FLAG_AUTH                0x00000001u
#define PEACH_WMI_PEER_FLAG_QOS                 0x00000002u
#define PEACH_WMI_PEER_FLAG_NEED_PTK_4WAY       0x00000004u
#define PEACH_WMI_PEER_FLAG_NEED_GTK_2WAY       0x00000010u
#define PEACH_WMI_PEER_FLAG_HE                  0x00000400u
#define PEACH_WMI_PEER_FLAG_HT                  0x00001000u
#define PEACH_WMI_PEER_FLAG_40MHZ               0x00002000u
#define PEACH_WMI_PEER_FLAG_STBC                0x00008000u
#define PEACH_WMI_PEER_FLAG_LDPC                0x00010000u
#define PEACH_WMI_PEER_FLAG_DYN_MIMO_PS         0x00020000u
#define PEACH_WMI_PEER_FLAG_STATIC_MIMO_PS      0x00040000u
#define PEACH_WMI_PEER_FLAG_SPATIAL_MUX         0x00200000u
#define PEACH_WMI_PEER_FLAG_VHT                 0x02000000u
#define PEACH_WMI_PEER_FLAG_80MHZ               0x04000000u
#define PEACH_WMI_PEER_FLAG_PMF                 0x08000000u
#define PEACH_WMI_PEER_FLAG_160MHZ              0x40000000u

#define PEACH_WMI_RC_DS                         0x01u
#define PEACH_WMI_RC_CW40                       0x02u
#define PEACH_WMI_RC_SGI                        0x04u
#define PEACH_WMI_RC_HT                         0x08u
#define PEACH_WMI_RC_TX_STBC                    0x20u
#define PEACH_WMI_RC_RX_STBC_SHIFT              6u
#define PEACH_WMI_RC_TS                         0x200u
#define PEACH_WMI_RATE_CCK                      0x80u

#define PEACH_WMI_INSTALL_KEY_WORDS             25u
#define PEACH_WMI_KEY_PAIRWISE                  0u
#define PEACH_WMI_KEY_GROUP                     1u
#define PEACH_WMI_CIPHER_NONE                   0u
#define PEACH_WMI_CIPHER_TKIP                   2u
#define PEACH_WMI_CIPHER_CCMP                   4u
#define PEACH_WMI_CIPHER_CMAC                   7u
#define PEACH_WMI_TKIP_MIC_BYTES                8u

#define PEACH_WMI_ROAM_REASON_MASK              0x0fu
#define PEACH_WMI_ROAM_REASON_BEACON_MISS       2u

#define PEACH_WMI_STATS_PDEV                    (1u << 2)
#define PEACH_WMI_STATS_VDEV                    (1u << 3)
#define PEACH_WMI_STATS_EVENT_WORDS             11u
#define PEACH_WMI_PDEV_STATS_WORDS              44u
#define PEACH_WMI_VDEV_STATS_WORDS              41u

/* ---- Datapath (DP) / SRNG / REO / BA register offsets & constants --------------------------------- */

#define PEACH_DP_TCL1_R0                        (PEACH_UNIT_TCL + 0x918u)
#define PEACH_DP_TCL1_R2                        (PEACH_UNIT_TCL + 0x2000u)
#define PEACH_DP_WBM2SW0_R0                     (PEACH_UNIT_WBM + 0xe08u)
#define PEACH_DP_WBM2SW0_R2                     (PEACH_UNIT_WBM + 0x30c8u)
#define PEACH_DP_WBM2SW_R0_STRIDE               0x78u
#define PEACH_DP_WBM2SW_R2_STRIDE               8u
#define PEACH_DP_REO2SW1_R0                     (PEACH_UNIT_REO + 0x500u)
#define PEACH_DP_REO2SW1_R2                     (PEACH_UNIT_REO + 0x3048u)
#define PEACH_DP_REO2SW0_R0                     (PEACH_UNIT_REO + 0x8c0u)
#define PEACH_DP_REO2SW0_R2                     (PEACH_UNIT_REO + 0x3088u)
#define PEACH_DP_IDLE_LINK_R0                   (PEACH_UNIT_WBM + 0xd3cu)
#define PEACH_DP_IDLE_LINK_R2                   (PEACH_UNIT_WBM + 0x30b8u)

#define PEACH_DP_RING_ID_REO2SW0                0u
#define PEACH_DP_RING_ID_REO2SW1                1u
#define PEACH_DP_RING_ID_WBM2SW0                128u

#define PEACH_DP_TCL_ENTRIES                    512u
#define PEACH_DP_TX_COMP_ENTRIES                1024u
#define PEACH_DP_REO_ENTRIES                    2048u
#define PEACH_DP_REO_EXC_ENTRIES                128u
#define PEACH_DP_REL_ENTRIES                    16384u
#define PEACH_DP_IDLE_ENTRIES                   32768u
#define PEACH_DP_TCL_ENTRY_WORDS                8u
#define PEACH_DP_WBM_ENTRY_WORDS                8u
#define PEACH_DP_REO_ENTRY_WORDS                8u
#define PEACH_DP_IDLE_ENTRY_WORDS               2u
#define PEACH_DP_TX_BUFS                        1023u
#define PEACH_DP_TX_BUF_BYTES                   2048u
#define PEACH_DP_RX_BUDGET                      64u
#define PEACH_DP_LINK_DESC_BYTES                128u
#define PEACH_DP_LINK_MSDU_AT                   32u
#define PEACH_DP_LINK_MSDU_BYTES                16u
#define PEACH_DP_MSDUS_PER_LINK                 6u

#define PEACH_DP_RBM_IDLE_DESC                  1u
#define PEACH_DP_RBM_FW                         4u
#define PEACH_DP_RBM_SW0                        5u
#define PEACH_DP_RBM_SW1                        6u

#define PEACH_DP_REO_GEN_ENABLE                 (PEACH_UNIT_REO + 0x000u)
#define PEACH_DP_REO_DEST_IX2                   (PEACH_UNIT_REO + 0x00cu)
#define PEACH_DP_REO_DEST_IX3                   (PEACH_UNIT_REO + 0x010u)
#define PEACH_DP_REO_SW_COOKIE_CFG1             (PEACH_UNIT_REO + 0x070u)
#define PEACH_DP_REO_AGING_IX0                  (PEACH_UNIT_REO + 0xb2cu)
#define PEACH_DP_REO_MISC_CTRL                  (PEACH_UNIT_REO + 0xba0u)
#define PEACH_DP_WBM_COOKIE_CONVERT             (PEACH_UNIT_WBM + 0x094u)
#define PEACH_DP_REO_GEN_AGING_LIST             (1u << 2)
#define PEACH_DP_REO_GEN_AGING_FLUSH            (1u << 3)
#define PEACH_DP_REO_MISC_FRAG_MASK             (0xfu << 17)
#define PEACH_DP_REO_MISC_BAR_MASK              (0xfu << 21)
#define PEACH_DP_REO_AGING_BE_US                (100u * 1000u)
#define PEACH_DP_REO_AGING_VO_US                (40u * 1000u)
#define PEACH_DP_REO_HASH_ALL_SW1               0x11111111u
#define PEACH_DP_RX_HASH_ENABLE                 1u
#define PEACH_DP_REO_DEST_RING_1                1u

#define PEACH_DP_TCL_BANK_CONFIG                0x00a4408cu
#define PEACH_DP_BANK_ENCAP_ETH                 (2u << 1)
#define PEACH_DP_BANK_INDEX_LOOKUP              (1u << 9)
#define PEACH_DP_BANK_ADDR_Y                    (1u << 11)
#define PEACH_DP_BANK_VDEV_CHECK                (1u << 14)
#define PEACH_DP_BANK_STATION                   (PEACH_DP_BANK_ENCAP_ETH | \
                                                 PEACH_DP_BANK_INDEX_LOOKUP)

#define PEACH_DP_TCL_BANK_SHIFT                 2u
#define PEACH_DP_TCL_CMD_NUM_SHIFT              16u
#define PEACH_DP_TCL_VDEV_SHIFT                 24u
#define PEACH_DP_TCL_TID_SHIFT                  4u
#define PEACH_DP_TCL_PMAC_SHIFT                 9u
#define PEACH_DP_TCL_TID_OVERWRITE              (1u << 0)
#define PEACH_DP_TCL_TO_FW                      (1u << 21)
#define PEACH_DP_TCL_CACHE_SET_SHIFT            20u
#define PEACH_DP_TCL_META_VDEV_TYPE             1u
#define PEACH_DP_TCL_META_VDEV_SHIFT            2u
#define PEACH_DP_TCL_META_PDEV_SHIFT            10u

#define PEACH_DP_REL_SRC_MASK                   0x7u
#define PEACH_DP_REL_SRC_TQM                    0u
#define PEACH_DP_REL_SRC_RXDMA                  1u
#define PEACH_DP_REL_SRC_REO                    2u
#define PEACH_DP_REL_SRC_FW                     3u
#define PEACH_DP_TQM_REASON_SHIFT               13u
#define PEACH_DP_TQM_REASON_MASK                0xfu
#define PEACH_DP_REL_RXDMA_PUSH_SHIFT           17u
#define PEACH_DP_REL_RXDMA_ERR_SHIFT            19u
#define PEACH_DP_REL_REO_PUSH_SHIFT             24u
#define PEACH_DP_REL_REO_ERR_SHIFT              26u
#define PEACH_DP_REL_PUSH_ERR                   0u
#define PEACH_DP_REL_PUSH_ROUTE                 1u
#define PEACH_DP_REO_ERR_QUEUE_ADDR_ZERO        0u
#define PEACH_DP_RXDMA_ERR_UNENCRYPTED          5u
#define PEACH_DP_RXDMA_ERR_DECRYPT              8u
#define PEACH_DP_RXDMA_ERR_UNAUTH_WDS           17u

#define PEACH_DP_MSDU_FIRST                     (1u << 0)
#define PEACH_DP_MSDU_LAST                      (1u << 1)
#define PEACH_DP_MSDU_CONTINUATION              (1u << 2)
#define PEACH_DP_MSDU_LEN_SHIFT                 3u
#define PEACH_DP_MSDU_LEN_MASK                  0x3fffu
#define PEACH_DP_REO_BUF_TYPE_LINK_DESC         (1u << 0)
#define PEACH_DP_REO_PUSH_SHIFT                 1u
#define PEACH_DP_REO_ERR_SHIFT                  3u

/* QCC2072 / WCN7861 RX descriptor offsets & bits */
#define PEACH_RX_DESC_BYTES                     392u
#define PEACH_RX_DESC_MSDU_END_TAG              0u
#define PEACH_RX_DESC_INFO5                     46u
#define PEACH_RX_DESC_INFO10                    76u
#define PEACH_RX_DESC_INFO11                    80u
#define PEACH_RX_DESC_INFO13                    124u
#define PEACH_RX_DESC_INFO14                    128u
#define PEACH_RX_DESC_MPDU_START_TAG            140u
#define PEACH_RX_DESC_MPDU_INFO2                148u
#define PEACH_RX_DESC_PEER_ID                   186u
#define PEACH_RX_DESC_PKT_HDR                   264u
#define PEACH_RX_DESC_L3_PAD_SHIFT              10u
#define PEACH_RX_DESC_L3_PAD_MASK               0x3u
#define PEACH_RX_DESC_FIRST_MSDU                (1u << 12)
#define PEACH_RX_DESC_LAST_MSDU                 (1u << 13)
#define PEACH_RX_DESC_MSDU_LEN_MASK             0x3fffu
#define PEACH_RX_DESC_DECAP_SHIFT               8u
#define PEACH_RX_DESC_DECAP_MASK                0x3u
#define PEACH_RX_DESC_MCBC                      (1u << 2)
#define PEACH_RX_DESC_NULL_DATA                 (1u << 7)
#define PEACH_RX_DESC_ERRORS                    ((1u << 31) | (1u << 29) | (1u << 28) | \
                                                 (1u << 27) | (1u << 17) | (1u << 16) | (1u << 12))
#define PEACH_RX_DESC_MSDU_DONE                 (1u << 31)
#define PEACH_RX_DESC_TID_SHIFT                 15u
#define PEACH_RX_DESC_TID_MASK                  0xfu
#define PEACH_RX_DECAP_RAW                      0u
#define PEACH_RX_DECAP_NATIVE_WIFI              1u
#define PEACH_RX_DECAP_ETHERNET                 2u
#define PEACH_RX_DECAP_8023                     3u

/* REO queue descriptor & ReoPool */
#define PEACH_STA_TIDS                          17u
#define PEACH_STA_NONQOS_TID                    16u
#define PEACH_REO_QUEUE_ALIGN                   128u
#define PEACH_REO_QUEUE_WORDS                   32u
#define PEACH_REO_QUEUE_EXT_WORDS               32u
#define PEACH_REO_QUEUE_EXT_COUNT               3u
#define PEACH_REO_QUEUE_QOS_BYTES               512u
#define PEACH_REO_QUEUE_NONQOS_BYTES            128u
#define PEACH_REO_POOL_STEP                     512u
#define PEACH_REO_POOL_BYTES                    (2u * 1024u * 1024u)
#define PEACH_REO_DESC_OWNER_REO                4u
#define PEACH_REO_DESC_TYPE_QUEUE               8u
#define PEACH_REO_DESC_TYPE_QUEUE_EXT           9u
#define PEACH_REO_QUEUE_MAGIC0                  0xddbeefu
#define PEACH_REO_QUEUE_MAGIC1                  0xadbeefu
#define PEACH_REO_QUEUE_MAGIC2                  0xbdbeefu
#define PEACH_REO_QUEUE_MAGIC3                  0xcdbeefu
#define PEACH_REO_QUEUE_VLD                     (1u << 0)
#define PEACH_REO_QUEUE_LINK_CNT_SHIFT          1u
#define PEACH_REO_QUEUE_AC_SHIFT                5u
#define PEACH_REO_QUEUE_RETRY                   (1u << 8)
#define PEACH_REO_QUEUE_BA_WIN_SHIFT            11u
#define PEACH_REO_QUEUE_BA_WIN_MASK             0x3ffu
#define PEACH_REO_QUEUE_PN_CHECK                (1u << 21)
#define PEACH_REO_QUEUE_PN_SIZE_SHIFT           25u
#define PEACH_REO_QUEUE_IGNORE_AMPDU            (1u << 27)
#define PEACH_REO_QUEUE_SSN_SHIFT               1u
#define PEACH_REO_QUEUE_SSN_MASK                0xfffu

/* ---- 802.11 / BA / Ethernet constants ------------------------------------------------------------- */

#define PEACH_ETHERTYPE_EAPOL                   0x888eu
#define PEACH_DOT11_HDR_BYTES                   24u
#define PEACH_DOT11_BEACON_FIXED_BYTES          12u
#define PEACH_DOT11_FC_TYPE_MASK                0x0cu
#define PEACH_DOT11_FC_SUBTYPE_MASK             0xf0u
#define PEACH_DOT11_FC_TYPE_MGMT                0x00u
#define PEACH_DOT11_SUBTYPE_ASSOC_REQ           0x00u
#define PEACH_DOT11_SUBTYPE_ASSOC_RESP          0x10u
#define PEACH_DOT11_SUBTYPE_PROBE_RESP          0x50u
#define PEACH_DOT11_SUBTYPE_BEACON              0x80u
#define PEACH_DOT11_SUBTYPE_DISASSOC            0xa0u
#define PEACH_DOT11_SUBTYPE_AUTH                0xb0u
#define PEACH_DOT11_SUBTYPE_DEAUTH              0xc0u
#define PEACH_DOT11_SUBTYPE_ACTION              0xd0u

#define PEACH_DOT11_CAP_ESS                     0x0001u
#define PEACH_DOT11_CAP_PRIVACY                 0x0010u
#define PEACH_DOT11_CAP_SHORT_PREAMBLE          0x0020u
#define PEACH_DOT11_CAP_SPECTRUM_MGMT           0x0100u
#define PEACH_DOT11_CAP_QOS                     0x0200u
#define PEACH_DOT11_CAP_SHORT_SLOT              0x0400u

#define PEACH_DOT11_IE_SSID                     0u
#define PEACH_DOT11_IE_RATES                    1u
#define PEACH_DOT11_IE_DS_PARAMS                3u
#define PEACH_DOT11_IE_TIM                      5u
#define PEACH_DOT11_IE_POWER_CAP                33u
#define PEACH_DOT11_IE_SUPPORTED_CHANS          36u
#define PEACH_DOT11_IE_HT_CAP                   45u
#define PEACH_DOT11_IE_RSN                      48u
#define PEACH_DOT11_IE_EXT_RATES                50u
#define PEACH_DOT11_IE_HT_OP                    61u
#define PEACH_DOT11_IE_VHT_CAP                  191u
#define PEACH_DOT11_IE_VHT_OP                   192u
#define PEACH_DOT11_IE_VENDOR                   221u

#define PEACH_RSN_OUI                           0x000facu
#define PEACH_RSN_CIPHER_TKIP                   2u
#define PEACH_RSN_CIPHER_CCMP                   4u
#define PEACH_RSN_AKM_PSK                       2u
#define PEACH_RSN_AKM_PSK_SHA256                6u
#define PEACH_RSN_AKM_SAE                       8u
#define PEACH_RSN_CAP_MFP_REQUIRED              (1u << 6)
#define PEACH_RSN_CAP_MFP_CAPABLE               (1u << 7)

#define PEACH_BA_CATEGORY                       3u
#define PEACH_BA_ACTION_ADDBA_REQ               0u
#define PEACH_BA_ACTION_ADDBA_RESP              1u
#define PEACH_BA_ACTION_DELBA                   2u
#define PEACH_BA_WINDOW_HT                      64u

/* ---- Section 4.1: Hardware I/O Abstraction -------------------------------------------------------- */

struct peach_io {
	uint32_t (*chip_rd32)(void *ctx, uint32_t off);
	void     (*chip_wr32)(void *ctx, uint32_t off, uint32_t val);
	bool     (*dma_alloc)(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va);
	bool     (*dma_alloc_nc)(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va);
	void     (*dma_clean)(void *ctx, const void *va, size_t len);
	void     (*dma_inval)(void *ctx, void *va, size_t len);
	uint64_t (*now_us)(void *ctx);
	void     (*sleep_ms)(void *ctx, uint32_t ms);
	void     *ctx;
};

/* ---- Section 4.2: CE / HTC / HTT structs & API ---------------------------------------------------- */

struct peach_srng {
	uint8_t           *va;
	uint32_t           iova;
	uint32_t           entries;
	uint32_t           words;       /* 32-bit words per descriptor */
	uint32_t           r0;          /* chip R0 register base */
	uint32_t           r2;          /* chip R2 register base (HP at +0, TP at +4) */
	uint32_t           ring_id;
	volatile uint32_t *theirs;      /* host-memory shadow pointer (NC) */
	uint32_t           theirs_iova;
	uint32_t           ours;        /* host index in descriptors (0..entries-1) */
	bool               is_cached;   /* true for scattered rings (rel3/idle) needing dma_clean/inval */
};

struct peach_htt_rx {
	/* 6 HTT rings (all HP/TP in NC memory) */
	uint8_t           *refill_va;
	uint32_t           refill_iova;
	volatile uint32_t *refill_hp;   /* host writes */
	volatile uint32_t *refill_tp;   /* fw writes */
	uint32_t           refill_hp_iova, refill_tp_iova;
	uint32_t           refill_ours;

	uint8_t           *mac_va[2];
	uint32_t           mac_iova[2];
	volatile uint32_t *mac_hp[2], *mac_tp[2];
	uint32_t           mac_hp_iova[2], mac_tp_iova[2];

	uint8_t           *err_va;
	uint32_t           err_iova;
	volatile uint32_t *err_hp, *err_tp;
	uint32_t           err_hp_iova, err_tp_iova;

	uint8_t           *mon_va[2];
	uint32_t           mon_iova[2];
	volatile uint32_t *mon_hp[2], *mon_tp[2];
	uint32_t           mon_hp_iova[2], mon_tp_iova[2];

	/* 8192 x 2048B RX buffer pool (1 scattered alloc) */
	uint8_t           *buf_pool_va;
	uint32_t           buf_pool_iova;
	uint32_t           buf_count;   /* 8192 */
	uint32_t           buf_bytes;   /* 2048 */
	uint8_t           *mon_buf_va;
	uint32_t           mon_buf_iova;

	bool               ready;
	uint32_t           rbm;         /* PEACH_DP_RBM_SW1 (6) */
	uint32_t           version_major;
	uint32_t           version_minor;

	/* Internal ring bookkeeping (never placed on stack) */
	bool               version_seen;
	bool               ring_announced[6];
	uint32_t           err_ours;
	uint32_t           mon_ours[2];
	uint16_t           refill_slot[PEACH_HTT_RX_REFILL_ENTRIES];
	uint16_t           mon_slot_buf[2][PEACH_HTT_RX_MON_STATUS_ENTRIES];
	uint32_t           refill_posted;
	uint32_t           refill_taken;
	uint32_t           status_recycled;
	uint32_t           errors_seen;
};

struct peach_peer_map_ev {
	bool     mapped;       /* true=map, false=unmap */
	bool     is_v3;        /* true=HTT_T2H_PEER_MAP3 (w3[15:0]=hw_peer_id, w3[19:16]=cache_set) */
	uint8_t  vdev_id;
	uint8_t  cache_set;
	uint16_t peer_id;
	uint16_t ast_hash;
	uint16_t hw_peer_id;
	uint8_t  mac[6];
};

typedef void (*peach_htc_rx_cb)(void *cb_ctx, uint8_t ep, const uint8_t *payload, uint32_t len);
typedef void (*peach_htt_peer_cb)(void *cb_ctx, const struct peach_peer_map_ev *ev);

struct peach_ce_buf {
	uint8_t *va;
	uint32_t iova;
	uint32_t bytes;
	uint32_t length;
	bool     busy;
};

struct peach_ce_pipe {
	uint8_t             pipe;
	bool                has_src;
	bool                has_dst;
	struct peach_srng   src;
	struct peach_srng   dst;
	struct peach_srng   status;
	uint32_t            src_taken;
	uint32_t            dst_taken;
	struct peach_ce_buf rx[PEACH_CE_RX_BUFS_MAX];
	uint32_t            rx_count;
	uint8_t             rx_slot[PEACH_CE_RX_BUFS_MAX + PEACH_CE_DST_KEEP_FREE];
	uint8_t             tx_slot[PEACH_CE_TX_SLOTS_MAX];
};

struct peach_htc_ep {
	uint16_t service;
	uint8_t  id;
	uint8_t  ul_pipe;
	uint8_t  dl_pipe;
	bool     used;
	bool     credit_flow;
	int32_t  credits;
	uint32_t max_msg;
	uint8_t  seq;
	uint32_t sent;
	uint32_t received;
};

struct peach_ce_htc {
	struct peach_io     io;
	struct peach_ce_pipe pipes[PEACH_CE_HOST_PIPE_COUNT];
	struct peach_ce_buf tx[PEACH_CE_TX_BUFS];
	uint8_t            *nc_slab_va;
	uint32_t            nc_slab_iova;
	uint8_t            *buf_pool_va;
	uint32_t            buf_pool_iova;
	bool                ce_ready;

	/* HTC state */
	struct peach_htc_ep ep[PEACH_HTC_ENDPOINTS];
	int                 wmi_ep;
	int                 htt_ep;
	uint32_t            credits;
	uint32_t            credit_size;
	uint32_t            max_endpoints;
	uint32_t            htc_version;
	uint32_t            htc_bundle;
	bool                htc_ready;
	bool                setup_sent;

	/* Connected HTT RX state & fallback callbacks (for credit-wait pumping) */
	struct peach_htt_rx *htt_rx;
	peach_htc_rx_cb     default_wmi_cb;
	void               *default_wmi_ctx;
	peach_htt_peer_cb   default_peer_cb;
	void               *default_peer_ctx;

	/* Diagnostics / counters */
	uint32_t            ce_sent;
	uint32_t            ce_received;
	uint32_t            ce_completions;
	uint32_t            ce_posted;
	uint32_t            ce_dropped;
	uint32_t            htc_rx;
	uint32_t            htc_tx;
	uint32_t            htc_trailers;
	uint32_t            htc_credit_reports;
	uint32_t            htc_credits_given;
	uint32_t            htc_bad;
};

bool     peach_ce_init(struct peach_ce_htc *c, const struct peach_io *io);
void     peach_ce_stop(struct peach_ce_htc *c);
bool     peach_htc_connect_all(struct peach_ce_htc *c);
bool     peach_htc_send_setup_complete(struct peach_ce_htc *c);
bool     peach_htc_send(struct peach_ce_htc *c, uint8_t ep, const void *data, uint32_t len, uint32_t timeout_ms);
uint32_t peach_htc_poll(struct peach_ce_htc *c, peach_htc_rx_cb on_wmi, peach_htt_peer_cb on_peer, void *cb_ctx);

bool     peach_htt_init_rings(struct peach_ce_htc *c, struct peach_htt_rx *rx, uint32_t rbm);
bool     peach_htt_setup_rx_selection(struct peach_ce_htc *c, uint32_t buf_size);
bool     peach_htt_refill_post(struct peach_ce_htc *c, struct peach_htt_rx *rx, uint32_t cookie);
void     peach_htt_turn(struct peach_htt_rx *rx);
uint8_t *peach_htt_rx_buf_va(const struct peach_htt_rx *rx, uint32_t cookie, uint32_t *iova_out);

/* ---- Section 4.3: WMI Control Plane structs & API ------------------------------------------------- */

struct peach_reg_rule {
	uint16_t start_freq;
	uint16_t end_freq;
	uint16_t max_bw;
	uint8_t  max_power_dbm;
	uint8_t  ant_gain;
	uint32_t flags;
};

struct peach_reg_domain {
	bool     valid;
	char     country[3];
	uint32_t status;
	uint32_t phy_bitmap;
	uint32_t n_2g;
	uint32_t n_5g;
	struct peach_reg_rule r_2g[16];
	struct peach_reg_rule r_5g[16];
};

struct peach_wmi_channel {
	uint32_t freq;
	uint32_t center_freq1;
	uint32_t center_freq2;
	uint32_t mode;          /* PEACH_WMI_MODE_* */
	bool     passive;
	bool     dfs;
	bool     allow_ht;
	bool     allow_vht;
	bool     allow_he;
	bool     ht40_plus;
	uint8_t  max_power_dbm;
	uint8_t  reg_power_dbm;
	uint8_t  ant_gain;
};

struct peach_mgmt_rx_ev {
	uint32_t freq;
	int32_t  rssi_dbm;
	uint32_t status;
	const uint8_t *frame;
	uint32_t frame_len;
};

struct peach_wmi_peer_assoc {
	uint32_t vdev_id;
	uint8_t  bssid[6];
	uint16_t aid;
	uint16_t cap_info;
	uint16_t listen_interval;
	uint32_t peer_flags;
	uint32_t peer_flags_ext;
	uint32_t phymode;
	uint32_t rate_caps;
	uint32_t nss;
	uint32_t ht_caps;
	uint32_t max_mpdu;
	uint32_t mpdu_density;
	uint32_t vht_caps;
	uint16_t rx_mcs_set;
	uint16_t tx_mcs_set;
	uint32_t rx_max_rate;
	uint32_t tx_max_rate;
	uint8_t  legacy_rates[16];
	uint32_t legacy_rate_count;
	uint8_t  ht_rates[16];
	uint32_t ht_rate_count;
	bool     new_assoc;
};

struct peach_wmi_key_cfg {
	uint32_t vdev_id;
	uint8_t  peer_mac[6];
	uint32_t key_idx;
	bool     pairwise;
	uint32_t cipher;        /* PEACH_WMI_CIPHER_NONE/TKIP/CCMP */
	const uint8_t *key;
	uint32_t key_len;       /* 16 for CCMP, 32 for TKIP (16 enc + 8 tx_mic + 8 rx_mic) */
	uint64_t rsc;
};

struct peach_wmi_stats_snap {
	bool     valid;
	int32_t  beacon_snr;
	int32_t  data_snr;
	int32_t  noise_floor;
	int32_t  rssi_dbm;
	uint32_t last_tx_rate;
	uint32_t rx_frames;
	uint32_t tx_frames;
};

struct peach_wmi_cbs {
	void (*on_mgmt_rx)(void *ctx, const struct peach_mgmt_rx_ev *ev);
	void (*on_scan_ev)(void *ctx, uint32_t ev_type, uint32_t reason, uint32_t scan_id);
	void (*on_vdev_start_resp)(void *ctx, uint32_t vdev_id, uint32_t status);
	void (*on_vdev_stopped)(void *ctx, uint32_t vdev_id);
	void (*on_peer_assoc_conf)(void *ctx, uint32_t vdev_id, const uint8_t mac[6]);
	void (*on_peer_delete_resp)(void *ctx, uint32_t vdev_id, const uint8_t mac[6]);
	void (*on_install_key_comp)(void *ctx, uint32_t vdev_id, uint32_t status);
	void (*on_mgmt_tx_comp)(void *ctx, uint32_t desc_id, uint32_t status);
	void (*on_kickout)(void *ctx, const uint8_t mac[6]);
	void (*on_roam)(void *ctx, uint32_t vdev_id, uint32_t reason);
	void (*on_vdev_stats)(void *ctx, const struct peach_wmi_stats_snap *st);
	void *ctx;
};

struct peach_wmi_mem_req {
	uint32_t req_id;
	uint32_t unit_size;
	uint32_t num_unit_info;
	uint32_t num_units;
};

struct peach_wmi_mem_chunk {
	uint32_t req_id;
	uint64_t iova;
	uint32_t size;
	void    *va;
};

struct peach_wmi {
	struct peach_ce_htc       *ce;
	struct peach_io            io;
	struct peach_wmi_cbs       cbs;
	struct peach_reg_domain    reg;

	/* Service ready / ready state */
	bool                       svc_ready_seen;
	bool                       svc_ready_ext_seen;
	bool                       svc_ready_ext2_seen;
	bool                       svc_avail_seen;
	bool                       ready_seen;
	uint32_t                   ready_status;
	bool                       hw_mode_resp_seen;
	uint32_t                   hw_mode_status;

	uint32_t                   fw_build;
	uint32_t                   fw_abi_vers[6];
	uint32_t                   host_abi_vers[6];
	bool                       have_fw_abi;
	uint32_t                   rf_chains;
	uint32_t                   chain_mask;
	uint32_t                   ht_caps;
	uint32_t                   vht_caps;
	uint32_t                   board_id;
	bool                       he_supported;
	bool                       db2dbm;
	bool                       svc_new_htt_msg_fmt;     /* WMI service 162 */
	bool                       svc_peer_unmap_conf;     /* WMI service 163 */
	bool                       svc_290;                 /* WMI service 290 (ext2) */
	bool                       peer_unmap_conf_enabled; /* flag1 bit 20 sent in WMI_INIT */
	bool                       ext_config_seen;
	uint32_t                   default_conc_scan_bits;
	uint32_t                   default_fw_config_bits;
	uint32_t                   last_init_len;
	uint32_t                   last_init_flag1;
	uint32_t                   last_init_flags2;

	bool                       have_mac;
	uint8_t                    mac[6];
	bool                       have_extra_mac;
	uint8_t                    extra_mac[6];

	/* Optional host memory requests satisfied during WMI_INIT */
	struct peach_wmi_mem_req   mem_reqs[PEACH_WMI_MAX_MEM_REQS];
	uint32_t                   mem_req_count;
	struct peach_wmi_mem_chunk mem_chunks[PEACH_WMI_MAX_MEM_REQS];
	uint32_t                   mem_chunk_count;

	/* Counters & cached stats */
	uint32_t                   tx_cmds;
	uint32_t                   rx_events;
	uint32_t                   reg_events;
	uint32_t                   mgmt_rx_dropped;
	int32_t                    last_noise_floor;

	/* Stage 5 bringup & event diagnostics */
	uint8_t                    bringup_step;
	uint32_t                   last_evt_id;
	uint32_t                   scan_ev_logged;
	uint32_t                   scan_ev_bad_logged;
	uint32_t                   unknown_evt_logged;

	/* Scratch command encoding buffer (never placed on kernel stack!) */
	uint8_t                    tx_buf[PEACH_CE_WMI_BUF_BYTES];
};

bool peach_wmi_init(struct peach_wmi *w, struct peach_ce_htc *ce, const struct peach_io *io,
                    const struct peach_wmi_cbs *cbs);
bool peach_wmi_bringup_ready(struct peach_wmi *w, uint32_t timeout_ms);
void peach_wmi_rx_event(struct peach_wmi *w, const uint8_t *payload, uint32_t len);

/* Post-READY radio setup */
bool peach_wmi_set_hw_mode_dbs(struct peach_wmi *w, uint32_t timeout_ms);
bool peach_wmi_set_mac_config(struct peach_wmi *w);
bool peach_wmi_set_pdev_params(struct peach_wmi *w);
bool peach_wmi_send_scan_chan_list(struct peach_wmi *w, const struct peach_wmi_channel *chans, uint32_t count);

/* VDEV, Scan, Peer, Mgmt TX, Keys, Reorder, Stats */
bool peach_wmi_vdev_create(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6]);
bool peach_wmi_vdev_delete(struct peach_wmi *w, uint32_t vdev_id);
bool peach_wmi_vdev_set_param(struct peach_wmi *w, uint32_t vdev_id, uint32_t param, uint32_t val);
bool peach_wmi_sta_ps_param(struct peach_wmi *w, uint32_t vdev_id, uint32_t param, uint32_t val);
bool peach_wmi_sta_ps_mode(struct peach_wmi *w, uint32_t vdev_id, uint32_t mode);
bool peach_wmi_vdev_start(struct peach_wmi *w, uint32_t vdev_id, const struct peach_wmi_channel *ch,
                          uint32_t beacon_int, uint32_t dtim_period, bool ldpc_rx);
bool peach_wmi_vdev_up(struct peach_wmi *w, uint32_t vdev_id, uint32_t aid, const uint8_t bssid[6]);
bool peach_wmi_vdev_down(struct peach_wmi *w, uint32_t vdev_id);
bool peach_wmi_vdev_stop(struct peach_wmi *w, uint32_t vdev_id);

bool peach_wmi_start_scan(struct peach_wmi *w, uint32_t vdev_id, uint32_t scan_id,
                          const uint16_t *freqs, uint32_t freq_count,
                          const uint8_t *ssid, uint8_t ssid_len,
                          bool passive, uint32_t dwell_ms, bool associated);
bool peach_wmi_stop_scan(struct peach_wmi *w, uint32_t vdev_id, uint32_t scan_id);

bool peach_wmi_peer_create(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6]);
bool peach_wmi_peer_delete(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6]);
bool peach_wmi_peer_unmap_response(struct peach_wmi *w, uint32_t peer_id);
bool peach_wmi_peer_set_param(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6],
                              uint32_t param, uint32_t val);
bool peach_wmi_peer_assoc(struct peach_wmi *w, const struct peach_wmi_peer_assoc *p);
bool peach_wmi_peer_reorder_queue_setup(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6],
                                        uint32_t tid, uint64_t qdesc_iova, uint32_t qnum,
                                        bool ba_valid, uint32_t ba_win);
bool peach_wmi_install_key(struct peach_wmi *w, const struct peach_wmi_key_cfg *cfg);
bool peach_wmi_mgmt_tx(struct peach_wmi *w, uint32_t vdev_id, uint32_t desc_id, uint32_t freq,
                       uint64_t frame_iova, const uint8_t *frame, uint32_t frame_len);
bool peach_wmi_request_stats(struct peach_wmi *w, uint32_t stats_mask, uint32_t vdev_id);

#endif /* _HAKIOS_BOARD_PEACH_HW_H */
