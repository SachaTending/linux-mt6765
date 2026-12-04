// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MT6765 CONSYS Wi-Fi AXI firmware loader.
 *
 * Register sequence and packet layouts are taken from the vendor gen4m
 * driver in mtk_connectivity_module/:
 *   cmm_asic_connac.c  PDMA setup, FWDL ring addresses, packet headers
 *   hal_pdma.c         ring registers, completion polling
 *   fw_dl.c            tailer parse, EMI regions, DOWNLOAD_CONFIG / WIFI_START
 *   connac.c           bus mapping and ready bits
 *
 * Firmware is first requested with request_firmware() from
 * mediatek/consys/; if that fails, the .incbin fallback linked into the
 * kernel is used.  All firmware completion is currently polled so no IRQ is
 * needed.  Once the firmware is ready the station interface is registered
 * either through a minimal cfg80211 stub or through mac80211 when
 * CONFIG_WFWDL_SOFTMAC is enabled.  Normal firmware commands
 * use the CONNAC command ring (physical TX ring 15); CMD_RESULT/scanner events
 * use RX event ring 1 and beacon/probe-response frames use RX data ring 0.
 * This gives a working scan path.  Station association is host-driven on
 * CONNAC1x: authentication/association MSDUs are composed here and sent on
 * TX DATA ring 0, while firmware commands set up BSS/STA/key state.
 * Console output uses pr_crit because bootargs contain quiet loglevel=3.
 */

#include <linux/module.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/ieee80211.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/rtnetlink.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <net/cfg80211.h>
#if 0 /* fullmac driver: softmac disabled */
#include <net/mac80211.h>
#endif

/* WPDMA (chip 0x50000000 -> bus 0x4000, mapped at wifi CSR +0x4000). */
#define WPDMA_INT_STA		0x4200
#define WPDMA_INT_MSK		0x4204
#define WPDMA_GLO_CFG		0x4208
#define WPDMA_RST_PTR		0x420C
#define WPDMA_APSRC_ACK		0x4160
#define WPDMA_SLP_PROT		0x4154
#define MCU2HOST_SW_INT_STA	0x41F0
#define MCU2HOST_SW_INT_ENA	0x41F4
#define WPDMA_PAUSE_TX_Q	0x4224
#define WPDMA_PAUSE_RX_TH10	0x4260
#define WPDMA_PAUSE_RX_TH32	0x4264
#define CONN_DUMMY_CR		0x40A8

/* CONN_HIF DMASHDL (chip 0x5000A000 -> bus 0x6000). */
#define DMASHDL_BASE		0x6000
#define DMASHDL_PKT_MAX_SIZE	(DMASHDL_BASE + 0x1C)
#define DMASHDL_REFILL_CTRL	(DMASHDL_BASE + 0x10)
#define DMASHDL_GROUP0_CTRL	(DMASHDL_BASE + 0x20)
#define DMASHDL_GROUP1_CTRL	(DMASHDL_BASE + 0x24)
#define DMASHDL_Q_MAP0		(DMASHDL_BASE + 0xD0)

/* CONN_HIF_ON (chip 0x000E0000 -> bus 0x7000). */
#define CONN_HIF_ON_LPCTL	0x7000
#define CONN_HIF_ON_IRQ_ENA	0x7008
#define LPCTL_HOST_SET_OWN	BIT(0)
#define LPCTL_HOST_CLR_OWN	BIT(1)

/* CONN_TOP_MISC_ON (chip 0x81020000 -> bus 0xC0000). */
/* CONN_CFG_ON = 0x81021000, +0x140 SW_SYNC0 -> bus 0xC1140. */
#define CONNAC_SW_SYNC0		0xC1140
#define WIFI_READY_MASK		0x6

/* CONSYS MCU readiness. */
#define CONSYS_MCU_READY_OFF	0x600
#define CONSYS_MCU_READY_VAL	0x1d1e

/* TX FWDL ring: hardware ring 3 (software FWDL port is 4). */
#define TX_FWDL_BASE		0x4330
#define TX_FWDL_CNT		0x4334
#define TX_FWDL_CIDX		0x4338
#define TX_FWDL_DIDX		0x433C
#define TX_FWDL_EXT		0x450C

/* Normal firmware command ring: CONNAC software port 3 -> hardware ring 15. */
#define TX_CMD_BASE		0x43F0
#define TX_CMD_CNT		0x43F4
#define TX_CMD_CIDX		0x43F8
#define TX_CMD_DIDX		0x43FC
#define TX_CMD_EXT		0x453C

/* TX DATA ring 0: management/auth/assoc MSDUs and station data frames. */
#define TX_DATA_BASE		0x4300
#define TX_DATA_CNT		0x4304
#define TX_DATA_CIDX		0x4308
#define TX_DATA_DIDX		0x430C
#define TX_DATA_EXT		0x4500

/* RX event ring 1 and RX data/management ring 0. */
#define RX_EVT_BASE		0x4410
#define RX_EVT_CNT		0x4414
#define RX_EVT_CIDX		0x4418
#define RX_EVT_DIDX		0x441C
#define RX_EVT_EXT		0x4584
#define RX_DATA_BASE		0x4400
#define RX_DATA_CNT		0x4404
#define RX_DATA_CIDX		0x4408
#define RX_DATA_DIDX		0x440C
#define RX_DATA_EXT		0x4580

#define TX_RING_SZ		256
#define TX_DATA_SZ		64
#define RX_EVT_SZ		16
#define RX_DATA_SZ		256
#define TX_PKT_BUF_SZ		(64 + 2048)
/* Each slot: 32-byte MAC TXD + 32-byte CONNAC append + frame payload. */
#define TX_MAC_TXD_SZ		32
#define TX_APPEND_SZ		32
#define TX_HDR_SZ		(TX_MAC_TXD_SZ + TX_APPEND_SZ)
#define TX_DATA_BUF_SZ		(TX_HDR_SZ + 2048)
#define CMD_PKT_BUF_SZ		4096
#define RX_EVT_BUF_SZ		3840
#define RX_DATA_BUF_SZ		3840
#define PDA_CHUNK		2048

/* GLO_CFG fields used by asicPdmaConfig() for a 36-bit DMA mask. */
#define GLO_CFG_ENABLE_MASK	( BIT(0) | BIT(2) | (3 << 4) | BIT(6) | \
				  (2 << 10) | BIT(12) | BIT(26) | BIT(30) )
#define GLO_CFG_FWDL_BYPASS	BIT(9)
#define ERROR_DETECT_MASK	( BIT(2) | BIT(3) | BIT(4) | BIT(5) )
/* asicPdmaIntMaskConfig(TRUE): rx0/rx1, tx ring0/3/15, MCU2HOST SW. */
#define INT_MSK_ENABLE		( BIT(0) | BIT(1) | BIT(4) | BIT(7) | \
				  BIT(19) | BIT(29) )

/* INIT command IDs and packet constants. */
#define INIT_CID_PDA		0
#define INIT_CID_DOWNLOAD_CONFIG 1
#define INIT_CID_WIFI_START	2
#define INIT_CID_PATCH_START	5
#define INIT_CID_PATCH_FINISH	7
#define INIT_CID_PATCH_SEMA	0x10
#define INIT_PKT_FT_CMD		2
#define INIT_PKT_FT_PDA		3
#define INIT_CMD_PQ_ID		0x8000
#define INIT_CMD_PDA_PQ_ID	0xF800
#define INIT_PACKET_TYPE_ID	0xA0
#define INIT_EVT_ID_CMD_RESULT	1
#define INIT_EVT_ID_PATCH_SEMA	4
#define PATCH_STATUS_NO_NEED_TO_PATCH 1
#define PATCH_GET_SEMA_CONTROL	1

/* Normal WIFI_CMD / WIFI_EVENT constants (nic_cmd_event.h). */
#define CMD_PQ_ID		0x8000
#define CMD_PACKET_TYPE_ID	0xA0
#define TXD_PKT_FT_CMD		0x2
#define S2D_INDEX_CMD_H2N_H2C	0x3
#define EVENT_PKT_TYPE		0xE000
#define SW_PKT_TYPE_MASK	0xE00F
#define SW_PKT_TYPE_FRAME	0xE001
#define RX_STATUS_GROUP_VLD_MASK	0x1E00
#define RX_STATUS_GROUP_VLD_SHIFT	9
#define RX_STATUS_HEADER_OFFSET		BIT(6)
#define RX_STATUS_FCS_ERROR		BIT(1)
/* hif_rx.h: HW_CHNL_NUM_MAX_4G_5G = 255 - HW_CHNL_NUM_MAX_2G4 (14). */
#define HW_CHNL_NUM_MAX_2G4		14
#define HW_CHNL_NUM_MAX_4G_5G		(255 - HW_CHNL_NUM_MAX_2G4)

/* Normal command IDs and event IDs (wsys_cmd_handler_fw.h). */
#define CMD_ID_BASIC_CONFIG	0x02
#define CMD_ID_SCAN_REQ_V2	0x03
#define CMD_ID_SCAN_CANCEL	0x1B
#define CMD_ID_CH_PRIVILEGE	0x1C
#define EVENT_ID_SCAN_DONE	0x0D
#define EVENT_ID_CH_PRIVILEGE	0x10
#define EVENT_ID_TX_DONE	0x0F
#define EVENT_ID_ACTIVATE_STA	0x0C
#define EVENT_ID_BSS_ABSENCE	0x11
#define EVENT_ID_BSS_BEACON_TIMEOUT 0x13
#define EVENT_ID_STA_PS_MODE	0x12
#define EVENT_ID_CMD_NOT_FOUND	0xFD

/* CMD_ID_CH_PRIVILEGE values (nic_cmd_event.h / wsys_cmd_handler_fw.h). */
#define CH_ACTION_REQ		0
#define CH_ACTION_ABORT		1
#define CH_BAND_2G4		1
#define CH_SCO_SCN		0
#define CH_REQ_TYPE_JOIN	0
#define CH_DBDC_BAND_0		0
#define AIS_JOIN_CH_REQUEST_INTERVAL	4000
#define CH_GRANT_TIMEOUT_MS	2000

/* Scan command values. */
#define SCAN_BAND_2G4		1
#define SCAN_BAND_5G		2
#define SCAN_TYPE_ACTIVE	1
#define SCAN_CHANNEL_FULL	0
#define SCAN_SOURCE_NORMAL	BIT(0)
#define SCAN_FUNC_DBDC_DISABLE	BIT(1)
#define SCAN_SSID_WILDCARD	BIT(0)
#define SCAN_SSID_SPECIFIED_ONLY BIT(3)
#define SCAN_CMD_SSID_NUM	4
#define SCAN_CMD_CHNL_NUM	32
#define SCAN_IE_MAX		600
#define SCAN_WAIT_TIMEOUT_MS	15000

/* fw_dl.h: ACK | RESET | key index 1 | encryption (N9 image, no CR4). */
#define FWDL_DATA_MODE		0x8000000f
/* wlanGetDataMode(IMG_DL_IDX_PATCH, feature=0): ACK, no encryption/reset. */
#define PATCH_DATA_MODE		0x80000000
#define CONNAC_PATCH_START_ADDR	0x0001c000
#define PATCH_FORMAT_HDR_SZ	30
#define FW_FEATURE_DL_TO_EMI	BIT(7)
#define WIFI_EMI_ADDR_MASK	0x00ffffff

#define MAX_FWDL_REGIONS	10
#define TAILER_COMMON_SZ	36
#define TAILER_REGION_SZ	40

/* Loaded with request_firmware() before PDMA setup.  The files are embedded
 * in the kernel via CONFIG_EXTRA_FIRMWARE so no mounted rootfs is required.
 */
#define WFWD_PATCH_FW_NAME "mediatek/consys/soc1_0_patch_mcu_1_1_hdr.bin"
#define WFWD_RAM_FW_NAME "mediatek/consys/WIFI_RAM_CODE_soc1_0_1_1.bin"

/* Fallback images linked into the kernel when request_firmware() fails. */
extern const u8 wifi_ram_code[];
extern const u8 wifi_ram_code_end[];
extern const u8 wifi_patch[];
extern const u8 wifi_patch_end[];

/* Set by consys-init after its own reset/ROM-patch sequence in this boot. */
extern bool consys_init_ready;

/* Set by stp-wifi only after FUNC_CTRL(WMT,1) and FUNC_CTRL(WIFI,1) both
 * succeeded.  WPDMA/CMD_RESULT does not work before the Wi-Fi func is on.
 */
extern bool stp_wifi_enabled;

struct fwdl_txd {
	u32 sdptr0;
	u32 w1;			/* SDLen0[15:0] | LastSec0 | DMADONE */
	u32 sdptr1;
	u16 ext0;
	u16 ext1;
};

struct fwdl_rxd {
	u32 sdptr0;
	u32 w1;
	u32 sdptr1;
	u32 rxinfo;
};

struct fwdl_region {
	u32 addr;
	u32 len;
	u8 feature;
	const u8 *payload;
};

struct wfwdl_wiphy_priv {
	struct wfwdl *w;
	struct ieee80211_channel channels[14];
	struct ieee80211_rate rates[12];
	struct ieee80211_supported_band band;
	struct ieee80211_channel channels_5g[25];
	struct ieee80211_rate rates_5g[8];
	struct ieee80211_supported_band band_5g;
};

/* Wire layouts mirrored from wsys_cmd_handler_fw.h.  Natural alignment matches
 * the vendor build; no __packed is used. */
struct wfwdl_channel_info {
	u8 band;
	u8 channel;
};

struct wfwdl_param_ssid {
	u32 len;
	u8 ssid[32];
};

struct wfwdl_cmd_scan_req_v2 {
	u8 seq_num;
	u8 bss_index;
	u8 scan_type;
	u8 ssid_type;
	u8 ssid_num;
	u8 num_probe_req;
	u8 func_mask;
	u8 version;
	struct wfwdl_param_ssid ssid[SCAN_CMD_SSID_NUM];
	u16 probe_delay;
	u16 dwell_time;
	u16 timeout;
	u8 channel_type;
	u8 channel_num;
	struct wfwdl_channel_info channel_list[SCAN_CMD_CHNL_NUM];
	u16 ie_len;
	u8 ie[SCAN_IE_MAX];
	u8 channel_ext_num;
	u8 ssid_ext_num;
	u16 min_dwell_time;
	struct wfwdl_channel_info channel_ext[SCAN_CMD_CHNL_NUM];
	struct wfwdl_param_ssid ssid_ext[6];
	u8 bssid[ETH_ALEN];
	u8 random_mac[ETH_ALEN];
	u8 ext_bssid[4][ETH_ALEN];
	u8 short_ssid_num;
	u8 bssid_match_ch[4];
	u8 bssid_match_ssid_ind[4];
	u16 op_ch_stay_time;
	u8 dfs_ch_dwell_time;
	u8 per_scan_channel_count;
	u8 source_mask;
	u8 padding[26];
};

/* nic_cmd_event.h: struct CMD_CH_PRIVILEGE, 24 bytes with natural alignment.
 * Without this the radio stays on the last channel visited by the scan, so
 * the AP never sees (or ACKs) our authentication frame.
 */
struct wfwdl_cmd_ch_privilege {
	u8 bss_index;
	u8 token_id;
	u8 action;
	u8 primary_channel;
	u8 rf_sco;
	u8 rf_band;
	u8 rf_channel_width;
	u8 rf_center_freq_seg1;
	u8 rf_center_freq_seg2;
	u8 req_type;
	u8 dbdc_band;
	u8 reserved;
	u32 max_interval;
	u8 reserved2[8];
};

/* Legacy (CONNAC1x / non-AX) station-mode firmware commands.  The ext
 * 2WA builders are compiled out on this target, so these are the wire
 * layouts actually consumed by the N9 firmware. */
#define CMD_ID_ADD_REMOVE_KEY	0x07
#define CMD_ID_DEFAULT_KEY_ID	0x08
#define CMD_ID_BSS_ACTIVATE_CTRL 0x11
#define CMD_ID_SET_BSS_INFO	0x12
#define CMD_ID_UPDATE_STA_RECORD 0x13
#define CMD_ID_REMOVE_STA_RECORD 0x14

#define WFWD_BSS_INDEX		0
#define WFWD_STA_INDEX_AP	0
/* Vendor reserves WTBL 0-3; pairwise/BMC keys start at 4.  Reusing index 0
 * for both the AP entry and the BMC entry can make firmware use the wrong
 * WTBL/key context for the first management frame.
 */
#define WFWD_WLAN_INDEX		4
#define WFWD_BMC_WLAN_INDEX	5
#define WTBL_RESERVED_ENTRY	255

/* enum ENUM_PARAM_AUTH_MODE / ENUM_WEP_STATUS / CIPHER_SUITE_* from the
 * vendor headers.  WPA2-PSK + CCMP is what the target AP negotiates. */
#define AUTH_MODE_WPA2_PSK	7
/* ENUM_WEP_STATUS: CCMP key-absent is 7, CCMP enabled is 6. */
#define ENCRYPTION_CCMP_KEY_ABSENT 7
#define ENCRYPTION_CCMP_ENABLED	6
#define CIPHER_SUITE_CCMP	4

/* HW_MAC_TX_DESC fields (nic_tx.h). */
#define WFWD_PORT_LMAC		0
#define WFWD_PORT_MCU		1
#define WFWD_Q_AC_BE		0	/* MAC_TXQ_AC0_INDEX: ring 0 */
#define WFWD_Q_MCU		1	/* MCU_Q1_INDEX */
#define WFWD_PORT_SHIFT		7	/* TX_DESC_PORT_INDEX_OFFSET */
#define WFWD_QUEUE_SHIFT	2	/* TX_DESC_QUEUE_INDEX_OFFSET */
#define WFWD_HDR_FMT_NON_80211	0
#define WFWD_HDR_FMT_80211	2
#define WFWD_HDR_FMT_LONG	BIT(7)
/* nic_tx.h: TX_DESC_NON_802_11_ETHERNET_II.  Without this the firmware
 * does not insert RFC1042/SNAP and sends raw ARP bytes as the MSDU payload. */
#define WFWD_HDR_FMT_ETHERNET_II BIT(4)
#define WFWD_PKT_FMT_TXD	0
#define WFWD_PKT_FMT_COMMAND	2
#define WFWD_MSDU_ID		1
#define WFWD_MSDU_ID_VLD	BIT(15)
#define WFWD_TXD_LEN_ML_V2	BIT(15)
#define WFWD_TXD_LEN_MASK_V2	0x0fff
#define WFWD_TXD_ADDR2_MASK	0x7000
#define WFWD_TXD_ADDR2_SHIFT	20

/* nic_tx.h: u2TxCountLimit / ucTxStatus fields.  A zero remaining count means
 * TX_COUNT_NO_ATTEMPT, so it must be programmed even for a one-shot MSDU.
 */
#define WFWD_TX_RETRY_LIMIT		31	/* TX_DESC_TX_COUNT_NO_LIMIT */
#define WFWD_TX_REMAINING_COUNT_SHIFT	11
#define WFWD_TX_FORCE_TX		BIT(4)	/* SW_RESERVED in u2TxCountLimit */
#define WFWD_TX_PROTECTED_FRAME		BIT(1)
#define WFWD_TXS_TO_MCU			BIT(1)	/* ucTxStatus */
#define WFWD_TX_PID			1
/* nicTxSetMngPacket() always supplies a software sequence number for MMPDUs;
 * without SN_IS_VALID the firmware may leave sequence control at zero or use
 * an uninitialised WTBL value. */
#define WFWD_TX_SN_VALID		BIT(15)
#define WFWD_TX_SN_MASK			0x0fff
/* Vendor authSendAuthFrame() uses 100 ms, but our single-frame path sees all
 * 31 retries consumed before an AP response.  Use the old 2 s value while
 * testing rate/protection changes; status=3 vs status=1 then becomes
 * unambiguous.  2000 ms / 32 us = ~61 descriptor lifetime units.
 */
#define WFWD_MGMT_LIFETIME_UNITS	61

/* Vendor rate encodings (nic/wlan_def.h).  Vendor MMPDUs use the BSS/STA
 * u2HwDefaultFixedRateCode, which for a 2.4 GHz ERP BSS is normally CCK 1M.
 * Our earlier 6M/11M tests were made with the wrong TXD port/queue encoding;
 * retry the vendor-like 1M path now that MCU Q1 is programmed correctly.
 * BASIC_RATE_SET_HR_DSSS_ERP also matches what firmware expects for an AP
 * with legacy CCK basic rates (we previously advertised only 11M).
 */
#define WFWD_RATE_SET_ERP		0x3fff
#define WFWD_BASIC_RATE_CCK		0x000f	/* 1/2/5.5/11M basic */
#define WFWD_RATE_CCK_1M		0x0000	/* RATE_CCK_1M_LONG */
/* HW_MAC_TX_DESC fixed-rate fields.  Vendor nic_txd_v1_compose() sets
 * FIXED_RATE in ucPowerOffset and writes DW6 as u2AntID + u2FixedRate;
 * bit15 of u2FixedRate selects CR mode and must stay clear for DESC mode.
 */
#define WFWD_TXD_FIXED_RATE		BIT(7)	/* ucPowerOffset */
#define WFWD_TXD_FIXED_RATE_MODE_CR	BIT(15)	/* u2FixedRate */

/* HW_MAC_RX_DESC flags (nic_rx.h). */
#define RX_STATUS_HEADER_TRAN	BIT(7)
#define RX_STATUS_SEC_MASK	0xf0
#define RX_STATUS_SEC_OFFSET	4
#define RX_STATUS_FLAG_ICV_ERROR BIT(4)
#define WLAN_CIPHER_SUITE_CCMP_DRIVER 4	/* sec mode: CCMP */

/* 802.11 management frame constants. */
#define WLAN_AUTH_ALG_OPEN_SYSTEM	0
#define WLAN_STATUS_SUCCESS		0
#define STA_STATE_3			2
#define CONN_WAIT_TIMEOUT_MS		3000
#define PROBE_WAIT_TIMEOUT_MS		1200

/* 802.11 IE IDs / HT capability bits used for HT20 STA bring-up. */
#define WLAN_EID_HT_CAPABILITY		45
#define WLAN_EID_HT_OPERATION		61
/* HT20 1x1: SGI20 + SM power save disabled (1 spatial stream). */
#define WFWD_HT_CAP_INFO		(BIT(5) | (3 << 2))
#define WFWD_HT_AMPDU_PARAM		0x03	/* 64K A-MPDU, no MSS restriction */
#define WFWD_HT_TX_RATE_INFO		0x00000001 /* SUP_MCS_TX_SET_DEFINED */
#define WFWD_HT_OP_INFO1_STA_CHNL_WIDTH	BIT(2)
#define WFWD_HT_OP_INFO1_SCO		(BIT(0) | BIT(1))

/* Bring-up diagnostics: send a raw ARP data probe and a directed probe
 * request during connect.  Off by default because the probe request can add
 * ~1.2 s to every connect attempt.
 */
static bool wfwdl_diag_probe;
module_param_named(diag_probe, wfwdl_diag_probe, bool, 0644);
/* HT20 1x1: enabled by default (user confirmed AP/firmware path ok); can be disabled via wfwdl.ht=0 for debug. */
static bool wfwdl_ht = true;
module_param_named(ht, wfwdl_ht, bool, 0644);
#define MGMT_HDR_LEN			24
#define AUTH_HDR_LEN			(MGMT_HDR_LEN + 6)

/* struct CMD_BSS_ACTIVATE_CTRL, nic_cmd_event.h:2034 (12 bytes). */
struct wfwdl_cmd_bss_activate {
	u8 bss_index;
	u8 active;
	u8 network_type;
	u8 own_mac_index;
	u8 bss_mac[ETH_ALEN];
	u8 bmc_wlan_index;
	u8 reserved;
};

/* struct CMD_SET_BSS_INFO, wsys_cmd_handler_fw.h:819 (116 bytes). */
struct wfwdl_cmd_set_bss_info {
	u8 bss_index;
	u8 connection_state;
	u8 op_mode;
	u8 ssid_len;
	u8 ssid[32];
	u8 bssid[ETH_ALEN];
	u8 is_qbss;
	u8 version;
	u16 rate_set;
	u16 basic_rate_set;
	u8 sta_rec_idx_ap;
	u8 padding0;
	u16 fixed_rate_code;
	u8 non_ht_phy_type;
	u8 auth_mode;
	u8 enc_status;
	u8 phy_type_set;
	u8 wapi_mode;
	u8 is_ap_mode;
	u8 bmc_wlan_index;
	u8 hidden_ssid;
	u8 disconnect_thres;
	u8 iot_ap_act;
	u8 padding1[2];
	u32 private_data;
	u8 rlm_param[22];
	u8 dbdc_band;
	u8 wmm_set;
	u8 dbdc_action;
	u8 nss;
	u8 padding2[2];
	u8 he_op[3];
	u8 bss_color;
	u16 he_basic_mcs;
	u8 max_bssid_ind;
	u8 mbssid_idx;
	u8 padding3[12];
};

/* struct CMD_UPDATE_STA_RECORD, wsys_cmd_handler_fw.h:875 (168 bytes on
 * this non-AX build).  Only the fields we need are named; the rest is
 * zero-filled by kzalloc().  The 2-byte hole before u4Flags is intentional
 * and matches the vendor's natural alignment. */
struct wfwdl_cmd_update_sta {
	u8 sta_index;
	u8 sta_type;
	u8 mac[ETH_ALEN];
	u16 assoc_id;
	u16 listen_interval;
	u8 bss_index;
	u8 desired_phy_type;
	u16 desired_rate_set;
	u16 basic_rate_set;
	u8 qos;
	u8 uapsd;
	u8 sta_state;
	u8 mcs_set;
	u8 sup_mcs32;
	u8 version;
	u8 rx_mcs[10];
	u16 rx_highest_rate;
	u32 tx_rate_info;
	u16 ht_cap_info;
	u16 ht_ext_cap;
	u32 tx_beamforming;
	u8 ampdu_param;
	u8 asel_cap;
	u8 rcpi;
	u8 need_resp;
	u8 uapsd_ac;
	u8 uapsd_sp;
	u8 wlan_index;
	u8 bmc_wlan_index;
	u32 vht_cap_info;
	u16 vht_rx_mcs_map;
	u16 vht_rx_highest;
	u16 vht_tx_mcs_map;
	u16 vht_tx_highest;
	u8 rts_policy;
	u8 vht_op_mode;
	u8 traffic_type;
	u8 tx_gf;
	u8 tx_sgi;
	u8 tx_stbc;
	u16 fixed_rate_code;
	u8 tx_ampdu;
	u8 rx_ampdu;
	u32 fixed_phy_rate;
	u16 max_link_speed;
	u16 min_link_speed;
	u32 flags;
	u8 ba_size[4];
	u16 pfmu_id;
	u8 su_mu;
	u8 etxbf_cap;
	u8 sounding_phy;
	u8 ndpa_rate;
	u8 ndp_rate;
	u8 rept_poll_rate;
	u8 tx_mode;
	u8 nc;
	u8 nr;
	u8 cbw;
	u8 tot_mem_req;
	u8 mem_req_20m;
	u8 mem_row0;
	u8 mem_col0;
	u8 mem_row1;
	u8 mem_col1;
	u8 mem_row2;
	u8 mem_col2;
	u8 mem_row3;
	u8 mem_col3;
	u16 smart_ant;
	u8 se_idx;
	u8 ibf_timeout;
	u8 ibf_dbg;
	u8 ibf_ncol;
	u8 ibf_nrow;
	u8 padding1[3];
	u8 tx_amsdu_in_ampdu;
	u8 rx_amsdu_in_ampdu;
	u8 padding2[2];
	u32 tx_max_amsdu_len;
	u8 padding4[32];
};

/* struct CMD_REMOVE_STA_RECORD (4 bytes). */
struct wfwdl_cmd_remove_sta {
	u8 action;
	u8 sta_index;
	u8 bss_index;
	u8 reserved;
};

/* struct CMD_802_11_KEY, wsys_cmd_handler_fw.h:686 (64 bytes). */
struct wfwdl_cmd_key {
	u8 add_remove;
	u8 tx_key;
	u8 key_type;		/* 0 = group, 1 = pairwise */
	u8 authenticator;
	u8 peer[ETH_ALEN];
	u8 bss_index;
	u8 algorithm;
	u8 key_id;
	u8 key_len;
	u8 wlan_index;
	u8 mgmt_protection;
	u8 key[32];
	u8 rsc[16];
};

/* struct CMD_DEFAULT_KEY, nic_cmd_event.h:883 (4 bytes). */
struct wfwdl_cmd_default_key {
	u8 bss_index;
	u8 key_id;
	u8 wlan_index;
	u8 multicast;
};

struct wfwdl_netdev_priv {
	struct wfwdl *w;
	struct wireless_dev wdev;
};

/* Parsed HW_MAC_RX_DESC fields needed by the RX dispatcher. */
struct wfwdl_rx_info {
	u16 pkt_type;
	u16 group_vld;
	u16 off;
	u16 len;
	u8 chan;
	u8 sec_mode;
	bool fcs_error;
	bool icv_error;
	bool hdr_translated;
};

struct wfwdl {
	struct device *dev;
	void __iomem *csr;
	void __iomem *emi;
	phys_addr_t emi_phys;
	size_t emi_size;
	void __iomem *consys_mcu;

	struct fwdl_txd *tx_desc;
	dma_addr_t tx_desc_dma;
	struct fwdl_txd *data_tx_desc;
	dma_addr_t data_tx_desc_dma;
	u8 *data_tx_buf;
	dma_addr_t data_tx_buf_dma;
	struct fwdl_txd *cmd_desc;
	dma_addr_t cmd_desc_dma;
	u8 *cmd_buf;
	dma_addr_t cmd_buf_dma;
	/* Serializes the shared CMD-ring buffer/DMA ring between WIFI_CMDs and
	 * CMD-ring MMPDUs.  MMPDU TX can run from mac80211 softirq context.
	 */
	spinlock_t cmd_ring_lock;
	struct fwdl_rxd *rx_desc;
	dma_addr_t rx_desc_dma;
	u8 *rx_buf[RX_EVT_SZ];
	dma_addr_t rx_buf_dma[RX_EVT_SZ];
	struct fwdl_rxd *data_desc;
	dma_addr_t data_desc_dma;
	u8 *data_buf[RX_DATA_SZ];
	dma_addr_t data_buf_dma[RX_DATA_SZ];
	u8 *tx_buf;
	dma_addr_t tx_buf_dma;

	struct wiphy *wiphy;
	struct net_device *ndev;
#if 0 /* fullmac driver: softmac disabled */
	struct ieee80211_hw *hw;
	struct ieee80211_channel softmac_channels[14];
	struct ieee80211_rate softmac_rates[12];
	struct ieee80211_supported_band softmac_band;
	struct ieee80211_channel softmac_channels_5g[25];
	struct ieee80211_rate softmac_rates_5g[8];
	struct ieee80211_supported_band softmac_band_5g;
	/* [UNVERIFIED] TX_DONE carries the TXD software sequence number, not the
	 * mac80211 sequence number.  Keep a small FIFO of outstanding skbs and
	 * match the firmware sequence when completing them.
	 */
	struct sk_buff *softmac_tx_pending[64];
	u16 softmac_tx_sn[64];
	u8 softmac_tx_head;
	u8 softmac_tx_tail;
	spinlock_t softmac_tx_lock;
	/* Skbs waiting for a TX_DONE slot.  Kept here instead of dropping them
	 * so mac80211 flow control can stop the queues until the event ring is
	 * drained.  [UNVERIFIED on hardware]
	 */
	struct sk_buff_head softmac_tx_overflow;
	u8 softmac_ssid[IEEE80211_MAX_SSID_LEN];
	u8 softmac_ssid_len;
	u8 softmac_bssid[ETH_ALEN];
	u8 softmac_channel;
	u8 softmac_fw_sta_state;
	bool softmac_bss_active;
	bool softmac_sta_added;
	bool softmac_scan_hw;
	bool softmac_started;
	struct ieee80211_vif *softmac_vif;
	struct ieee80211_scan_request *softmac_hw_scan_req;
#endif
	u8 mac_addr[ETH_ALEN];
	u8 seq;
	atomic_t mgmt_sn;
	bool fw_ready;
	/* request_firmware() result, or NULL when the built-in fallback is used. */
	const struct firmware *patch_fw;
	const struct firmware *ram_fw;
	const u8 *patch_image;
	const u8 *ram_image;
	size_t patch_size;
	size_t ram_size;
	int irq;

	struct mutex cmd_mutex;
	struct mutex scan_mutex;
	/* Serializes RX ring draining between the threaded IRQ handler and the
	 * 10 ms safety-net poll work. */
	struct mutex rx_lock;
	struct completion scan_wait;
	struct work_struct scan_work;
	struct delayed_work poll_work;
	struct cfg80211_scan_request *scan_request;
	u8 scan_seq;
	bool scan_done;
	bool scan_failed;
	bool scan_aborted;
	bool removing;

	/* Station association FSM.  All fields are protected by cmd_mutex except
	 * `state`, which is read atomically by the RX path. */
	struct {
		u8 bssid[ETH_ALEN];
		u8 ssid[32];
		u8 ssid_len;
		u8 channel;	/* hw_value from cfg80211 connect request */
		u8 *ie;
		u32 ie_len;
		u16 capability;		/* our STA capability in assoc req */
		u16 ap_capab;		/* AP capability from assoc resp */
		u16 assoc_id;
		u8 state;	/* 0 idle, 1 auth2, 2 auth4, 3 assoc, 4 up */
		u8 auth_transaction;
		u8 resp_status;
		u8 *resp_ie;
		u32 resp_ie_len;
		/* HT20 state parsed from AP assoc response; protected by cmd_mutex. */
		bool ht;
		u16 ht_cap_info;
		u8 ht_ampdu_param;
		u8 ht_mcs[10];
		u16 ht_ext_cap;
		u32 ht_txbf;
		u8 ht_asel;
		u8 ht_op_info1;
		struct work_struct work;
		struct completion wait;
		struct completion ch_wait;	/* EVENT_ID_CH_PRIVILEGE grant */
		struct completion probe_wait;	/* directed probe response */
		bool probe_pending;
	} conn;
	/* True once the association succeeded and before we report the
	 * disconnection.  It cannot be derived from conn.state because that
	 * field is reset to 0 by wfwdl_conn_finish() so the next .connect()
	 * does not see -EBUSY; it is the link-up flag the TX path needs.
	 */
	bool associated;
	struct work_struct disconn_work;
	u16 disconnect_reason;
	bool key_pairwise;
	bool key_group;
	u8 default_key_id;
};

static inline u32 rd(struct wfwdl *w, u32 off)
{
	return readl(w->csr + off);
}

static inline void wr(struct wfwdl *w, u32 off, u32 val)
{
	writel(val, w->csr + off);
}

static void put_le16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
}

static void put_le32(u8 *p, u32 v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

/* 32-byte pending header for HW + 32-byte INIT_HIF_TX_HEADER. */
static void build_fwdl_header(u8 *buf, u8 cid, u8 seq, u16 pq_id,
			      u8 pkt_ft, u32 total_len)
{
	memset(buf, 0, 64);
	put_le16(buf + 0, total_len);
	put_le16(buf + 2, pq_id);
	buf[4] = 0;		/* WlanIdx */
	buf[5] = INIT_PACKET_TYPE_ID;
	buf[6] = 0;		/* HeaderPadding */
	buf[7] = pkt_ft;	/* OwnMAC = 0 */

	put_le16(buf + 32, total_len - 32);
	put_le16(buf + 34, 0);
	buf[36] = cid;
	buf[37] = INIT_PACKET_TYPE_ID;
	buf[38] = 0;
	buf[39] = seq;
}

/* 64-byte WIFI_CMD header for normal commands after WIFI_START. */
static void build_normal_header(u8 *buf, u8 cid, u8 seq, u8 set_query,
				u32 total_len)
{
	memset(buf, 0, 64);
	put_le16(buf + 0, total_len);
	put_le16(buf + 2, CMD_PQ_ID);
	buf[5] = CMD_PACKET_TYPE_ID;
	buf[7] = TXD_PKT_FT_CMD;

	put_le16(buf + 32, total_len - 32);
	put_le16(buf + 34, 0);
	buf[36] = cid;
	buf[37] = CMD_PACKET_TYPE_ID;
	buf[38] = set_query;
	buf[39] = seq;
	buf[42] = S2D_INDEX_CMD_H2N_H2C;
}

static void fill_txd(struct fwdl_txd *d, dma_addr_t pa, u32 len)
{
	d->sdptr0 = lower_32_bits(pa);
	d->w1 = ((len & 0x3fff) << 16) | BIT(30); /* SDLen0, LastSec0 */
	d->sdptr1 = 0;
	d->ext0 = (upper_32_bits(pa) & 0xf);
	d->ext1 = 0;
	d->w1 &= ~BIT(31);	/* DMADONE is cleared by host */
}

static void fill_rxd(struct fwdl_rxd *d, dma_addr_t pa, u32 len)
{
	d->sdptr0 = lower_32_bits(pa);
	d->w1 = ((len & 0x3fff) << 16) | BIT(30);
	/* Vendor kal_pdma.c stores DMA bits 32..35 in SDPtr1 for RX too.
	 * Leaving this zero breaks buffers allocated above 4 GiB.
	 */
	d->sdptr1 = upper_32_bits(pa) & 0xf;
	d->rxinfo = 0;
	d->w1 &= ~BIT(31);
}

static bool wfwdl_dbg_tick(u32 *cnt);

/* The offset calculation mirrors nic_rxd_v1_fill_rfb(): 16-byte base RXD,
 * optional groups 4/1/2/3, then the 2-byte header-offset hint.
 */
static u16 wfwdl_rx_frame_off(const u8 *buf)
{
	u16 pt = buf[2] | (buf[3] << 8);
	u16 group_vld = (pt & RX_STATUS_GROUP_VLD_MASK) >>
			RX_STATUS_GROUP_VLD_SHIFT;
	u16 off = 16;

	if (group_vld & BIT(3))
		off += 16;	/* group 4 (HDR_TRAN) */
	if (group_vld & BIT(0))
		off += 16;	/* group 1 */
	if (group_vld & BIT(1))
		off += 8;	/* group 2 */
	if (group_vld & BIT(2))
		off += 24;	/* group 3 */
	if (buf[6] & RX_STATUS_HEADER_OFFSET)
		off += 2;
	return off;
}

/* Decode the CONNAC RXD prefix and copy the payload into an aligned buffer. */
static int wfwdl_copy_rx_frame(const u8 *buf, u16 rx_len, u8 *frame,
			       u32 frame_max, struct wfwdl_rx_info *ri)
{
	u16 status;

	if (rx_len < 16)
		return -EINVAL;
	memset(ri, 0, sizeof(*ri));
	ri->pkt_type = buf[2] | (buf[3] << 8);
	ri->group_vld = (ri->pkt_type & RX_STATUS_GROUP_VLD_MASK) >>
			RX_STATUS_GROUP_VLD_SHIFT;
	ri->off = wfwdl_rx_frame_off(buf);
	if (ri->off >= rx_len)
		return -EINVAL;

	ri->len = rx_len - ri->off;
	if (ri->len < 1 || ri->len > frame_max)
		return -EINVAL;

	ri->chan = buf[5];
	if (ri->chan > HW_CHNL_NUM_MAX_4G_5G)
		ri->chan -= HW_CHNL_NUM_MAX_4G_5G;
	ri->sec_mode = (buf[9] & RX_STATUS_SEC_MASK) >> RX_STATUS_SEC_OFFSET;
	ri->hdr_translated = !!(buf[6] & RX_STATUS_HEADER_TRAN);
	status = buf[10] | (buf[11] << 8);
	ri->fcs_error = !!(status & RX_STATUS_FCS_ERROR);
	ri->icv_error = !!(status & RX_STATUS_FLAG_ICV_ERROR);
	memcpy(frame, buf + ri->off, ri->len);
	return 0;
}

static const char *wfwdl_event_name(u8 eid)
{
	switch (eid) {
	case 0x00:
		return "CMD_RESULT";
	case 0x01:
		return "NIC_CAPABILITY";
	case 0x02:
		return "LINK_QUALITY";
	case 0x03:
		return "STATISTICS";
	case 0x04:
		return "MIC_ERR_INFO";
	case 0x05:
		return "ACCESS_REG";
	case 0x06:
		return "ACCESS_EEPROM";
	case 0x07:
		return "SLEEPY_INFO";
	case 0x08:
		return "BT_OVER_WIFI";
	case 0x09:
		return "TEST_STATUS";
	case 0x0a:
		return "RX_ADDBA";
	case 0x0b:
		return "RX_DELBA";
	case 0x0c:
		return "ACTIVATE_STA_REC";
	case 0x0d:
		return "SCAN_DONE";
	case 0x0e:
		return "RX_FLUSH";
	case 0x0f:
		return "TX_DONE";
	case 0x10:
		return "CH_PRIVILEGE";
	case 0x11:
		return "BSS_ABSENCE_PRESENCE";
	case 0x12:
		return "STA_CHANGE_PS_MODE";
	case 0x13:
		return "BSS_BEACON_TIMEOUT";
	case 0x14:
		return "UPDATE_NOA_PARAMS";
	case 0x15:
		return "AP_OBSS_STATUS";
	case 0x16:
		return "STA_UPDATE_FREE_QUOTA";
	case 0x17:
		return "SW_DBG_CTRL";
	case 0x18:
		return "ROAMING_STATUS";
	case 0x19:
		return "STA_AGING_TIMEOUT";
	case 0x1a:
		return "SEC_CHECK_RSP";
	case 0x1b:
		return "SEND_DEAUTH";
	case 0x1f:
		return "RX_ERR";
	case 0x21:
		return "STA_STATISTICS";
	case 0x22:
		return "STA_STATISTICS_UPDATE";
	case 0x24:
		return "ADD_PKEY_DONE";
	case 0x27:
		return "DEBUG_MSG";
	case 0x2e:
		return "TX_ADDBA";
	case 0xfd:
		return "CMD_NOT_FOUND";
	default:
		return "unknown";
	}
}

/* Bounded dump of a raw RX buffer: RXD/prefix plus the decoded 802.11 FC.
 * Used while connecting so an auth response hidden in an unexpected event or
 * on the data ring is visible in the serial log.
 */
static void wfwdl_dump_rx(const char *tag, const u8 *buf, u16 rx_len,
			  u32 *cnt)
{
	u16 pt, group_vld, off;
	u16 fc = 0, stype = 0;

	if (!wfwdl_dbg_tick(cnt))
		return;

	pt = buf[2] | (buf[3] << 8);
	group_vld = (pt & RX_STATUS_GROUP_VLD_MASK) >>
		    RX_STATUS_GROUP_VLD_SHIFT;
	off = wfwdl_rx_frame_off(buf);
	if (off + 2 <= rx_len) {
		fc = get_unaligned_le16(buf + off);
		stype = fc & IEEE80211_FCTL_STYPE;
	}

	pr_crit("WFWD: %s len=%u pt=0x%04x gv=0x%02x eid=0x%02x(%s) "
		"seq=%u/%u chan=%u hdroff=%u off=%u flen=%u "
		"fc=0x%04x stype=0x%02x b0=%16ph b16=%16ph b32=%16ph "
		"b48=%16ph frame=%16ph\n",
		tag, rx_len, pt, group_vld, buf[20], wfwdl_event_name(buf[20]),
		buf[21], buf[28], buf[5], !!(buf[6] & RX_STATUS_HEADER_OFFSET),
		off, rx_len > off ? rx_len - off : 0, fc, stype,
		buf, buf + 16, buf + 32, buf + 48, buf + off);
}

/* Check CONSYS startup without blocking the initcall: consys-init probes
 * later and resets the MCU even if the ready value survived a warm reboot.
 * [CODE] stp_wifi_enabled belongs to the legacy STP loopback WMT client;
 * monolithic wifi-fwdl owns the active Wi-Fi CONSYS/FWDL path and must not
 * block on that client. */
static int wait_consys_ready(struct wfwdl *w)
{
	if (!consys_init_ready)
		return -EAGAIN;
	return readl(w->consys_mcu + CONSYS_MCU_READY_OFF) ==
	       CONSYS_MCU_READY_VAL ? 0 : -EAGAIN;
}

/* asicPcieDmaShdlInit(): the gen4m AXI path programs DMASHDL before FWDL.
 * For connac tx_ring0/1/2 are all HW ring 0, so group 0 is the only enabled
 * refill group.  Without this the MCU can consume the TX command but never
 * post the CMD_RESULT event back into RX ring 1.
 */
static void wfwdl_dmashdl_init(struct wfwdl *w)
{
	u32 val, i;

	val = rd(w, DMASHDL_PKT_MAX_SIZE);
	val &= ~GENMASK(11, 0);
	val &= ~GENMASK(27, 16);
	val |= 0x1;		/* PLE max packet size */
	val |= 0x18 << 16;	/* PSE max packet size = 0x18 * 128 = 3K */
	wr(w, DMASHDL_PKT_MAX_SIZE, val);

	/* Disable refill for groups 1..15; keep group 0 enabled. */
	wr(w, DMASHDL_REFILL_CTRL, 0xFFFE0000);
	wr(w, DMASHDL_GROUP0_CTRL, (0xFFF << 16) | 0x3);
	for (i = 1; i <= 15; i++)
		wr(w, DMASHDL_GROUP1_CTRL + i * 4, 0);
	wr(w, DMASHDL_Q_MAP0, 0);

	pr_crit("WFWD: dmashdl max=0x%x refill=0x%x group0=0x%x\n",
		rd(w, DMASHDL_PKT_MAX_SIZE), rd(w, DMASHDL_REFILL_CTRL),
		rd(w, DMASHDL_GROUP0_CTRL));
}

/* Vendor wlanAdapterStart() acquires driver own before halHifSwInfoInit().
 * Without the LPCR handoff the MCU can leave WPDMA owned by firmware and
 * silently ignore host init commands even though TX DMA completes.
 */
static int wfwdl_set_driver_own(struct wfwdl *w)
{
	u32 val;
	int i;

	val = rd(w, CONN_HIF_ON_LPCTL);
	wr(w, CONN_HIF_ON_LPCTL, LPCTL_HOST_CLR_OWN);
	for (i = 0; i < 500; i++) {
		val = rd(w, CONN_HIF_ON_LPCTL);
		if (!(val & LPCTL_HOST_SET_OWN)) {
			pr_crit("WFWD: driver own lpctl=0x%x\n", val);
			return 0;
		}
		udelay(1000);
	}
	pr_crit("WFWD: driver own timeout lpctl=0x%x\n", val);
	return -ETIMEDOUT;
}

static int wfwdl_pdma_setup(struct wfwdl *w)
{
	dma_addr_t txdma, rxdma;
	u32 val;
	int ret, i;

	ret = wfwdl_set_driver_own(w);
	if (ret)
		return ret;

	/* Stop DMA and mask interrupts before touching ring state. */
	wr(w, WPDMA_INT_MSK, 0);
	val = rd(w, WPDMA_GLO_CFG) & ~BIT(0) & ~BIT(2);
	wr(w, WPDMA_GLO_CFG, val);
	wr(w, WPDMA_PAUSE_TX_Q, 0);
	wr(w, MCU2HOST_SW_INT_ENA, ERROR_DETECT_MASK);
	wr(w, WPDMA_APSRC_ACK, rd(w, WPDMA_APSRC_ACK) | BIT(4));

	/* WMT clears PDMA sleep-protect when Wi-Fi func is turned on.
	 * 0x50000154 bit0 must be 0 before the MCU can post CMD_RESULT
	 * events into RX ring 1.
	 */
	val = rd(w, WPDMA_SLP_PROT);
	wr(w, WPDMA_SLP_PROT, val & ~BIT(0));
	pr_crit("WFWD: pdma slp_prot 0x%x -> 0x%x\n",
		val, rd(w, WPDMA_SLP_PROT));

	wfwdl_dmashdl_init(w);

	for (i = 0; i < 100; i++) {
		val = rd(w, WPDMA_GLO_CFG);
		if (!(val & BIT(1)) && !(val & BIT(3)))
			break;
		udelay(1000);
	}
	if (i == 100)
		pr_crit("WFWD: PDMA not idle (glo=0x%x)\n", val);

	wr(w, WPDMA_RST_PTR, 0xffffffff);
	wr(w, CONN_HIF_ON_IRQ_ENA, BIT(0));
	wr(w, CONN_DUMMY_CR, 0x13);

	/* TX FWDL ring: hardware ring 3, used only until WIFI_START. */
	txdma = w->tx_desc_dma;
	wr(w, TX_FWDL_BASE, lower_32_bits(txdma));
	wr(w, TX_FWDL_CNT, TX_RING_SZ);
	wr(w, TX_FWDL_CIDX, 0);
	wr(w, TX_FWDL_EXT, upper_32_bits(txdma) & 0xf);
	for (i = 0; i < TX_RING_SZ; i++)
		w->tx_desc[i].w1 = BIT(31);

	/* Normal firmware command ring: CONNAC maps software CMD port 3 to
	 * physical ring 15, not ring 3.  DMASHDL Q_MAP0 stays zero in the
	 * vendor CONNAC path, so no extra group setup is needed here.
	 */
	txdma = w->cmd_desc_dma;
	wr(w, TX_CMD_BASE, lower_32_bits(txdma));
	wr(w, TX_CMD_CNT, TX_RING_SZ);
	wr(w, TX_CMD_CIDX, 0);
	wr(w, TX_CMD_EXT, upper_32_bits(txdma) & 0xf);
	for (i = 0; i < TX_RING_SZ; i++)
		w->cmd_desc[i].w1 = BIT(31);

	/* TX DATA ring 0: one slot per in-flight MSDU.  All slots start with
	 * DMADONE set so the driver knows they are free.
	 */
	txdma = w->data_tx_desc_dma;
	wr(w, TX_DATA_BASE, lower_32_bits(txdma));
	wr(w, TX_DATA_CNT, TX_DATA_SZ);
	wr(w, TX_DATA_CIDX, 0);
	wr(w, TX_DATA_EXT, upper_32_bits(txdma) & 0xf);
	for (i = 0; i < TX_DATA_SZ; i++)
		w->data_tx_desc[i].w1 = BIT(31);

	/* RX event ring: CIDX starts at size-1 as in halWpdmaInitRing(). */
	rxdma = w->rx_desc_dma;
	wr(w, RX_EVT_BASE, lower_32_bits(rxdma));
	wr(w, RX_EVT_CNT, RX_EVT_SZ);
	wr(w, RX_EVT_CIDX, RX_EVT_SZ - 1);
	wr(w, RX_EVT_EXT, upper_32_bits(rxdma) & 0xf);
	for (i = 0; i < RX_EVT_SZ; i++)
		fill_rxd(&w->rx_desc[i], w->rx_buf_dma[i], RX_EVT_BUF_SZ);

	/* RX data ring 0: beacon/probe-response management frames. */
	rxdma = w->data_desc_dma;
	wr(w, RX_DATA_BASE, lower_32_bits(rxdma));
	wr(w, RX_DATA_CNT, RX_DATA_SZ);
	wr(w, RX_DATA_CIDX, RX_DATA_SZ - 1);
	wr(w, RX_DATA_EXT, upper_32_bits(rxdma) & 0xf);
	for (i = 0; i < RX_DATA_SZ; i++)
		fill_rxd(&w->data_desc[i], w->data_buf_dma[i], RX_DATA_BUF_SZ);
	wmb();

	pr_crit("WFWD: rings fwdl=0x%llx cmd=0x%llx txdata=0x%llx "
		"evt=0x%llx rxdata=0x%llx\n",
		(unsigned long long)w->tx_desc_dma,
		(unsigned long long)w->cmd_desc_dma,
		(unsigned long long)w->data_tx_desc_dma,
		(unsigned long long)w->rx_desc_dma,
		(unsigned long long)w->data_desc_dma);

	/* Enable PDMA and, for FWDL only, bypass DMA scheduler on ring 3. */
	val = rd(w, WPDMA_GLO_CFG) | GLO_CFG_ENABLE_MASK;
	wr(w, WPDMA_GLO_CFG, val);
	wr(w, WPDMA_PAUSE_TX_Q, 0);
	wr(w, WPDMA_PAUSE_RX_TH10, 0x00020002);
	wr(w, WPDMA_PAUSE_RX_TH32, 0x00020002);
	val |= GLO_CFG_FWDL_BYPASS;
	wr(w, WPDMA_GLO_CFG, val);
	wr(w, WPDMA_INT_MSK, INT_MSK_ENABLE);

	pr_crit("WFWD: PDMA enabled glo=0x%x msk=0x%x\n",
		val, rd(w, WPDMA_INT_MSK));
	return 0;
}

/* Transmit one FWDL packet and wait for the DMA to consume its slot. */
static int wfwdl_tx(struct wfwdl *w, u8 cid, u8 pkt_ft, u16 pq_id,
		    const u8 *payload, u32 payload_len)
{
	u32 idx, next, len, val;
	u8 seq = w->seq++;
	int i;

	len = 64 + payload_len;
	if (len > TX_PKT_BUF_SZ)
		return -EINVAL;

	build_fwdl_header(w->tx_buf, cid, seq, pq_id, pkt_ft, len);
	if (payload_len)
		memcpy(w->tx_buf + 64, payload, payload_len);

	idx = rd(w, TX_FWDL_CIDX) & (TX_RING_SZ - 1);
	next = (idx + 1) & (TX_RING_SZ - 1);
	fill_txd(&w->tx_desc[idx], w->tx_buf_dma, len);
	wmb();
	wr(w, TX_FWDL_CIDX, next);

	for (i = 0; i < 2000; i++) {
		val = rd(w, TX_FWDL_DIDX) & (TX_RING_SZ - 1);
		rmb();
		if (val == next && (w->tx_desc[idx].w1 & BIT(31)))
			return 0;
		udelay(10);
	}

	pr_crit("WFWD: TX timeout cid=%u seq=%u didx=0x%x cidx=0x%x\n",
		cid, seq, val, next);
	return -ETIMEDOUT;
}

/* Transmit one normal WIFI_CMD on physical ring 15 and wait for DMA completion.
 * Unlike FWDL commands these have no PDA tailer and use the 64-byte WIFI_CMD
 * header directly.
 */
static int wfwdl_tx_normal(struct wfwdl *w, u8 cid, u8 set_query,
			   const u8 *payload, u32 payload_len, u8 *seq_io)
{
	u32 idx, next, len, val;
	u8 seq;
	int i;

	len = 64 + payload_len;
	if (len > CMD_PKT_BUF_SZ)
		return -EINVAL;

	seq = (seq_io && *seq_io) ? *seq_io : w->seq++;
	spin_lock_bh(&w->cmd_ring_lock);
	build_normal_header(w->cmd_buf, cid, seq, set_query, len);
	if (payload_len)
		memcpy(w->cmd_buf + 64, payload, payload_len);

	idx = rd(w, TX_CMD_CIDX) & (TX_RING_SZ - 1);
	next = (idx + 1) & (TX_RING_SZ - 1);
	fill_txd(&w->cmd_desc[idx], w->cmd_buf_dma, len);
	wmb();
	wr(w, TX_CMD_CIDX, next);

	for (i = 0; i < 2000; i++) {
		val = rd(w, TX_CMD_DIDX) & (TX_RING_SZ - 1);
		rmb();
		if (val == next && (w->cmd_desc[idx].w1 & BIT(31))) {
			if (seq_io)
				*seq_io = seq;
			spin_unlock_bh(&w->cmd_ring_lock);
			return 0;
		}
		udelay(10);
	}
	spin_unlock_bh(&w->cmd_ring_lock);

	pr_crit("WFWD: normal TX timeout cid=0x%02x seq=%u didx=0x%x cidx=0x%x\n",
		cid, seq, val, next);
	return -ETIMEDOUT;
}

/* Vendor nicTxProcessCmdDataPacket()/halWpdmaWriteCmd() send driver-originated
 * MMPDUs as command data frames on the CMD ring, not as normal MSDUs on data
 * ring 0.  One contiguous DMA buffer holds the 32-byte MAC TXD followed by
 * the 802.11 frame; there is no CONNAC MSDU-ID/append.  Our previous data-ring
 * path made the firmware emit TX_DONE but never put an MMPDU on the air.
 */
static int wfwdl_tx_mgmt_cmd(struct wfwdl *w, const u8 *frame, u32 len,
			     bool protect, u16 *sn_out)
{
	static u32 dbg_tx;
	u32 idx, next, val, total_len;
	u8 frame_dbg[32] = { 0 };
	u8 *txd;
	u16 fc, sn;
	int i;

	if (len < 10 || len + TX_MAC_TXD_SZ > CMD_PKT_BUF_SZ)
		return -EINVAL;

	memcpy(frame_dbg, frame, min_t(u32, len, sizeof(frame_dbg)));

	/* Serialize the shared CMD ring with wfwdl_tx_normal().  A spinlock is
	 * required here because mac80211 calls .tx() from softirq context.
	 */
	spin_lock_bh(&w->cmd_ring_lock);

	txd = w->cmd_buf;
	memset(txd, 0, TX_MAC_TXD_SZ);
	put_le16(txd + 0, TX_MAC_TXD_SZ + len);
	/* EtherType offset in words, including the 4-byte PSE header. */
	txd[2] = (4 + MGMT_HDR_LEN) >> 1;
	txd[3] = (WFWD_PORT_MCU << WFWD_PORT_SHIFT) |
		 (WFWD_Q_MCU << WFWD_QUEUE_SHIFT);
	/* authSendAuthFrame() uses the AP STA record index, so
	 * nicTxGetWlanIdx() resolves to that STA's WLAN index.  mac80211's
	 * .sta_state() has already created it with wlan_index=4 before the
	 * auth frame is handed to .tx().  This is the same entry DATA_TEST
	 * used successfully for ARP; 255 is only a STA_REC sentinel and must
	 * not be written directly into the TXD. */
	txd[4] = WFWD_WLAN_INDEX;
	txd[5] = WFWD_HDR_FMT_LONG |
		 (WFWD_HDR_FMT_80211 << 5) |
		 (MGMT_HDR_LEN >> 1);
	txd[6] = 0;			/* header padding, TID 0 */
	txd[7] = WFWD_PKT_FMT_COMMAND;
	put_le16(txd + 12,
		 (protect ? WFWD_TX_PROTECTED_FRAME : 0) |
		 WFWD_TX_FORCE_TX |
		 (WFWD_TX_RETRY_LIMIT << WFWD_TX_REMAINING_COUNT_SHIFT));
	/* nicTxProcessCmdDataPacket(): command data packets use no remaining
	 * lifetime limit, unlike the old data-ring diagnostic. */
	txd[10] = 0;
	txd[20] = WFWD_TX_PID;
	txd[21] = WFWD_TXS_TO_MCU;
	fc = get_unaligned_le16(frame);
	txd[8] = ((fc & IEEE80211_FCTL_STYPE) >> 4) |
		 (((fc & IEEE80211_FCTL_FTYPE) >> 2) << 4);
	txd[11] |= WFWD_TXD_FIXED_RATE;
	put_le16(txd + 24, 0);
	put_le16(txd + 26, WFWD_RATE_CCK_1M & ~WFWD_TXD_FIXED_RATE_MODE_CR);
	sn = atomic_inc_return(&w->mgmt_sn) & WFWD_TX_SN_MASK;
	put_le16(txd + 14, WFWD_TX_SN_VALID | sn);
	if (sn_out)
		*sn_out = sn;

	memcpy(txd + TX_MAC_TXD_SZ, frame, len);
	total_len = TX_MAC_TXD_SZ + len;

	idx = rd(w, TX_CMD_CIDX) & (TX_RING_SZ - 1);
	next = (idx + 1) & (TX_RING_SZ - 1);
	fill_txd(&w->cmd_desc[idx], w->cmd_buf_dma, total_len);
	wmb();
	wr(w, TX_CMD_CIDX, next);

	for (i = 0; i < 2000; i++) {
		val = rd(w, TX_CMD_DIDX) & (TX_RING_SZ - 1);
		rmb();
		if (val == next && (w->cmd_desc[idx].w1 & BIT(31))) {
			if (wfwdl_dbg_tick(&dbg_tx))
				pr_crit("WFWD: mgmt CMD TX idx=%u fc=0x%04x "
					"len=%u protect=%d sn=%u "
					"txd=%16ph %16ph frame=%16ph %16ph\n",
					idx, fc, len, protect, sn,
					txd, txd + 16,
					frame_dbg, frame_dbg + 16);
			spin_unlock_bh(&w->cmd_ring_lock);
			return 0;
		}
		udelay(10);
	}

	spin_unlock_bh(&w->cmd_ring_lock);
	pr_crit("WFWD: mgmt CMD TX timeout len=%u didx=0x%x cidx=0x%x\n",
		len, val, next);
	return -ETIMEDOUT;
}

/* Submit one station MSDU on physical TX DATA ring 0.  The HIF descriptor
 * covers the 32-byte MAC TXD + 32-byte CONNAC append; the 802.3 frame itself
 * is pointed to by the append and firmware performs header translation
 * (HEADER_FORMAT_NON_802_11 + ETHERNET_II).  Management frames use the CMD
 * ring helper above instead.
 */
static int wfwdl_tx_data_frame(struct wfwdl *w, const u8 *frame, u32 len,
			       bool mgmt, bool protect, u16 *sn_out)
{
	u32 idx, next, val;
	dma_addr_t frame_dma;
	u8 *txd;
	u16 sn;
	int i;

	if (mgmt)
		return wfwdl_tx_mgmt_cmd(w, frame, len, protect, sn_out);

	if (len < 10 || len + TX_HDR_SZ > TX_DATA_BUF_SZ)
		return -EINVAL;

	idx = rd(w, TX_DATA_CIDX) & (TX_DATA_SZ - 1);
	next = (idx + 1) & (TX_DATA_SZ - 1);
	txd = w->data_tx_buf + idx * TX_DATA_BUF_SZ;
	frame_dma = w->data_tx_buf_dma + idx * TX_DATA_BUF_SZ + TX_HDR_SZ;

	memset(txd, 0, TX_HDR_SZ);
	put_le16(txd + 0, TX_MAC_TXD_SZ + len);
	/* EtherType offset in words, including the 4-byte PSE header. */
	txd[2] = (4 + 14 - 2) >> 1;
	txd[3] = (WFWD_PORT_LMAC << WFWD_PORT_SHIFT) |
		 (WFWD_Q_AC_BE << WFWD_QUEUE_SHIFT);
	txd[4] = WFWD_WLAN_INDEX;
	/* nic_tx.h: TX_DESC_NON_802_11_ETHERNET_II.  Firmware inserts RFC1042/SNAP
	 * for the 802.3 frame; without this bit ARP decodes as bogus LLC/OPC UA.
	 */
	txd[5] = WFWD_HDR_FMT_LONG |
		 (WFWD_HDR_FMT_NON_80211 << 5) |
		 WFWD_HDR_FMT_ETHERNET_II;
	txd[6] = 0;			/* header padding, TID 0 */
	txd[7] = WFWD_PKT_FMT_TXD;
	put_le16(txd + 12,
		 (protect ? WFWD_TX_PROTECTED_FRAME : 0) |
		 (WFWD_TX_RETRY_LIMIT << WFWD_TX_REMAINING_COUNT_SHIFT));

	put_le16(txd + TX_MAC_TXD_SZ, WFWD_MSDU_ID | WFWD_MSDU_ID_VLD);
	put_le32(txd + TX_MAC_TXD_SZ + 8, lower_32_bits(frame_dma));
	/* Vendor fillTxDescAppendByHostV2() keeps the full 64-bit address:
	 * addr2 carries DMA bits 32..34.  Using lower_32_bits() here makes
	 * firmware read from the wrong (low) address on >4 GiB buffers.
	 */
	put_le16(txd + TX_MAC_TXD_SZ + 12,
		 (len & WFWD_TXD_LEN_MASK_V2) |
		 (((frame_dma >> WFWD_TXD_ADDR2_SHIFT) & 0x7) << 12) |
		 WFWD_TXD_LEN_ML_V2);
	/* mac80211 TX status completion matches this sequence in TX_DONE. */
	sn = atomic_inc_return(&w->mgmt_sn) & WFWD_TX_SN_MASK;
	put_le16(txd + 14, WFWD_TX_SN_VALID | sn);
	if (sn_out)
		*sn_out = sn;
	memcpy(txd + TX_HDR_SZ, frame, len);

	fill_txd(&w->data_tx_desc[idx],
		 w->data_tx_buf_dma + idx * TX_DATA_BUF_SZ, TX_HDR_SZ);
	wmb();
	wr(w, TX_DATA_CIDX, next);

	for (i = 0; i < 2000; i++) {
		val = rd(w, TX_DATA_DIDX) & (TX_DATA_SZ - 1);
		rmb();
		if (val == next && (w->data_tx_desc[idx].w1 & BIT(31)))
			return 0;
		udelay(10);
	}

	pr_crit("WFWD: data TX timeout len=%u didx=0x%x cidx=0x%x w1=0x%x\n",
		len, val, next, w->data_tx_desc[idx].w1);
	return -ETIMEDOUT;
}

static int wfwdl_send_basic_config(struct wfwdl *w)
{
	u8 payload[12] = { 0 };
	int ret;

	/* ucNative80211 = 1: request native 802.11 mode as gen4m does by
	 * default on modern chips.  [UNVERIFIED on MT6765 firmware] */
	payload[0] = 1;

	mutex_lock(&w->cmd_mutex);
	ret = wfwdl_tx_normal(w, CMD_ID_BASIC_CONFIG, 1, payload,
			      sizeof(payload), NULL);
	mutex_unlock(&w->cmd_mutex);
	if (ret)
		return ret;
	pr_crit("WFWD: CMD_BASIC_CONFIG sent (native80211=1)\n");
	return 0;
}

/* Poll RX event ring 1 for an INIT_WIFI_EVENT with the expected eid/seq.
 * RXD is 16 bytes, so INIT_WIFI_EVENT starts at ev[16] and its status byte
 * (the first byte of INIT_EVENT_CMD_RESULT) is at ev[24].
 */
static int wfwdl_wait_event(struct wfwdl *w, u8 seq, u8 eid, u8 *status)
{
	u32 cnt, cidx, didx, next, pending;
	u8 *ev;
	int i;

	for (i = 0; i < 4000; i++) {
		cnt = rd(w, RX_EVT_CNT);
		cidx = rd(w, RX_EVT_CIDX) & (RX_EVT_SZ - 1);
		didx = rd(w, RX_EVT_DIDX) & (RX_EVT_SZ - 1);
		if (!cnt || cnt > RX_EVT_SZ)
			return -EINVAL;

		if (cidx > didx)
			pending = cnt + didx - cidx - 1;
		else if (cidx < didx)
			pending = didx - cidx - 1;
		else
			pending = cnt - 1;

		if (pending) {
			next = (cidx + 1) & (RX_EVT_SZ - 1);
			rmb();
			if (w->rx_desc[next].w1 & BIT(31)) {
				ev = w->rx_buf[next];
				if (ev[20] != eid || ev[21] != seq) {
					pr_crit("WFWD: bad event eid=%u/%u seq=%u/%u\n",
						ev[20], eid, ev[21], seq);
					return -EINVAL;
				}
				*status = ev[24];
				if (eid == INIT_EVT_ID_CMD_RESULT)
					pr_crit("WFWD: cmd_result seq=%u status=%u\n",
						seq, *status);
				else
					pr_crit("WFWD: event eid=%u seq=%u status=%u\n",
						eid, seq, *status);

				fill_rxd(&w->rx_desc[next],
					 w->rx_buf_dma[next], RX_EVT_BUF_SZ);
				wmb();
				wr(w, RX_EVT_CIDX, next);
				return 0;
			}
		}
		udelay(1000);
	}

	pr_crit("WFWD: event timeout eid=%u seq=%u cnt=%u cidx=%u didx=%u "
		"rx0_w1=0x%x int_sta=0x%x rxbuf=%*ph "
		"txd=%u/%u rxd=0x%x/0x%x\n",
		eid, seq, cnt, cidx, didx, w->rx_desc[0].w1,
		rd(w, WPDMA_INT_STA), 16, w->rx_buf[0],
		rd(w, TX_FWDL_CIDX), rd(w, TX_FWDL_DIDX),
		rd(w, RX_DATA_CIDX), rd(w, RX_DATA_DIDX));
	return -ETIMEDOUT;
}

/* Poll RX event ring 1 for CMD_RESULT matching seq. */
static int wfwdl_wait_result(struct wfwdl *w, u8 seq)
{
	u8 status;
	int ret;

	ret = wfwdl_wait_event(w, seq, INIT_EVT_ID_CMD_RESULT, &status);
	if (ret)
		return ret;
	return status ? -EIO : 0;
}

static int wfwdl_send_config(struct wfwdl *w, const struct fwdl_region *r)
{
	u8 payload[12];
	u8 seq;
	int ret;

	seq = w->seq;
	put_le32(payload + 0, r->addr);
	put_le32(payload + 4, r->len);
	put_le32(payload + 8, FWDL_DATA_MODE);
	ret = wfwdl_tx(w, INIT_CID_DOWNLOAD_CONFIG, INIT_PKT_FT_CMD,
		       INIT_CMD_PQ_ID, payload, sizeof(payload));
	if (ret)
		return ret;
	return wfwdl_wait_result(w, seq);
}

static int wfwdl_send_pda(struct wfwdl *w, const u8 *data, u32 len)
{
	return wfwdl_tx(w, INIT_CID_PDA, INIT_PKT_FT_PDA,
			INIT_CMD_PDA_PQ_ID, data, len);
}

static int wfwdl_send_start(struct wfwdl *w)
{
	u8 payload[8];
	u8 seq;
	int ret;

	seq = w->seq;
	put_le32(payload + 0, 0);	/* override: no RAM-entry bit */
	put_le32(payload + 4, 0);
	ret = wfwdl_tx(w, INIT_CID_WIFI_START, INIT_PKT_FT_CMD,
		       INIT_CMD_PQ_ID, payload, sizeof(payload));
	if (ret)
		return ret;
	return wfwdl_wait_result(w, seq);
}

static int wfwdl_send_scan_request(struct wfwdl *w,
				   struct cfg80211_scan_request *req,
				   u8 *seq_out)
{
	struct wfwdl_cmd_scan_req_v2 *cmd;
	u32 i, n_channels;
	u8 seq;
	int ret;
	int n_ssids;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	mutex_lock(&w->cmd_mutex);
	seq = w->seq;
	cmd->seq_num = seq;	/* keep payload and WIFI_CMD seq identical */
	cmd->bss_index = 0;
	cmd->scan_type = SCAN_TYPE_ACTIVE;
	cmd->version = 1;
	cmd->func_mask = SCAN_FUNC_DBDC_DISABLE;
	cmd->source_mask = SCAN_SOURCE_NORMAL;
	memset(cmd->bssid, 0xff, ETH_ALEN);
	if (req->n_ssids > 0 && req->ssids[0].ssid_len > 0) {
		cmd->ssid_type = SCAN_SSID_SPECIFIED_ONLY;
		cmd->ssid_num = 1;
		cmd->ssid[0].len = req->ssids[0].ssid_len;
		memcpy(cmd->ssid[0].ssid, req->ssids[0].ssid,
		       req->ssids[0].ssid_len);
	} else {
		cmd->ssid_type = SCAN_SSID_WILDCARD;
	}

	n_channels = min_t(u32, req->n_channels, SCAN_CMD_CHNL_NUM);
	/* Bring-up: use explicit channel list. SCAN_CHANNEL_FULL produced
	 * chan=1-only results on this firmware, so be explicit. [UNVERIFIED]
	 * 5G support is added but not hardware-validated on this board.
	 */
	cmd->channel_type = 4; /* SCAN_CHANNEL_SPECIFIED */
	cmd->channel_num = 0;
	for (i = 0; i < req->n_channels && cmd->channel_num < SCAN_CMD_CHNL_NUM; i++) {
		struct ieee80211_channel *ch = req->channels[i];
		u8 band = (ch->band == NL80211_BAND_5GHZ) ? SCAN_BAND_5G :
							    SCAN_BAND_2G4;

		cmd->channel_list[cmd->channel_num].band = band;
		cmd->channel_list[cmd->channel_num].channel = ch->hw_value;
		cmd->channel_num++;
	}
	if (!cmd->channel_num) {
		cmd->channel_num = 14;
		for (i = 0; i < cmd->channel_num; i++) {
			cmd->channel_list[i].band = SCAN_BAND_2G4;
			cmd->channel_list[i].channel = i + 1;
		}
	}
	pr_crit("WFWD: scan req n_channels=%u -> explicit %u chans\n",
		req->n_channels, cmd->channel_num);

	if (req->ie_len) {
		cmd->ie_len = min_t(size_t, req->ie_len, SCAN_IE_MAX);
		memcpy(cmd->ie, req->ie, cmd->ie_len);
	}

	ret = wfwdl_tx_normal(w, CMD_ID_SCAN_REQ_V2, 1, (u8 *)cmd,
			      sizeof(*cmd), &seq);
	mutex_unlock(&w->cmd_mutex);
	n_ssids = cmd->ssid_num;
	kfree(cmd);
	if (ret)
		return ret;

	*seq_out = seq;
	pr_crit("WFWD: scan request sent seq=%u ssids=%u req_channels=%u mode=explicit\n",
		seq, n_ssids, n_channels);
	return 0;
}

static int wfwdl_send_scan_cancel(struct wfwdl *w)
{
	u8 payload[4] = { 0 };
	int ret;

	payload[0] = w->scan_seq;
	mutex_lock(&w->cmd_mutex);
	ret = wfwdl_tx_normal(w, CMD_ID_SCAN_CANCEL, 1, payload,
			      sizeof(payload), NULL);
	mutex_unlock(&w->cmd_mutex);
	if (!ret)
		pr_crit("WFWD: scan cancel sent seq=%u\n", payload[0]);
	return ret;
}

/* Fire-and-forget normal command.  wfwdl_tx_normal() already waits for the
 * TX DMA completion, which is how this firmware acknowledges Set commands;
 * EVENT_ID_CMD_RESULT is compiled out on the normal (non-INIT) event path.
 */
static int wfwdl_send_cmd(struct wfwdl *w, u8 cid, const void *payload, u32 len)
{
	int ret;

	mutex_lock(&w->cmd_mutex);
	ret = wfwdl_tx_normal(w, cid, 1, payload, len, NULL);
	mutex_unlock(&w->cmd_mutex);
	if (ret)
		pr_crit("WFWD: cmd 0x%02x failed %d\n", cid, ret);
	return ret;
}

static int wfwdl_cmd_bss_activate(struct wfwdl *w, bool active)
{
	struct wfwdl_cmd_bss_activate cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.active = active ? 1 : 0;
	cmd.network_type = 0;	/* NETWORK_TYPE_AIS */
	cmd.own_mac_index = 0;
	memcpy(cmd.bss_mac, w->mac_addr, ETH_ALEN);
	cmd.bmc_wlan_index = WFWD_BMC_WLAN_INDEX;
	return wfwdl_send_cmd(w, CMD_ID_BSS_ACTIVATE_CTRL, &cmd, sizeof(cmd));
}

/* Vendor cnmChMngrRequestPrivilege(): tune the radio to the target channel
 * before any management frame is handed to the MAC.  Firmware grants the
 * request with EVENT_ID_CH_PRIVILEGE (0x10), which is unsolicited and therefore
 * handled before the scan-sequence filter in the event path.
 */
static int wfwdl_cmd_ch_privilege(struct wfwdl *w, u8 channel)
{
	struct wfwdl_cmd_ch_privilege cmd;

	if (!channel) {
		pr_crit("WFWD: ch privilege skipped: no channel\n");
		return -EINVAL;
	}

	memset(&cmd, 0, sizeof(cmd));
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.token_id = 1;
	cmd.action = CH_ACTION_REQ;
	cmd.primary_channel = channel;
	cmd.rf_sco = CH_SCO_SCN;
	cmd.rf_band = CH_BAND_2G4;
	cmd.rf_channel_width = 0;	/* CW_20_40MHZ */
	cmd.req_type = CH_REQ_TYPE_JOIN;
	cmd.dbdc_band = CH_DBDC_BAND_0;
	cmd.max_interval = AIS_JOIN_CH_REQUEST_INTERVAL;

	reinit_completion(&w->conn.ch_wait);
	if (wfwdl_send_cmd(w, CMD_ID_CH_PRIVILEGE, &cmd, sizeof(cmd)))
		return -EIO;

	pr_crit("WFWD: ch privilege req chan=%u token=%u\n",
		channel, cmd.token_id);
	return 0;
}

static void wfwdl_cmd_ch_privilege_abort(struct wfwdl *w)
{
	struct wfwdl_cmd_ch_privilege cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.token_id = 1;
	cmd.action = CH_ACTION_ABORT;
	cmd.primary_channel = w->conn.channel ? w->conn.channel : 1;
	cmd.rf_sco = CH_SCO_SCN;
	cmd.rf_band = CH_BAND_2G4;
	cmd.req_type = CH_REQ_TYPE_JOIN;
	cmd.dbdc_band = CH_DBDC_BAND_0;
	if (!wfwdl_send_cmd(w, CMD_ID_CH_PRIVILEGE, &cmd, sizeof(cmd)))
		pr_crit("WFWD: ch privilege abort chan=%u\n",
			cmd.primary_channel);
}

static int wfwdl_conn_wait_ch(struct wfwdl *w)
{
	long ret = wait_for_completion_timeout(&w->conn.ch_wait,
						msecs_to_jiffies(CH_GRANT_TIMEOUT_MS));

	return ret ? 0 : -ETIMEDOUT;
}

/* enc_status: ENUM_ENCRYPTION3_KEY_ABSENT (7) before keys are installed,
 * ENUM_ENCRYPTION3_ENABLED (6) afterwards.
 */
static int wfwdl_cmd_set_bss_info(struct wfwdl *w, const u8 *ssid, u8 ssid_len,
				  const u8 *bssid, u8 channel, u8 enc_status)
{
	struct wfwdl_cmd_set_bss_info cmd;
	u8 *rlm = cmd.rlm_param;
	bool ht;
	u16 ap_capab;
	u8 ht_op_info1;

	mutex_lock(&w->cmd_mutex);
	ht = w->conn.ht;
	ap_capab = w->conn.ap_capab;
	ht_op_info1 = w->conn.ht_op_info1;
	mutex_unlock(&w->cmd_mutex);

	memset(&cmd, 0, sizeof(cmd));
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.connection_state = 0;	/* MEDIA_STATE_CONNECTED */
	cmd.op_mode = 0;		/* OP_MODE_INFRASTRUCTURE */
	cmd.ssid_len = min_t(u8, ssid_len, sizeof(cmd.ssid));
	memcpy(cmd.ssid, ssid, cmd.ssid_len);
	memcpy(cmd.bssid, bssid, ETH_ALEN);
	cmd.rate_set = WFWD_RATE_SET_ERP;	/* CCK + OFDM data rates */
	cmd.basic_rate_set = WFWD_BASIC_RATE_CCK;
	cmd.fixed_rate_code = WFWD_RATE_CCK_1M;
	cmd.sta_rec_idx_ap = WFWD_STA_INDEX_AP;
	cmd.non_ht_phy_type = 1;	/* PHY_TYPE_ERP_INDEX: BGN uses short slot */
	cmd.auth_mode = AUTH_MODE_WPA2_PSK;
	cmd.enc_status = enc_status;
	cmd.phy_type_set = 0x13;	/* PHY_TYPE_SET_802_11BGN */
	cmd.bmc_wlan_index = WFWD_BMC_WLAN_INDEX;
	cmd.nss = 1;

	/* rBssRlmParam: struct CMD_SET_BSS_RLM_PARAM (22 bytes).  Vendor
	 * rlmSyncOperationParams() derives these from the BSS descriptor; a
	 * zero-filled blob leaves band/channel/NSS unset in firmware.
	 */
	rlm[0] = WFWD_BSS_INDEX;
	rlm[1] = 1;			/* ENUM_BAND_2G4 */
	rlm[2] = channel;
	rlm[3] = 0;			/* CH_SCO_SCN / 20 MHz */
	if (ht) {
		/* HT20: honour AP HT operation info1 (SCO/STA channel width).
		 * Force 20 MHz for now (we only advertise HT20).
		 */
		rlm[12] = ht_op_info1 & ~WFWD_HT_OP_INFO1_STA_CHNL_WIDTH;
		rlm[12] &= ~WFWD_HT_OP_INFO1_SCO;
	}
	rlm[13] = ap_capab & WLAN_CAPABILITY_SHORT_PREAMBLE ? 1 : 0;
	rlm[14] = ap_capab & WLAN_CAPABILITY_SHORT_SLOT_TIME ? 1 : 0;
	rlm[20] = 1;			/* ucTxNss */
	rlm[21] = 1;			/* ucRxNss */

	return wfwdl_send_cmd(w, CMD_ID_SET_BSS_INFO, &cmd, sizeof(cmd));
}

static int wfwdl_cmd_update_sta(struct wfwdl *w, const u8 *bssid,
				u16 assoc_id, u8 state)
{
	struct wfwdl_cmd_update_sta cmd;
	bool ht;
	u16 ht_cap_info;
	u8 ht_ampdu_param;
	u8 ht_mcs[10];
	u16 ht_ext_cap;
	u32 ht_txbf;
	u8 ht_asel;
	u8 ht_op_info1;

	mutex_lock(&w->cmd_mutex);
	ht = w->conn.ht;
	ht_cap_info = w->conn.ht_cap_info;
	ht_ampdu_param = w->conn.ht_ampdu_param;
	memcpy(ht_mcs, w->conn.ht_mcs, sizeof(ht_mcs));
	ht_ext_cap = w->conn.ht_ext_cap;
	ht_txbf = w->conn.ht_txbf;
	ht_asel = w->conn.ht_asel;
	ht_op_info1 = w->conn.ht_op_info1;
	mutex_unlock(&w->cmd_mutex);

	memset(&cmd, 0, sizeof(cmd));
	cmd.sta_index = WFWD_STA_INDEX_AP;
	cmd.sta_type = 0x41;		/* STA_TYPE_LEGACY_AP */
	memcpy(cmd.mac, bssid, ETH_ALEN);
	cmd.assoc_id = assoc_id;
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.desired_phy_type = 0x13;	/* PHY_TYPE_SET_802_11BGN */
	cmd.desired_rate_set = WFWD_RATE_SET_ERP;
	cmd.basic_rate_set = WFWD_BASIC_RATE_CCK;
	cmd.fixed_rate_code = WFWD_RATE_CCK_1M;
	cmd.sta_state = state;		/* STA_STATE_2/3 */
	cmd.wlan_index = WFWD_WLAN_INDEX;
	cmd.bmc_wlan_index = WTBL_RESERVED_ENTRY;

	if (ht) {
		/* Peer (AP) HT capabilities, clamped to our HT20 1x1 support.
		 * Vendor stores peer HT cap/mcs/ampdu in STA record; firmware rate
		 * control uses them to pick HT MCS rates.
		 */
		cmd.mcs_set = ht_mcs[0] & 0xff;
		cmd.sup_mcs32 = 0;
		memcpy(cmd.rx_mcs, ht_mcs, sizeof(cmd.rx_mcs));
		cmd.rx_mcs[0] &= 0xff;
		memset(cmd.rx_mcs + 1, 0, sizeof(cmd.rx_mcs) - 1);
		cmd.rx_highest_rate = 0;
		cmd.tx_rate_info = WFWD_HT_TX_RATE_INFO;
		cmd.ht_cap_info = ht_cap_info & WFWD_HT_CAP_INFO;
		cmd.ht_ext_cap = ht_ext_cap;
		cmd.tx_beamforming = ht_txbf;
		cmd.ampdu_param = ht_ampdu_param;
		cmd.asel_cap = ht_asel;
		pr_crit("WFWD: HT STA state=%u cap=0x%04x ampdu=0x%02x mcs0=0x%02x op1=0x%02x\n",
			state, cmd.ht_cap_info, cmd.ampdu_param, cmd.mcs_set,
			ht_op_info1);
	}

	return wfwdl_send_cmd(w, CMD_ID_UPDATE_STA_RECORD, &cmd, sizeof(cmd));
}

static int wfwdl_cmd_remove_sta(struct wfwdl *w)
{
	struct wfwdl_cmd_remove_sta cmd;

	cmd.action = 0;
	cmd.sta_index = WFWD_STA_INDEX_AP;
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.reserved = 0;
	return wfwdl_send_cmd(w, CMD_ID_REMOVE_STA_RECORD, &cmd, sizeof(cmd));
}

/* add != 0 installs a key, otherwise the key entry is removed. */
static int wfwdl_cmd_key(struct wfwdl *w, bool add, bool pairwise,
			 u8 key_index, const u8 *peer, const u8 *key,
			 u8 key_len, const u8 *seq, u8 seq_len)
{
	struct wfwdl_cmd_key cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.add_remove = add ? 1 : 0;
	cmd.tx_key = add ? 1 : 0;
	cmd.key_type = pairwise ? 1 : 0;
	cmd.authenticator = 0;
	if (peer)
		memcpy(cmd.peer, peer, ETH_ALEN);
	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.algorithm = CIPHER_SUITE_CCMP;
	cmd.key_id = key_index;
	cmd.key_len = min_t(u8, key_len, sizeof(cmd.key));
	cmd.wlan_index = pairwise ? WFWD_WLAN_INDEX : WFWD_BMC_WLAN_INDEX;
	if (cmd.key_len && key)
		memcpy(cmd.key, key, cmd.key_len);
	if (seq)
		memcpy(cmd.rsc, seq, min_t(u8, seq_len, sizeof(cmd.rsc)));
	return wfwdl_send_cmd(w, CMD_ID_ADD_REMOVE_KEY, &cmd, sizeof(cmd));
}

static int wfwdl_cmd_default_key(struct wfwdl *w, u8 key_index, bool multicast)
{
	struct wfwdl_cmd_default_key cmd;

	cmd.bss_index = WFWD_BSS_INDEX;
	cmd.key_id = key_index;
	cmd.wlan_index = multicast ? WFWD_BMC_WLAN_INDEX : WFWD_WLAN_INDEX;
	cmd.multicast = multicast ? 1 : 0;
	return wfwdl_send_cmd(w, CMD_ID_DEFAULT_KEY_ID, &cmd, sizeof(cmd));
}

/* Minimal 802.11 management frames for the station FSM.  Authentication and
 * association are host-driven MSDUs on this firmware (there are no
 * CMD_ID_AUTH/CMD_ID_ASSOC), so we build the frames ourselves and hand them
 * to the data TX ring. */
static void wfwdl_fill_mgmt_hdr(u8 *buf, u16 fc, const u8 *bssid,
				const u8 *sa)
{
	struct ieee80211_mgmt *mgmt = (struct ieee80211_mgmt *)buf;

	memset(buf, 0, MGMT_HDR_LEN);
	mgmt->frame_control = cpu_to_le16(fc);
	mgmt->duration = cpu_to_le16(0);
	memcpy(mgmt->da, bssid, ETH_ALEN);
	memcpy(mgmt->sa, sa, ETH_ALEN);
	memcpy(mgmt->bssid, bssid, ETH_ALEN);
	mgmt->seq_ctrl = 0;
}

/* Open-system authentication: transaction 1 then 3. */
static u32 wfwdl_build_auth(u8 *buf, const u8 *bssid, const u8 *sa,
			    u16 transaction)
{
	struct ieee80211_mgmt *mgmt = (struct ieee80211_mgmt *)buf;

	wfwdl_fill_mgmt_hdr(buf,
			    IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_AUTH,
			    bssid, sa);
	mgmt->u.auth.auth_alg = cpu_to_le16(WLAN_AUTH_ALG_OPEN_SYSTEM);
	mgmt->u.auth.auth_transaction = cpu_to_le16(transaction);
	mgmt->u.auth.status_code = 0;
	return AUTH_HDR_LEN;
}

/* Directed probe request through the same manual MMPDU TX path as auth.
 * DA and BSSID are the target AP so only that AP is expected to answer;
 * SSID + supported rates are enough for a normal AP to reply.  This is a
 * temporary diagnostic used to tell "TX never reaches the air" apart from
 * "auth-specific firmware/WTBL state is blocking us".
 */
static u32 wfwdl_build_probe_req(u8 *buf, const u8 *bssid, const u8 *sa,
				 const u8 *ssid, u8 ssid_len)
{
	static const u8 rates[] = { 0x82, 0x84, 0x8b, 0x96, 0x24, 0x30, 0x48, 0x6c };
	u8 *p = buf + MGMT_HDR_LEN;

	/* Address 1 of a Probe Request may be the target BSSID.  Keep it
	 * unicast so the frame is not routed as a BMC MSDU (which would need
	 * the BMC/No-ACK TXD flags) and so only the selected AP can answer.
	 */
	wfwdl_fill_mgmt_hdr(buf,
			    IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_PROBE_REQ,
			    bssid, sa);
	p[0] = WLAN_EID_SSID;
	p[1] = ssid_len;
	memcpy(p + 2, ssid, ssid_len);
	p += 2 + ssid_len;
	p[0] = WLAN_EID_SUPP_RATES;
	p[1] = sizeof(rates);
	memcpy(p + 2, rates, sizeof(rates));
	p += 2 + sizeof(rates);
	return p - buf;
}

/* Temporary AXI data-path diagnostic.  This is an 802.3 ARP request, so the
 * firmware header-translation path is exercised instead of the manual MMPDU
 * path used by auth/probe.  A unicast Ethernet destination keeps it out of
 * the BMC/No-ACK branch; the ARP payload still identifies it unambiguously
 * to a sniffer. */
struct wfwdl_arp_probe {
	struct ethhdr eth;
	struct arphdr arp;
	u8 sha[ETH_ALEN];
	u32 sip;
	u8 tha[ETH_ALEN];
	u32 tip;
} __packed;

static u32 wfwdl_build_arp_probe(u8 *buf, const u8 *sa, const u8 *da)
{
	struct wfwdl_arp_probe *arp = (struct wfwdl_arp_probe *)buf;

	memset(arp, 0, sizeof(*arp));
	memcpy(arp->eth.h_dest, da, ETH_ALEN);
	memcpy(arp->eth.h_source, sa, ETH_ALEN);
	arp->eth.h_proto = htons(ETH_P_ARP);
	arp->arp.ar_hrd = htons(ARPHRD_ETHER);
	arp->arp.ar_pro = htons(ETH_P_IP);
	arp->arp.ar_hln = ETH_ALEN;
	arp->arp.ar_pln = 4;
	arp->arp.ar_op = htons(ARPOP_REQUEST);
	memcpy(arp->sha, sa, ETH_ALEN);
	arp->sip = htonl(0x0a000001);
	memcpy(arp->tha, da, ETH_ALEN);
	arp->tip = htonl(0x0a000002);
	return sizeof(*arp);
}

/* The RSN/WPA IE blob is built by wpa_supplicant and passed in sme->ie.
 * An (Re)Association Request must also carry the SSID and the supported
 * rates; a frame with only the RSN IE is rejected by APs (hostapd returns
 * status 1 Unspecified Failure).  mac80211 adds these, which is why the
 * softmac path associated but the host-composed one did not.
 *
 * We also advertise an HT20 (1x1, SGI20, MCS0-7) capability so the AP can
 * negotiate 11n rates.  The full STA-record HT fields are filled from the
 * AP's assoc-response HT IEs after association succeeds.
 */
static u32 wfwdl_build_assoc_req(u8 *buf, const u8 *bssid, const u8 *sa,
				 u16 capability, const u8 *ssid, u8 ssid_len,
				 const u8 *ie, u32 ie_len)
{
	static const u8 rates[] = {
		0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
	};	/* 1, 2, 5.5, 11, 6, 9, 12, 18 Mbps (basic bits) */
	static const u8 ext_rates[] = {
		0x30, 0x48, 0x60, 0x6c,
	};	/* 24, 36, 48, 54 Mbps */
	u8 *p = buf + MGMT_HDR_LEN;

	wfwdl_fill_mgmt_hdr(buf,
			    IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_ASSOC_REQ,
			    bssid, sa);
	put_le16(p, capability);
	put_le16(p + 2, 10);	/* listen interval */
	p += 4;

	/* SSID is mandatory in (Re)Association Request. */
	*p++ = 0;		/* WLAN_EID_SSID */
	*p++ = ssid_len;
	memcpy(p, ssid, ssid_len);
	p += ssid_len;

	*p++ = 1;		/* WLAN_EID_SUPP_RATES */
	*p++ = sizeof(rates);
	memcpy(p, rates, sizeof(rates));
	p += sizeof(rates);

	*p++ = 50;		/* WLAN_EID_EXT_SUPP_RATES */
	*p++ = sizeof(ext_rates);
	memcpy(p, ext_rates, sizeof(ext_rates));
	p += sizeof(ext_rates);

	if (wfwdl_ht) {
		/* HT Capabilities (802.11n, HT20 1x1).  Experimental: off by
		 * default until AP negotiation and firmware rate control are
		 * validated on hardware.
		 */
		*p++ = WLAN_EID_HT_CAPABILITY;
		*p++ = 26;
		put_unaligned_le16(WFWD_HT_CAP_INFO, p);
		p += 2;
		*p++ = WFWD_HT_AMPDU_PARAM;
		memset(p, 0, 16);
		p[0] = 0xff;			/* Rx MCS 0-7 */
		put_unaligned_le32(WFWD_HT_TX_RATE_INFO, p + 12);
		p += 16;
		put_unaligned_le16(0, p);
		p += 2;
		put_unaligned_le32(0, p);
		p += 4;
		*p++ = 0;
	}

	if (ie_len) {
		memcpy(p, ie, ie_len);
		p += ie_len;
	}
	return p - buf;
}

/* Report the final MLME state to cfg80211.  The IE buffers are consumed here
 * so the next association starts with a clean copy of the supplicant data.
 */
static void wfwdl_conn_finish(struct wfwdl *w, u16 status, bool timedout,
			      enum nl80211_timeout_reason reason)
{
	struct net_device *ndev = w->ndev;
	u8 bssid[ETH_ALEN];
	u8 *req_ie, *resp_ie;
	size_t req_len, resp_len;
	bool success;

	if (!ndev)
		return;
	success = !timedout && status == WLAN_STATUS_SUCCESS;

	mutex_lock(&w->cmd_mutex);
	memcpy(bssid, w->conn.bssid, ETH_ALEN);
	req_ie = w->conn.ie;
	req_len = w->conn.ie_len;
	resp_ie = w->conn.resp_ie;
	resp_len = w->conn.resp_ie_len;
	w->conn.ie = NULL;
	w->conn.ie_len = 0;
	w->conn.resp_ie = NULL;
	w->conn.resp_ie_len = 0;
	w->conn.ht = false;
	w->conn.ht_cap_info = 0;
	w->conn.ht_op_info1 = 0;
	w->conn.ap_capab = 0;
	WRITE_ONCE(w->conn.state, 0);
	WRITE_ONCE(w->associated, success);
	mutex_unlock(&w->cmd_mutex);

	/* Bring the netdev up before telling cfg80211 the association
	 * succeeded: wpa_supplicant answers M1 as soon as it sees the connect
	 * event, and the frame must not hit a stopped queue or a carrier-down
	 * device.
	 */
	if (success) {
		netif_carrier_on(ndev);
		netif_start_queue(ndev);
	}

	if (timedout)
		cfg80211_connect_timeout(ndev, bssid, req_ie, req_len,
					 GFP_KERNEL, reason);
	else
		cfg80211_connect_result(ndev, bssid, req_ie, req_len,
					resp_ie, resp_len, status, GFP_KERNEL);

	if (!success) {
		netif_stop_queue(ndev);
		netif_carrier_off(ndev);
	}
	kfree(req_ie);
	kfree(resp_ie);
	pr_crit("WFWD: connect %s status=%u timeout=%d reason=%d\n",
		success ? "complete" : "failed", status, timedout, reason);
}

static int wfwdl_conn_wait(struct wfwdl *w)
{
	long ret = wait_for_completion_timeout(&w->conn.wait,
					msecs_to_jiffies(CONN_WAIT_TIMEOUT_MS));

	return ret ? 0 : -ETIMEDOUT;
}

static u16 wfwdl_conn_status(struct wfwdl *w)
{
	u16 status;

	mutex_lock(&w->cmd_mutex);
	status = w->conn.resp_status;
	mutex_unlock(&w->cmd_mutex);
	return status;
}

static const u8 *wfwdl_find_ie(u8 eid, const u8 *ies, size_t ies_len)
{
	size_t i = 0;

	while (i + 2 <= ies_len) {
		u8 id = ies[i];
		u8 elen = ies[i + 1];

		if (i + 2 + elen > ies_len)
			return NULL;
		if (id == eid)
			return ies + i;
		i += 2 + elen;
	}
	return NULL;
}

static void wfwdl_parse_assoc_ht(struct wfwdl *w, const u8 *ies, size_t ies_len)
{
	const u8 *ie;

	w->conn.ht = false;
	w->conn.ht_cap_info = 0;
	w->conn.ht_ampdu_param = 0;
	memset(w->conn.ht_mcs, 0, sizeof(w->conn.ht_mcs));
	w->conn.ht_ext_cap = 0;
	w->conn.ht_txbf = 0;
	w->conn.ht_asel = 0;
	w->conn.ht_op_info1 = 0;

	ie = wfwdl_find_ie(WLAN_EID_HT_CAPABILITY, ies, ies_len);
	if (ie && ie[1] >= 26) {
		const u8 *p = ie + 2;

		w->conn.ht = true;
		w->conn.ht_cap_info = get_unaligned_le16(p);
		w->conn.ht_ampdu_param = p[2];
		memcpy(w->conn.ht_mcs, p + 3, 10);
		w->conn.ht_ext_cap = get_unaligned_le16(p + 19);
		w->conn.ht_txbf = get_unaligned_le32(p + 21);
		w->conn.ht_asel = p[25];
	}

	ie = wfwdl_find_ie(WLAN_EID_HT_OPERATION, ies, ies_len);
	if (ie && ie[1] >= 22) {
		/* struct IE_HT_OP: primary chan(1)+info1(1)+info2(2)+info3(2)+mcs[16] */
		w->conn.ht_op_info1 = ie[2 + 1];
	}
	pr_crit("WFWD: assoc HT %s cap=0x%04x ampdu=0x%02x mcs0=0x%02x op1=0x%02x ies=%zu\n",
		w->conn.ht ? "yes" : "no", w->conn.ht_cap_info,
		w->conn.ht_ampdu_param, w->conn.ht_mcs[0], w->conn.ht_op_info1,
		ies_len);
}

/* Authentication/association responses arrive as ordinary management frames.
 * Only accept the response matching the current FSM step.
 */
static void wfwdl_handle_mgmt_response(struct wfwdl *w, const u8 *frame,
				       u16 len)
{
	const struct ieee80211_mgmt *mgmt = (const struct ieee80211_mgmt *)frame;
	u16 fc, stype, status, transaction, next_state = 0, aid;
	bool notify = false;

	if (len < MGMT_HDR_LEN + 6)
		return;
	fc = le16_to_cpu(mgmt->frame_control);
	if ((fc & IEEE80211_FCTL_FTYPE) != IEEE80211_FTYPE_MGMT)
		return;
	stype = fc & IEEE80211_FCTL_STYPE;

	mutex_lock(&w->cmd_mutex);
	switch (stype) {
	case IEEE80211_STYPE_AUTH:
		transaction = le16_to_cpu(mgmt->u.auth.auth_transaction);
		if (w->conn.state == 1 && transaction == 2)
			next_state = 2;
		else if (w->conn.state == 2 && transaction == 4)
			next_state = 3;
		else
			break;
		status = le16_to_cpu(mgmt->u.auth.status_code);
		w->conn.resp_status = min_t(u16, status, U8_MAX);
		WRITE_ONCE(w->conn.state, status ? 0 : next_state);
		notify = true;
		break;
	case IEEE80211_STYPE_ASSOC_RESP:
		if (w->conn.state != 3)
			break;
		status = le16_to_cpu(mgmt->u.assoc_resp.status_code);
		aid = le16_to_cpu(mgmt->u.assoc_resp.aid) & 0x3fff;
		w->conn.ap_capab = le16_to_cpu(mgmt->u.assoc_resp.capab_info);
		w->conn.resp_status = min_t(u16, status, U8_MAX);
		w->conn.assoc_id = status ? 0 : aid;
		kfree(w->conn.resp_ie);
		w->conn.resp_ie = NULL;
		w->conn.resp_ie_len = 0;
		if (status || len <= MGMT_HDR_LEN + 6) {
			wfwdl_parse_assoc_ht(w, NULL, 0);
		} else {
			w->conn.resp_ie = kmemdup(frame + MGMT_HDR_LEN + 6,
						  len - MGMT_HDR_LEN - 6,
						  GFP_ATOMIC);
			if (w->conn.resp_ie)
				w->conn.resp_ie_len = len - MGMT_HDR_LEN - 6;
			wfwdl_parse_assoc_ht(w, frame + MGMT_HDR_LEN + 6,
					     len - MGMT_HDR_LEN - 6);
		}
		WRITE_ONCE(w->conn.state, status ? 0 : 4);
		notify = true;
		break;
	default:
		break;
	}
	mutex_unlock(&w->cmd_mutex);

	if (notify)
		complete(&w->conn.wait);
}

static void wfwdl_conn_work(struct work_struct *work)
{
	struct wfwdl *w = container_of(work, struct wfwdl, conn.work);
	u8 bssid[ETH_ALEN], ssid[32], frame[1024];
	u8 ssid_len;
	u16 capability, status = 0;
	u32 len;
	bool timedout = false;
	enum nl80211_timeout_reason reason = NL80211_TIMEOUT_AUTH;

	if (!w->ndev)
		return;

	mutex_lock(&w->cmd_mutex);
	memcpy(bssid, w->conn.bssid, ETH_ALEN);
	memcpy(ssid, w->conn.ssid, sizeof(ssid));
	ssid_len = w->conn.ssid_len;
	capability = w->conn.capability;
	mutex_unlock(&w->cmd_mutex);

	if (wfwdl_cmd_bss_activate(w, true))
		goto fail;
	if (wfwdl_cmd_ch_privilege(w, w->conn.channel))
		goto fail;
	if (wfwdl_conn_wait_ch(w)) {
		pr_crit("WFWD: ch privilege grant timeout chan=%u\n",
			w->conn.channel);
		goto fail;
	}
	if (wfwdl_cmd_set_bss_info(w, ssid, ssid_len, bssid, w->conn.channel,
				   ENCRYPTION_CCMP_KEY_ABSENT) ||
	    wfwdl_cmd_update_sta(w, bssid, 0, 0 /* STA_STATE_1 */))
		goto fail;

	if (wfwdl_diag_probe) {
		/* Independent data-path check: send an ARP request through the
		 * normal 802.3 -> 802.11 header-translation path.  If this frame
		 * is visible over the air while the MMPDU probe/auth frames are
		 * not, the common TX/RF path works and the bug is in the
		 * management TXD/append path. */
		len = wfwdl_build_arp_probe(frame, w->mac_addr, bssid);
		if (wfwdl_tx_data_frame(w, frame, len, false, false, NULL))
			pr_crit("WFWD: DATA_TEST send failed len=%u\n", len);
		else
			pr_crit("WFWD: DATA_TEST sent len=%u sa=%pM da=%pM chan=%u\n",
				len, w->mac_addr, bssid, w->conn.channel);

		/* Probe the AP through the exact same manual MMPDU TX path used
		 * for auth.  A response proves the frame reaches the air and
		 * isolates the failure to auth-specific firmware state. */
		{
			long probe_ret;

			reinit_completion(&w->conn.probe_wait);
			WRITE_ONCE(w->conn.probe_pending, true);
			len = wfwdl_build_probe_req(frame, bssid, w->mac_addr,
						    ssid, ssid_len);
			if (wfwdl_tx_data_frame(w, frame, len, true, false, NULL))
				pr_crit("WFWD: PROBE_TEST send failed\n");
			else {
				probe_ret = wait_for_completion_timeout(
					&w->conn.probe_wait,
					msecs_to_jiffies(PROBE_WAIT_TIMEOUT_MS));
				if (probe_ret)
					pr_crit("WFWD: PROBE_TEST response "
						"received (TX path works)\n");
				else
					pr_crit("WFWD: PROBE_TEST no response "
						"(TX path or RF problem)\n");
			}
			WRITE_ONCE(w->conn.probe_pending, false);
		}
	}

	/* Authentication transaction 1 -> response 2. */
	reinit_completion(&w->conn.wait);
	mutex_lock(&w->cmd_mutex);
	w->conn.resp_status = 0;
	WRITE_ONCE(w->conn.state, 1);
	mutex_unlock(&w->cmd_mutex);
	len = wfwdl_build_auth(frame, bssid, w->mac_addr, 1);
	if (wfwdl_tx_data_frame(w, frame, len, true, false, NULL))
		goto fail;
	if (wfwdl_conn_wait(w)) {
		timedout = true;
		goto fail;
	}
	if (wfwdl_conn_status(w))
		goto fail_status;

	/* Open-system authentication is a two-frame exchange: request
	 * (transaction 1) -> response (transaction 2).  Transactions 3/4 are
	 * a legacy Shared Key artefact; many APs (including the Redmi
	 * hotspot) stop after the transaction-2 success and never answer a
	 * transaction 3, which used to make the whole connect time out.
	 * mac80211 goes straight to association here, so do the same.
	 */
	reason = NL80211_TIMEOUT_ASSOC;
	if (wfwdl_cmd_update_sta(w, bssid, 0, 1 /* STA_STATE_2 */))
		goto fail;

	/* Association request -> response. */
	reinit_completion(&w->conn.wait);
	mutex_lock(&w->cmd_mutex);
	w->conn.resp_status = 0;
	WRITE_ONCE(w->conn.state, 3);
	mutex_unlock(&w->cmd_mutex);
	len = wfwdl_build_assoc_req(frame, bssid, w->mac_addr, capability,
				    ssid, ssid_len, w->conn.ie,
				    w->conn.ie_len);
	if (wfwdl_tx_data_frame(w, frame, len, true, false, NULL))
		goto fail;
	if (wfwdl_conn_wait(w)) {
		timedout = true;
		goto fail;
	}
	if (wfwdl_conn_status(w))
		goto fail_status;

	mutex_lock(&w->cmd_mutex);
	status = w->conn.resp_status;
	len = w->conn.assoc_id;
	mutex_unlock(&w->cmd_mutex);
	if (wfwdl_cmd_update_sta(w, bssid, len, 2 /* STA_STATE_3 */))
		goto fail;
	/* Refresh BSS RLM/protection now that AP HT operation/capability are known. */
	if (wfwdl_cmd_set_bss_info(w, ssid, ssid_len, bssid, w->conn.channel,
				   ENCRYPTION_CCMP_KEY_ABSENT))
		goto fail;

	wfwdl_conn_finish(w, 0, false, reason);
	return;

fail_status:
	status = wfwdl_conn_status(w);
fail:
	/* Command/TX failures are local errors, not a successful association. */
	if (!timedout && !status)
		status = WLAN_STATUS_UNSPECIFIED_FAILURE;
	wfwdl_cmd_remove_sta(w);
	wfwdl_cmd_bss_activate(w, false);
	wfwdl_conn_finish(w, status, timedout, reason);
}

static void wfwdl_disconn_work(struct work_struct *work)
{
	struct wfwdl *w = container_of(work, struct wfwdl, disconn_work);
	u16 reason;
	bool was_up;

	cancel_work_sync(&w->conn.work);
	mutex_lock(&w->cmd_mutex);
	was_up = READ_ONCE(w->associated);
	WRITE_ONCE(w->associated, false);
	reason = w->disconnect_reason;
	WRITE_ONCE(w->conn.state, 0);
	mutex_unlock(&w->cmd_mutex);
	if (!w->ndev)
		return;

	/* Release the STA channel privilege granted during connect so the
	 * firmware can hop channels again for the next scan.
	 */
	wfwdl_cmd_ch_privilege_abort(w);
	wfwdl_cmd_remove_sta(w);
	wfwdl_cmd_bss_activate(w, false);
	mutex_lock(&w->cmd_mutex);
	w->key_pairwise = false;
	w->key_group = false;
	mutex_unlock(&w->cmd_mutex);
	if (!was_up)
		return;

	netif_stop_queue(w->ndev);
	netif_carrier_off(w->ndev);
	cfg80211_disconnected(w->ndev, reason, NULL, 0, true, GFP_KERNEL);
	pr_crit("WFWD: disconnected reason=%u\n", reason);
}

static void wfwdl_scan_finish(struct wfwdl *w)
{
	struct cfg80211_scan_request *req;
	struct cfg80211_scan_info info = { 0 };
	u8 seq;

	mutex_lock(&w->scan_mutex);
	req = w->scan_request;
	w->scan_request = NULL;
	seq = w->scan_seq;
	w->scan_seq = 0;
	info.aborted = w->scan_aborted || w->scan_failed;
	mutex_unlock(&w->scan_mutex);

	if (!req)
		return;
	if (seq)
		pr_crit("WFWD: scan done seq=%u aborted=%d\n", seq,
			info.aborted);
#if 0 /* fullmac driver: softmac disabled */
	if (w->softmac_scan_hw) {
		w->softmac_scan_hw = false;
		w->softmac_hw_scan_req = NULL;
		ieee80211_scan_completed(w->hw, &info);
		return;
	}
#endif
	cfg80211_scan_done(req, &info);
}

static void wfwdl_scan_work(struct work_struct *work)
{
	struct wfwdl *w = container_of(work, struct wfwdl, scan_work);
	struct cfg80211_scan_request *req;
	u8 seq = 0;
	long ret;
	int err;

	mutex_lock(&w->scan_mutex);
	req = w->scan_request;
	if (!req || w->removing) {
		mutex_unlock(&w->scan_mutex);
		return;
	}
	if (w->scan_aborted) {
		mutex_unlock(&w->scan_mutex);
		wfwdl_scan_finish(w);
		return;
	}
	w->scan_done = false;
	w->scan_failed = false;
	w->scan_aborted = false;
	w->scan_seq = w->seq;
	reinit_completion(&w->scan_wait);
	mutex_unlock(&w->scan_mutex);

	err = wfwdl_send_scan_request(w, req, &seq);
	if (err) {
		pr_crit("WFWD: scan command failed %d\n", err);
		mutex_lock(&w->scan_mutex);
		w->scan_failed = true;
		mutex_unlock(&w->scan_mutex);
		complete(&w->scan_wait);
	}

	ret = wait_for_completion_timeout(&w->scan_wait,
					  msecs_to_jiffies(SCAN_WAIT_TIMEOUT_MS));
	if (!ret) {
		pr_crit("WFWD: scan timeout seq=%u\n", seq);
		mutex_lock(&w->scan_mutex);
		w->scan_failed = true;
		mutex_unlock(&w->scan_mutex);
	}
	wfwdl_scan_finish(w);
}

static struct ieee80211_channel *wfwdl_find_channel(struct wfwdl *w, u8 chan)
{
	enum nl80211_band band = (chan <= 14) ? NL80211_BAND_2GHZ : NL80211_BAND_5GHZ;
	int freq = ieee80211_channel_to_frequency(chan, band);
	int i;

#if 0 /* fullmac driver: softmac disabled */
	if (w->hw) {
		if (band == NL80211_BAND_2GHZ) {
			for (i = 0; i < ARRAY_SIZE(w->softmac_channels); i++)
				if (w->softmac_channels[i].center_freq == freq)
					return &w->softmac_channels[i];
		} else {
			for (i = 0; i < ARRAY_SIZE(w->softmac_channels_5g); i++)
				if (w->softmac_channels_5g[i].center_freq == freq)
					return &w->softmac_channels_5g[i];
		}
		return NULL;
	}
#endif
	{
		struct wfwdl_wiphy_priv *priv = wiphy_priv(w->wiphy);

		if (band == NL80211_BAND_2GHZ) {
			for (i = 0; i < ARRAY_SIZE(priv->channels); i++)
				if (priv->channels[i].center_freq == freq)
					return &priv->channels[i];
		} else {
			for (i = 0; i < ARRAY_SIZE(priv->channels_5g); i++)
				if (priv->channels_5g[i].center_freq == freq)
					return &priv->channels_5g[i];
		}
	}
	return NULL;
}

/* Bounded RX debug: print the first few buffers and then periodically so a
 * busy scan does not flood the serial console. */
static bool wfwdl_dbg_tick(u32 *cnt)
{
	u32 n = ++(*cnt);

	return n <= 32 || !(n % 32);
}

static void wfwdl_report_bss(struct wfwdl *w, const u8 *buf, u16 rx_len)
{
	u8 frame[1024] __aligned(4);
	struct ieee80211_mgmt *mgmt = (struct ieee80211_mgmt *)frame;
	struct cfg80211_inform_bss info;
	struct ieee80211_channel *chan;
	struct cfg80211_bss *bss = NULL;
	u16 pkt_type, group_vld;
	u16 frame_len = 0, off = 0;
	u8 chan_num = 0;

	memset(frame, 0, sizeof(frame));
	pkt_type = buf[2] | (buf[3] << 8);
	group_vld = (pkt_type & RX_STATUS_GROUP_VLD_MASK) >>
		    RX_STATUS_GROUP_VLD_SHIFT;

	if ((pkt_type & SW_PKT_TYPE_MASK) != SW_PKT_TYPE_FRAME)
		goto out;
	if ((buf[10] | (buf[11] << 8)) & RX_STATUS_FCS_ERROR)
		goto out;
	if (rx_len < 16)
		goto out;

	off = 16;
	if (group_vld & BIT(3))
		off += 16;	/* HW_MAC_RX_STS_GROUP_4 = 16 bytes */
	if (group_vld & BIT(0))
		off += 16;	/* group 1 */
	if (group_vld & BIT(1))
		off += 8;	/* group 2 */
	if (group_vld & BIT(2))
		off += 24;	/* group 3 */
	if (buf[6] & RX_STATUS_HEADER_OFFSET)
		off += 2;
	if (off >= rx_len)
		goto out;

	frame_len = rx_len - off;
	/* struct ieee80211_mgmt ends at the fixed header; beacons carry IEs
	 * well past sizeof(*mgmt), so copy into a larger aligned buffer.
	 */
	if (frame_len < 24 + 12 || frame_len > sizeof(frame))
		goto out;

	/* HAL_RX_STATUS_GET_CHNL_NUM(): ucChanFreq is offset by
	 * HW_CHNL_NUM_MAX_4G_5G above 2.4 GHz.
	 */
	chan_num = buf[5];
	if (chan_num > HW_CHNL_NUM_MAX_4G_5G)
		chan_num -= HW_CHNL_NUM_MAX_4G_5G;
	chan = wfwdl_find_channel(w, chan_num);
	if (!chan)
		goto out;

	memcpy(frame, buf + off, frame_len);
	if ((le16_to_cpu(mgmt->frame_control) & IEEE80211_FCTL_FTYPE) !=
	    IEEE80211_FTYPE_MGMT)
		goto out;
	if (mgmt->frame_control &
	    cpu_to_le16(IEEE80211_FCTL_FROMDS | IEEE80211_FCTL_TODS))
		goto out;

	switch (le16_to_cpu(mgmt->frame_control) & IEEE80211_FCTL_STYPE) {
	case IEEE80211_STYPE_BEACON:
	case IEEE80211_STYPE_PROBE_RESP:
		break;
	default:
		goto out;
	}

	memset(&info, 0, sizeof(info));
	info.chan = chan;
	info.signal = -5500;	/* mBm; RXD RSSI parsing is not done yet */
	info.boottime_ns = ktime_get_boottime_ns();
	bss = cfg80211_inform_bss_frame_data(w->wiphy, &info, mgmt,
					     frame_len, GFP_KERNEL);

out:
	if (bss)
		cfg80211_put_bss(w->wiphy, bss);
}

#if 0 /* fullmac driver: softmac disabled */
/* Hand a raw 802.11 frame (management or already-decrypted data) to mac80211.
 * The firmware RXD gives us only a coarse channel number and no RSSI/rate yet.
 */
static void wfwdl_softmac_rx(struct wfwdl *w, const u8 *frame, u16 len,
			     const struct wfwdl_rx_info *ri)
{
	struct ieee80211_rx_status *status;
	struct sk_buff *skb;

	/* mac80211 sets local->started before calling .start(), and rx.c warns
	 * (and drops frames) if RX arrives before that.  The firmware poll loop
	 * can deliver frames as soon as FWDL finishes, which may be before
	 * wlan0 is brought up.  Gate delivery on our own .start()/stop() state.
	 */
	if (!READ_ONCE(w->softmac_started) || !w->hw || !len ||
	    ri->fcs_error || (ri->sec_mode && ri->icv_error))
		return;

	/* The vendor FSM advances the WTBL entry to STA_STATE_2 after a
	 * successful auth exchange, before sending the association request.
	 * mac80211 has no driver callback for that boundary, so detect the AP's
	 * auth response here.
	 */
	if (len >= MGMT_HDR_LEN + 6 && w->softmac_sta_added &&
	    w->softmac_fw_sta_state == 0) {
		const struct ieee80211_mgmt *mgmt =
			(const struct ieee80211_mgmt *)frame;
		u16 transaction;

		if (ieee80211_is_auth(mgmt->frame_control) &&
		    !memcmp(mgmt->sa, w->softmac_bssid, ETH_ALEN) &&
		    !le16_to_cpu(mgmt->u.auth.status_code)) {
			transaction = le16_to_cpu(mgmt->u.auth.auth_transaction);
			if (transaction == 2 || transaction == 4) {
				if (!wfwdl_cmd_update_sta(w, w->softmac_bssid,
							  0, 1))
					w->softmac_fw_sta_state = 1;
			}
		}
	}

	skb = dev_alloc_skb(len + NET_IP_ALIGN);
	if (!skb)
		return;
	skb_reserve(skb, NET_IP_ALIGN);
	memcpy(skb_put(skb, len), frame, len);
	if (w->ndev)
		skb->dev = w->ndev;

	if (len >= 32 && ieee80211_is_data(((struct ieee80211_hdr *)frame)->frame_control)) {
		const struct ieee80211_hdr *hdr = (const struct ieee80211_hdr *)frame;
		u16 fc = le16_to_cpu(hdr->frame_control);
		u16 hlen = ieee80211_hdrlen(fc);
		if (hlen + 8 <= len && frame[hlen] == 0xaa &&
		    frame[hlen + 1] == 0xaa && frame[hlen + 2] == 0x03 &&
		    frame[hlen + 6] == 0x88 && frame[hlen + 7] == 0x8e)
			pr_crit("WFWD: EAPOL RX len=%u sec=%u dec=%d\n",
				len, ri->sec_mode, ri->sec_mode != 0);
	}

	status = IEEE80211_SKB_RXCB(skb);
	memset(status, 0, sizeof(*status));
	status->band = (ri->chan <= 14) ? NL80211_BAND_2GHZ : NL80211_BAND_5GHZ;
	status->freq = ieee80211_channel_to_frequency(ri->chan, status->band);
	status->signal = -55;
	status->rate_idx = 0;
	status->boottime_ns = ktime_get_boottime_ns();
	/* Firmware decrypted the frame and removed the CCMP header/MIC. */
	if (ri->sec_mode)
		status->flag = RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED;

	ieee80211_rx_irqsafe(w->hw, skb);
}
#endif

/* Convert a decrypted 802.11 data frame (or an already translated 802.3
 * frame) into an skb and hand it to the stack.  Only the common infrastructure
 * three-address form is handled; A-MSDU and mesh/WDS corner cases are dropped.
 */
static void wfwdl_rx_data(struct wfwdl *w, const u8 *frame, u16 len,
			  const struct wfwdl_rx_info *ri)
{
	struct net_device *ndev = w->ndev;
	struct sk_buff *skb;
	const u8 *dst, *src, *payload;
	u8 *eth;
	u16 fc, stype, hdr_len, payload_len, ethertype;

	if (!ndev || len < ETH_HLEN)
		return;
	if (ri->fcs_error || (ri->sec_mode && ri->icv_error))
		return;

	if (ri->hdr_translated) {
		skb = dev_alloc_skb(len + NET_IP_ALIGN);
		if (!skb)
			return;
		skb_reserve(skb, NET_IP_ALIGN);
		memcpy(skb_put(skb, len), frame, len);
		goto deliver;
	}

	if (len < 24 + 8)
		return;
	fc = get_unaligned_le16(frame);
	stype = fc & IEEE80211_FCTL_STYPE;
	hdr_len = 24;
	if (stype == IEEE80211_STYPE_QOS_DATA)
		hdr_len += 2;
	if ((fc & IEEE80211_FCTL_TODS) && (fc & IEEE80211_FCTL_FROMDS))
		hdr_len += 6;	/* 4-address */
	if (len < hdr_len + 8)
		return;

	/* LLC/SNAP: aa aa 03 00 00 00 <ethertype> */
	if (frame[hdr_len] != 0xaa || frame[hdr_len + 1] != 0xaa ||
	    frame[hdr_len + 2] != 0x03 || frame[hdr_len + 3] ||
	    frame[hdr_len + 4] || frame[hdr_len + 5])
		return;
	ethertype = (frame[hdr_len + 6] << 8) | frame[hdr_len + 7];
	payload = frame + hdr_len + 8;
	payload_len = len - hdr_len - 8;

	if ((fc & IEEE80211_FCTL_FROMDS) && !(fc & IEEE80211_FCTL_TODS)) {
		dst = frame + 4;	/* Addr1 (RA) */
		src = frame + 16;	/* Addr3 (SA) */
	} else if ((fc & IEEE80211_FCTL_TODS) &&
		   !(fc & IEEE80211_FCTL_FROMDS)) {
		dst = frame + 16;	/* Addr3 (DA) */
		src = frame + 10;	/* Addr2 (SA) */
	} else if ((fc & IEEE80211_FCTL_TODS) &&
		   (fc & IEEE80211_FCTL_FROMDS)) {
		dst = frame + 16;	/* Addr3 (DA) */
		src = frame + 24;	/* Addr4 (SA) */
	} else {
		dst = frame + 4;
		src = frame + 10;
	}

	skb = dev_alloc_skb(ETH_HLEN + payload_len + NET_IP_ALIGN);
	if (!skb)
		return;
	skb_reserve(skb, NET_IP_ALIGN);
	eth = skb_put(skb, ETH_HLEN + payload_len);
	memcpy(eth, dst, ETH_ALEN);
	memcpy(eth + ETH_ALEN, src, ETH_ALEN);
	eth[12] = ethertype >> 8;
	eth[13] = ethertype & 0xff;
	memcpy(eth + ETH_HLEN, payload, payload_len);

deliver:
	skb->dev = ndev;
	skb->protocol = eth_type_trans(skb, ndev);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += len;
	netif_rx(skb);
}

/* Beacons/probe responses feed cfg80211, auth/assoc responses drive the FSM,
 * and data frames go to the netdev.  Both RX rings can carry any of these.
 */
static void wfwdl_handle_rx_frame(struct wfwdl *w, const u8 *buf, u16 rx_len)
{
	static u32 dbg_probe;
	u8 frame[1536] __aligned(4);
	struct wfwdl_rx_info ri;
	u16 fc, stype;

	if (wfwdl_copy_rx_frame(buf, rx_len, frame, sizeof(frame), &ri))
		return;
	if (ri.fcs_error)
		return;

#if 0 /* fullmac driver: softmac disabled */
	if (w->hw) {
		/* mac80211 needs 802.11 frames.  Firmware sometimes delivers data
		 * as header-translated 802.3 (common for EAPOL); reconstruct a
		 * minimal 802.11 data frame so the 4-way handshake can complete.
		 */
		if (ri.hdr_translated) {
			u8 dot11[384];
			struct ieee80211_hdr *hdr11 = (struct ieee80211_hdr *)dot11;
			u16 ethertype;
			u32 payload_len;

			if (ri.len < ETH_HLEN || ri.len - ETH_HLEN + 32 > sizeof(dot11))
				return;
			ethertype = (frame[12] << 8) | frame[13];
			payload_len = ri.len - ETH_HLEN;
			memset(hdr11, 0, 24);
			hdr11->frame_control =
				cpu_to_le16(IEEE80211_FTYPE_DATA |
					    IEEE80211_STYPE_DATA |
					    IEEE80211_FCTL_FROMDS);
			memcpy(hdr11->addr1, frame, ETH_ALEN);		/* DA */
			memcpy(hdr11->addr2, w->softmac_bssid, ETH_ALEN); /* BSSID/TA */
			memcpy(hdr11->addr3, frame + ETH_ALEN, ETH_ALEN); /* SA */
			dot11[24] = 0xaa;
			dot11[25] = 0xaa;
			dot11[26] = 0x03;
			dot11[27] = 0x00;
			dot11[28] = 0x00;
			dot11[29] = 0x00;
			dot11[30] = ethertype >> 8;
			dot11[31] = ethertype & 0xff;
			memcpy(dot11 + 32, frame + ETH_HLEN, payload_len);
			if (ethertype == ETH_P_PAE)
				pr_crit("WFWD: EAPOL RX hdr_translated len=%u sec=%u\n",
					ri.len, ri.sec_mode);
			wfwdl_softmac_rx(w, dot11, 32 + payload_len, &ri);
			return;
		}
		if (ri.len < MGMT_HDR_LEN)
			return;
		fc = get_unaligned_le16(frame);
		stype = fc & IEEE80211_FCTL_STYPE;
		if ((fc & IEEE80211_FCTL_FTYPE) == IEEE80211_FTYPE_MGMT &&
		    (stype == IEEE80211_STYPE_BEACON ||
		     stype == IEEE80211_STYPE_PROBE_RESP))
			wfwdl_report_bss(w, buf, rx_len);
		wfwdl_softmac_rx(w, frame, ri.len, &ri);
		return;
	}
#endif

	if (ri.hdr_translated) {
		wfwdl_rx_data(w, frame, ri.len, &ri);
		return;
	}
	if (ri.len < MGMT_HDR_LEN)
		return;
	fc = get_unaligned_le16(frame);
	stype = fc & IEEE80211_FCTL_STYPE;

	if ((fc & IEEE80211_FCTL_FTYPE) == IEEE80211_FTYPE_MGMT) {
		switch (stype) {
		case IEEE80211_STYPE_BEACON:
			wfwdl_report_bss(w, buf, rx_len);
			break;
		case IEEE80211_STYPE_PROBE_RESP:
			/* Log every probe response while a directed probe is
			 * outstanding, even if the addresses do not match our
			 * strict filter.  This distinguishes "AP answered but
			 * we dropped it" from "no response on air".
			 */
			if (ri.len >= MGMT_HDR_LEN) {
				const struct ieee80211_mgmt *mgmt =
					(const struct ieee80211_mgmt *)frame;
				bool pending = READ_ONCE(w->conn.probe_pending);

				if (pending || wfwdl_dbg_tick(&dbg_probe))
					pr_crit("WFWD: PROBE_RESP len=%u off=%u "
						"fc=0x%04x fcs=%d da=%pM sa=%pM "
						"bssid=%pM pending=%d\n",
						ri.len, ri.off, fc, ri.fcs_error,
						mgmt->da, mgmt->sa, mgmt->bssid,
						pending);

				if (pending &&
				    ether_addr_equal(mgmt->bssid, w->conn.bssid) &&
				    ether_addr_equal(mgmt->sa, w->conn.bssid) &&
				    ether_addr_equal(mgmt->da, w->mac_addr)) {
					WRITE_ONCE(w->conn.probe_pending, false);
					pr_crit("WFWD: PROBE_TEST response len=%u "
						"bssid=%pM\n", ri.len, w->conn.bssid);
					complete(&w->conn.probe_wait);
				}
			}
			wfwdl_report_bss(w, buf, rx_len);
			break;
		case IEEE80211_STYPE_AUTH:
		case IEEE80211_STYPE_ASSOC_RESP:
			pr_crit_ratelimited("WFWD: mgmt response stype=0x%02x "
					    "len=%u state=%u\n",
					    stype, ri.len,
					    READ_ONCE(w->conn.state));
			wfwdl_handle_mgmt_response(w, frame, ri.len);
			break;
		default:
			break;
		}
		return;
	}
	if ((fc & IEEE80211_FCTL_FTYPE) == IEEE80211_FTYPE_DATA)
		wfwdl_rx_data(w, frame, ri.len, &ri);
}

#if 0 /* fullmac driver: softmac disabled */
/* Band/capability tables are defined with the cfg80211 path below. */
static const struct ieee80211_channel wfwdl_channels_2ghz[14];
static const struct ieee80211_rate wfwdl_rates[12];
static const struct ieee80211_channel wfwdl_channels_5ghz[25];
static const struct ieee80211_rate wfwdl_rates_5g[8];
static const u32 wfwdl_cipher_suites[5];
static const u32 wfwdl_akm_suites[4];

/* Complete the oldest outstanding skb whose TXD software sequence number
 * matches EVENT_TX_DONE.  Firmware-generated scan frames also emit TX_DONE,
 * so a plain FIFO pop would report status for the wrong skb.
 */
static void wfwdl_softmac_tx_status(struct wfwdl *w, u16 seq, u8 status)
{
	struct ieee80211_tx_info *info;
	struct sk_buff *skb = NULL;
	unsigned long flags;
	u16 want = seq & WFWD_TX_SN_MASK;
	u8 used;
	int i, idx;

	spin_lock_irqsave(&w->softmac_tx_lock, flags);
	used = w->softmac_tx_tail - w->softmac_tx_head;
	for (i = 0; i < ARRAY_SIZE(w->softmac_tx_pending); i++) {
		idx = (w->softmac_tx_head + i) %
		      ARRAY_SIZE(w->softmac_tx_pending);
		if (w->softmac_tx_pending[idx] &&
		    w->softmac_tx_sn[idx] == want) {
			skb = w->softmac_tx_pending[idx];
			w->softmac_tx_pending[idx] = NULL;
			break;
		}
	}
	while (w->softmac_tx_head != w->softmac_tx_tail &&
	       !w->softmac_tx_pending[w->softmac_tx_head %
				      ARRAY_SIZE(w->softmac_tx_pending)])
		w->softmac_tx_head++;
	spin_unlock_irqrestore(&w->softmac_tx_lock, flags);

	if (!skb || !w->hw) {
		if (used)
			pr_crit_ratelimited("WFWD: softmac TX_DONE no match "
					    "seq=%u status=%u pending=%u\n",
					    want, status, used);
		return;
	}
	pr_crit("WFWD: softmac TX_DONE match seq=%u status=%u pending=%u\n",
		want, status, used);
	info = IEEE80211_SKB_CB(skb);
	info->flags &= ~IEEE80211_TX_STAT_ACK;
	if (!status)
		info->flags |= IEEE80211_TX_STAT_ACK;
	ieee80211_tx_status_irqsafe(w->hw, skb);
}

static void wfwdl_softmac_tx_fail(struct wfwdl *w, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

	info->flags &= ~IEEE80211_TX_STAT_ACK;
	ieee80211_tx_status_irqsafe(w->hw, skb);
}

static int wfwdl_softmac_tx_one(struct wfwdl *w, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	u8 eth[1536] __aligned(4);
	const u8 *frame;
	bool protect;
	u16 fc, sn = 0, hdr_len, eth_len, payload_len, ethertype;
	unsigned long flags;
	u8 used;
	int ret, idx;

	if (!w->fw_ready || skb->len < 10)
		return -EINVAL;

	fc = le16_to_cpu(hdr->frame_control);
	/* Hardware CCMP is selected by set_key(); mac80211 leaves the frame
	 * plaintext and marks info->control.hw_key for us to protect in TXD.
	 */
	protect = info->control.hw_key != NULL;

	if (ieee80211_is_mgmt(fc) || ieee80211_is_ctl(fc)) {
		if (skb->len > sizeof(eth))
			return -EINVAL;
		frame = skb->data;
		ret = wfwdl_tx_data_frame(w, frame, skb->len, true, protect,
					  &sn);
	} else if (ieee80211_is_data(fc)) {
		hdr_len = ieee80211_hdrlen(hdr->frame_control);
		if (hdr_len + 8 > skb->len)
			return -EINVAL;
		if (skb->data[hdr_len] != 0xaa ||
		    skb->data[hdr_len + 1] != 0xaa ||
		    skb->data[hdr_len + 2] != 0x03 ||
		    skb->data[hdr_len + 3] || skb->data[hdr_len + 4] ||
		    skb->data[hdr_len + 5])
			return -EINVAL;
		ethertype = (skb->data[hdr_len + 6] << 8) |
			    skb->data[hdr_len + 7];
		payload_len = skb->len - hdr_len - 8;
		eth_len = ETH_HLEN + payload_len;
		if (eth_len > sizeof(eth))
			return -EINVAL;
		memcpy(eth, ieee80211_get_DA(hdr), ETH_ALEN);
		memcpy(eth + ETH_ALEN, ieee80211_get_SA(hdr), ETH_ALEN);
		eth[12] = ethertype >> 8;
		eth[13] = ethertype & 0xff;
		memcpy(eth + ETH_HLEN, skb->data + hdr_len + 8, payload_len);
		if (ethertype == ETH_P_PAE)
			pr_crit("WFWD: EAPOL TX len=%u protect=%d sn_pending\n",
				eth_len, protect);
		ret = wfwdl_tx_data_frame(w, eth, eth_len, false, protect, &sn);
	} else {
		return -EINVAL;
	}

	if (ret)
		return ret;

	spin_lock_irqsave(&w->softmac_tx_lock, flags);
	used = w->softmac_tx_tail - w->softmac_tx_head;
	if (used >= ARRAY_SIZE(w->softmac_tx_pending)) {
		spin_unlock_irqrestore(&w->softmac_tx_lock, flags);
		pr_crit_ratelimited("WFWD: softmac TX FIFO full used=%u\n", used);
		return -ENOSPC;
	}
	idx = w->softmac_tx_tail %
	      ARRAY_SIZE(w->softmac_tx_pending);
	w->softmac_tx_pending[idx] = skb;
	w->softmac_tx_sn[idx] = sn;
	w->softmac_tx_tail++;

	/* HACK [UNVERIFIED]: if TX_DONE stalls (beacon timeout/firmware issue),
	 * pending frames pile up and block all TX.  Keep only the newest frame
	 * pending so the queue cannot deadlock; older in-flight frames are
	 * reported as failed.  Remove once TX_DONE reliability is fixed. */
	while ((u8)(w->softmac_tx_tail - w->softmac_tx_head) > 1) {
		u8 old = w->softmac_tx_head %
			 ARRAY_SIZE(w->softmac_tx_pending);
		struct sk_buff *old_skb = w->softmac_tx_pending[old];

		w->softmac_tx_pending[old] = NULL;
		w->softmac_tx_head++;
		if (old_skb) {
			spin_unlock_irqrestore(&w->softmac_tx_lock, flags);
			wfwdl_softmac_tx_fail(w, old_skb);
			spin_lock_irqsave(&w->softmac_tx_lock, flags);
		}
	}
	spin_unlock_irqrestore(&w->softmac_tx_lock, flags);
	return 0;
}

/* Called from poll_work (sleepable context) after the event ring has been
 * drained.  TX_DONE completions free pending FIFO slots; retry overflow skbs
 * until the FIFO fills again or the overflow queue is empty.
 */
static void wfwdl_softmac_flush_overflow(struct wfwdl *w)
{
	struct sk_buff *skb;
	int ret;

	if (skb_queue_empty(&w->softmac_tx_overflow))
		return;

	while ((skb = skb_dequeue(&w->softmac_tx_overflow))) {
		ret = wfwdl_softmac_tx_one(w, skb);
		if (ret == -ENOSPC) {
			skb_queue_head(&w->softmac_tx_overflow, skb);
			break;
		}
		if (ret)
			wfwdl_softmac_tx_fail(w, skb);
	}

	if (skb_queue_empty(&w->softmac_tx_overflow) && w->hw) {
		ieee80211_wake_queues(w->hw);
		pr_crit("WFWD: softmac TX overflow flushed, queues awake\n");
	}
}

static void wfwdl_softmac_tx(struct ieee80211_hw *hw,
			     struct ieee80211_tx_control *control,
			     struct sk_buff *skb)
{
	struct wfwdl *w = hw->priv;
	unsigned long flags;
	u8 used;
	int ret;

	(void)control;

	spin_lock_irqsave(&w->softmac_tx_lock, flags);
	used = w->softmac_tx_tail - w->softmac_tx_head;
	spin_unlock_irqrestore(&w->softmac_tx_lock, flags);

	if (used >= ARRAY_SIZE(w->softmac_tx_pending)) {
		/* Do not sleep here: stash the skb, stop mac80211 queues and let
		 * poll_work drain TX_DONE events, then retry from there.
		 */
		skb_queue_tail(&w->softmac_tx_overflow, skb);
		ieee80211_stop_queues(hw);
		schedule_delayed_work(&w->poll_work, 0);
		pr_crit_ratelimited("WFWD: softmac TX FIFO full, queued overflow used=%u\n",
				    used);
		return;
	}

	ret = wfwdl_softmac_tx_one(w, skb);
	if (ret)
		wfwdl_softmac_tx_fail(w, skb);
}

static int wfwdl_softmac_start(struct ieee80211_hw *hw)
{
	struct wfwdl *w = hw->priv;

	pr_crit("WFWD: mac80211 start\n");
	if (!w->fw_ready)
		return -EAGAIN;
	WRITE_ONCE(w->softmac_started, true);
	return 0;
}

static void wfwdl_softmac_flush_pending_tx(struct wfwdl *w)
{
	struct ieee80211_hw *hw = w->hw;
	struct sk_buff *skb;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&w->softmac_tx_lock, flags);
	for (i = 0; i < ARRAY_SIZE(w->softmac_tx_pending); i++) {
		skb = w->softmac_tx_pending[i];
		if (!skb)
			continue;
		w->softmac_tx_pending[i] = NULL;
		spin_unlock_irqrestore(&w->softmac_tx_lock, flags);
		ieee80211_free_txskb(hw, skb);
		spin_lock_irqsave(&w->softmac_tx_lock, flags);
	}
	w->softmac_tx_head = 0;
	w->softmac_tx_tail = 0;
	spin_unlock_irqrestore(&w->softmac_tx_lock, flags);

	while ((skb = skb_dequeue(&w->softmac_tx_overflow)))
		ieee80211_free_txskb(hw, skb);

	if (hw)
		ieee80211_wake_queues(hw);
}

static void wfwdl_softmac_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct wfwdl *w = hw->priv;

	(void)suspend;
	WRITE_ONCE(w->softmac_started, false);
	wfwdl_softmac_flush_pending_tx(w);
	pr_crit("WFWD: mac80211 stop\n");
}

static int wfwdl_softmac_add_iface(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	struct wfwdl *w = hw->priv;

	if (w->softmac_vif)
		return -EBUSY;
	w->softmac_vif = vif;
	pr_crit("WFWD: mac80211 add interface type=%d addr=%pM\n",
		vif->type, vif->addr);
	return 0;
}

static void wfwdl_softmac_remove_iface(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif)
{
	struct wfwdl *w = hw->priv;

	if (w->softmac_vif == vif)
		w->softmac_vif = NULL;
	pr_crit("WFWD: mac80211 remove interface\n");
}

/* mac80211 owns the channel plan; mirror it into the firmware with the same
 * CH_PRIVILEGE command the host-driven FSM used before authentication.
 */
static int wfwdl_softmac_config(struct ieee80211_hw *hw, int radio_idx,
				u32 changed)
{
	struct wfwdl *w = hw->priv;
	u8 channel;

	(void)radio_idx;
	if (!(changed & IEEE80211_CONF_CHANGE_CHANNEL) ||
	    !hw->conf.chandef.chan || w->scan_request)
		return 0;

	channel = hw->conf.chandef.chan->hw_value;
	if (channel == w->softmac_channel && w->softmac_bss_active)
		return 0;

	if (!w->softmac_bss_active) {
		if (wfwdl_cmd_bss_activate(w, true)) {
			pr_crit("WFWD: softmac BSS activate failed\n");
			return -EIO;
		}
		w->softmac_bss_active = true;
	}
	if (wfwdl_cmd_ch_privilege(w, channel)) {
		pr_crit("WFWD: softmac ch privilege failed chan=%u\n", channel);
		return -EIO;
	}
	if (wfwdl_conn_wait_ch(w)) {
		pr_crit("WFWD: softmac ch privilege timeout chan=%u\n", channel);
		return -ETIMEDOUT;
	}
	w->softmac_channel = channel;
	pr_crit("WFWD: softmac tuned chan=%u\n", channel);
	return 0;
}

static void wfwdl_softmac_configure_filter(struct ieee80211_hw *hw,
					   unsigned int changed_flags,
					   unsigned int *total_flags,
					   u64 multicast)
{
	(void)hw;
	(void)changed_flags;
	(void)multicast;
	/* The firmware gives us all frames; no hardware filtering to report. */
	*total_flags = 0;
}

static void wfwdl_softmac_bss_info_changed(struct ieee80211_hw *hw,
					   struct ieee80211_vif *vif,
					   struct ieee80211_bss_conf *info,
					   u64 changed)
{
	struct wfwdl *w = hw->priv;
	const u8 *bssid;

	if (changed & BSS_CHANGED_BSSID) {
		bssid = info->bssid ? info->bssid : vif->cfg.ap_addr;
		if (bssid && !is_zero_ether_addr(bssid))
			memcpy(w->softmac_bssid, bssid, ETH_ALEN);
		if (info->chanreq.oper.chan)
			w->softmac_channel = info->chanreq.oper.chan->hw_value;
		if (!w->softmac_bss_active) {
			if (!wfwdl_cmd_bss_activate(w, true))
				w->softmac_bss_active = true;
		}
		wfwdl_cmd_set_bss_info(w, w->softmac_ssid, w->softmac_ssid_len,
				       w->softmac_bssid, w->softmac_channel,
				       ENCRYPTION_CCMP_KEY_ABSENT);
		pr_crit("WFWD: softmac BSSID %pM chan=%u\n",
			w->softmac_bssid, w->softmac_channel);
	}

	/* Firmware STA state is driven by .sta_state() below so that the
	 * state/aid pair matches the vendor sequence: STA_STATE_1 before auth,
	 * STA_STATE_2 after auth, STA_STATE_3 after assoc.  BSS_CHANGED_ASSOC
	 * also fires on disassociation, which is handled by .sta_state().
	 */
	if (changed & BSS_CHANGED_ASSOC)
		pr_crit("WFWD: softmac assoc=%d aid=%u\n",
			vif->cfg.assoc, vif->cfg.aid);
}

static int wfwdl_softmac_set_key(struct ieee80211_hw *hw,
				 enum set_key_cmd cmd,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta,
				 struct ieee80211_key_conf *key)
{
	struct wfwdl *w = hw->priv;
	u8 enc_status;
	int ret;

	(void)vif;
	if (key->cipher != WLAN_CIPHER_SUITE_CCMP)
		return -EOPNOTSUPP;

	ret = wfwdl_cmd_key(w, cmd == SET_KEY, sta != NULL, key->keyidx,
			    sta ? sta->addr : NULL,
			    cmd == SET_KEY ? key->key : NULL,
			    cmd == SET_KEY ? key->keylen : 0, NULL, 0);
	if (ret)
		return ret;

	mutex_lock(&w->cmd_mutex);
	if (sta)
		w->key_pairwise = cmd == SET_KEY;
	else
		w->key_group = cmd == SET_KEY;
	if (cmd == SET_KEY)
		key->hw_key_idx = key->keyidx;
	enc_status = (w->key_pairwise || w->key_group) ?
		     ENCRYPTION_CCMP_ENABLED : ENCRYPTION_CCMP_KEY_ABSENT;
	mutex_unlock(&w->cmd_mutex);

	wfwdl_cmd_set_bss_info(w, w->softmac_ssid, w->softmac_ssid_len,
			       w->softmac_bssid, w->softmac_channel,
			       enc_status);
	pr_crit("WFWD: softmac key %s idx=%d pairwise=%d\n",
		cmd == SET_KEY ? "add" : "del", key->keyidx, sta != NULL);
	return 0;
}

static void wfwdl_softmac_get_key_seq(struct ieee80211_hw *hw,
				      struct ieee80211_key_conf *key,
				      struct ieee80211_key_seq *seq)
{
	(void)hw;
	(void)key;
	memset(seq, 0, sizeof(*seq));
}

/* Vendor STA_STATE_1/2/3 are 0/1/2 (nic/mac.h).  The host-driven FSM used
 * state 0 for authentication, state 1 after auth, and state 2 after assoc.
 * mac80211 exposes those transitions via .sta_state(), so use it instead of
 * .sta_add()/.sta_remove() to keep the WTBL entry in the same state.
 */
static int wfwdl_softmac_sta_state(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   struct ieee80211_sta *sta,
				   enum ieee80211_sta_state old_state,
				   enum ieee80211_sta_state new_state)
{
	struct wfwdl *w = hw->priv;
	u8 state;
	u16 aid = 0;
	int ret;

	if (new_state == IEEE80211_STA_NOTEXIST ||
	    new_state == IEEE80211_STA_NONE) {
		if (old_state > IEEE80211_STA_NONE && w->softmac_sta_added) {
			wfwdl_cmd_remove_sta(w);
			w->softmac_sta_added = false;
		}
		w->softmac_fw_sta_state = 0;
		return 0;
	}
	if (new_state <= old_state)
		return 0;

	switch (new_state) {
	case IEEE80211_STA_AUTH:
		/* mac80211 inserts the AP STA in AUTH state before it sends
		 * authentication, matching the vendor's pre-auth state.
		 */
		state = 0;	/* STA_STATE_1 */
		break;
	case IEEE80211_STA_ASSOC:
		/* Auth response handling above already set STA_STATE_2. */
		state = 2;	/* STA_STATE_3 */
		/* sta->aid stays 0 in managed STA mode; mac80211 has already
		 * parsed the AssocResp and stored the sanitized AID on vif. */
		aid = vif->cfg.aid;
		break;
	case IEEE80211_STA_AUTHORIZED:
		/* EAPOL/4-way does not change the vendor WTBL state. */
		return 0;
	default:
		return 0;
	}
	if (state <= w->softmac_fw_sta_state)
		return 0;

	ret = wfwdl_cmd_update_sta(w, sta->addr, aid, state);
	if (ret) {
		pr_crit("WFWD: softmac sta_state %d->%d failed %d\n",
			old_state, new_state, ret);
		return ret;
	}
	w->softmac_fw_sta_state = state;
	w->softmac_sta_added = true;
	pr_crit("WFWD: softmac sta_state %d->%d fw=%u aid=%u %pM\n",
		old_state, new_state, state, aid, sta->addr);
	return 0;
}

/* Keep the proven firmware scan offload: it already reports the target AP on
 * air without needing our broken management TX path.
 */
static int wfwdl_softmac_hw_scan(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_scan_request *req)
{
	struct wfwdl *w = hw->priv;
	int ret = 0;

	(void)vif;
	if (!w->fw_ready || w->removing)
		return -EAGAIN;

	mutex_lock(&w->scan_mutex);
	if (w->scan_request) {
		ret = -EBUSY;
	} else {
		w->scan_request = &req->req;
		w->softmac_hw_scan_req = req;
		w->softmac_scan_hw = true;
		w->scan_aborted = false;
		w->scan_failed = false;
		w->scan_done = false;
		if (req->req.n_ssids && req->req.ssids[0].ssid_len) {
			w->softmac_ssid_len = min_t(u8,
				req->req.ssids[0].ssid_len,
				sizeof(w->softmac_ssid));
			memcpy(w->softmac_ssid, req->req.ssids[0].ssid,
			       w->softmac_ssid_len);
		}
	}
	mutex_unlock(&w->scan_mutex);
	if (ret)
		return ret;

	/* Scan owns channel hopping; release the STA ch_privilege so firmware
	 * can actually leave channel 1.  .config() will re-request it after scan.
	 */
	if (w->softmac_bss_active) {
		wfwdl_cmd_ch_privilege_abort(w);
		w->softmac_channel = 0;
	}

	schedule_work(&w->scan_work);
	pr_crit("WFWD: softmac hw scan queued ssid=%.*s channels=%u\n",
		w->softmac_ssid_len, w->softmac_ssid, req->req.n_channels);
	return 0;
}

static void wfwdl_softmac_cancel_hw_scan(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif)
{
	struct wfwdl *w = hw->priv;

	(void)vif;
	mutex_lock(&w->scan_mutex);
	if (!w->scan_request) {
		mutex_unlock(&w->scan_mutex);
		return;
	}
	w->scan_aborted = true;
	mutex_unlock(&w->scan_mutex);
	wfwdl_send_scan_cancel(w);
	complete(&w->scan_wait);
	pr_crit("WFWD: softmac scan cancel queued\n");
}

static const struct ieee80211_ops wfwdl_softmac_ops = {
	.tx			= wfwdl_softmac_tx,
	.start			= wfwdl_softmac_start,
	.stop			= wfwdl_softmac_stop,
	.add_interface		= wfwdl_softmac_add_iface,
	.remove_interface	= wfwdl_softmac_remove_iface,
	.config			= wfwdl_softmac_config,
	.configure_filter	= wfwdl_softmac_configure_filter,
	.bss_info_changed	= wfwdl_softmac_bss_info_changed,
	.set_key		= wfwdl_softmac_set_key,
	.get_key_seq		= wfwdl_softmac_get_key_seq,
	.sta_state		= wfwdl_softmac_sta_state,
	.hw_scan		= wfwdl_softmac_hw_scan,
	.cancel_hw_scan		= wfwdl_softmac_cancel_hw_scan,
	.wake_tx_queue		= ieee80211_handle_wake_tx_queue,
	/* This is a single-channel STA with no hardware channel-context support.
	 * mac80211 requires either a full chanctx implementation or its explicit
	 * emulation helpers; leaving them NULL trips the WARN_ON in
	 * ieee80211_alloc_hw_nm() and allocation returns NULL.
	 */
	.add_chanctx		= ieee80211_emulate_add_chanctx,
	.remove_chanctx		= ieee80211_emulate_remove_chanctx,
	.change_chanctx		= ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx	= ieee80211_emulate_switch_vif_chanctx,
};

static int wfwdl_softmac_init(struct wfwdl *w)
{
	struct ieee80211_hw *hw;
	struct ieee80211_supported_band *band;
	struct wiphy *wiphy;
	int ret;

	eth_random_addr(w->mac_addr);
	hw = ieee80211_alloc_hw(0, &wfwdl_softmac_ops);
	if (!hw) {
		pr_crit("WFWD: ieee80211_alloc_hw failed\n");
		return -ENOMEM;
	}
	hw->priv = w;
	w->hw = hw;
	w->wiphy = hw->wiphy;
	SET_IEEE80211_DEV(hw, w->dev);
	SET_IEEE80211_PERM_ADDR(hw, w->mac_addr);
	spin_lock_init(&w->softmac_tx_lock);
	skb_queue_head_init(&w->softmac_tx_overflow);
	w->softmac_fw_sta_state = 0;

	ieee80211_hw_set(hw, SIGNAL_DBM);
	hw->queues = 4;
	hw->max_tx_fragments = 1;
	hw->max_signal = 100;

	wiphy = hw->wiphy;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->max_scan_ssids = 1;
	wiphy->max_scan_ie_len = 0;
	wiphy->n_cipher_suites = ARRAY_SIZE(wfwdl_cipher_suites);
	wiphy->cipher_suites = wfwdl_cipher_suites;
	wiphy->n_akm_suites = ARRAY_SIZE(wfwdl_akm_suites);
	wiphy->akm_suites = wfwdl_akm_suites;
	wiphy->max_num_akm_suites = ARRAY_SIZE(wfwdl_akm_suites);

	memcpy(w->softmac_channels, wfwdl_channels_2ghz,
	       sizeof(w->softmac_channels));
	memcpy(w->softmac_rates, wfwdl_rates, sizeof(w->softmac_rates));
	memset(&w->softmac_band, 0, sizeof(w->softmac_band));
	band = &w->softmac_band;
	band->channels = w->softmac_channels;
	band->n_channels = ARRAY_SIZE(w->softmac_channels);
	band->bitrates = w->softmac_rates;
	band->n_bitrates = ARRAY_SIZE(w->softmac_rates);
	wiphy->bands[NL80211_BAND_2GHZ] = band;

	memcpy(w->softmac_channels_5g, wfwdl_channels_5ghz,
	       sizeof(w->softmac_channels_5g));
	memcpy(w->softmac_rates_5g, wfwdl_rates_5g,
	       sizeof(w->softmac_rates_5g));
	memset(&w->softmac_band_5g, 0, sizeof(w->softmac_band_5g));
	band = &w->softmac_band_5g;
	band->channels = w->softmac_channels_5g;
	band->n_channels = ARRAY_SIZE(w->softmac_channels_5g);
	band->bitrates = w->softmac_rates_5g;
	band->n_bitrates = ARRAY_SIZE(w->softmac_rates_5g);
	wiphy->bands[NL80211_BAND_5GHZ] = band;

	ret = ieee80211_register_hw(hw);
	if (ret) {
		pr_crit("WFWD: ieee80211_register_hw failed %d\n", ret);
		ieee80211_free_hw(hw);
		w->hw = NULL;
		w->wiphy = NULL;
		return ret;
	}
	pr_crit("WFWD: mac80211 %s registered addr=%pM\n",
		wiphy_name(w->wiphy), w->mac_addr);
	return 0;
}

static void wfwdl_softmac_exit(struct wfwdl *w)
{
	struct ieee80211_hw *hw = w->hw;
	struct cfg80211_scan_info info = { .aborted = true };
	struct sk_buff *skb;
	int i;

	if (!hw)
		return;

	if (w->softmac_scan_hw && w->scan_request) {
		ieee80211_scan_completed(hw, &info);
		w->softmac_scan_hw = false;
		w->softmac_hw_scan_req = NULL;
		w->scan_request = NULL;
	}
	for (i = 0; i < ARRAY_SIZE(w->softmac_tx_pending); i++) {
		if (w->softmac_tx_pending[i]) {
			ieee80211_free_txskb(hw, w->softmac_tx_pending[i]);
			w->softmac_tx_pending[i] = NULL;
		}
	}
	while ((skb = skb_dequeue(&w->softmac_tx_overflow)))
		ieee80211_free_txskb(hw, skb);
	ieee80211_unregister_hw(hw);
	ieee80211_free_hw(hw);
	w->hw = NULL;
	w->wiphy = NULL;
	pr_crit("WFWD: mac80211 unregistered\n");
}
#endif /* softmac disabled */

static void wfwdl_handle_event(struct wfwdl *w, const u8 *buf)
{
	static u32 dbg_cnt, dbg_txdone;
	u8 conn_state = READ_ONCE(w->conn.state);
	u8 eid = buf[20];
	u8 seq = buf[21];
	u8 body_seq = buf[28];	/* EVENT_SCAN_DONE.ucSeqNum */
	u8 status;
	u8 scan_seq = READ_ONCE(w->scan_seq);
	u16 rx_len = buf[0] | (buf[1] << 8);
	u16 pt = buf[2] | (buf[3] << 8);
	u16 tx_seq, tx_rate;
	u32 tx_delay, applied;

	if (rx_len < 16)
		return;

	/* Keep verbose event dumps only for unknown/unexpected events; known
	 * events are handled below with compact logs.  During association we
	 * still need to catch auth/assoc frames that arrive on RX ring 1.
	 */

	/* The firmware posts management frames on RX ring 1 together with
	 * events (RX_PKT_TYPE_SW_DEFINED / SW_FRAME).  They have no real EID;
	 * buf[20] just happens to land inside a group field.
	 */
	if ((pt & SW_PKT_TYPE_MASK) != SW_PKT_TYPE_FRAME) {
		/* Also accept auth/assoc responses that arrive without the
		 * SW_FRAME marker while the station FSM is active. */
		if (conn_state) {
			u16 off = wfwdl_rx_frame_off(buf);
			u16 fc;

			if (off + 2 <= rx_len) {
				fc = get_unaligned_le16(buf + off);
				fc &= IEEE80211_FCTL_FTYPE |
				      IEEE80211_FCTL_STYPE;
				if (fc == (IEEE80211_FTYPE_MGMT |
					   IEEE80211_STYPE_AUTH) ||
				    fc == (IEEE80211_FTYPE_MGMT |
					   IEEE80211_STYPE_ASSOC_RESP)) {
					wfwdl_handle_rx_frame(w, buf, rx_len);
					return;
				}
			}
		}
	} else {
		wfwdl_handle_rx_frame(w, buf, rx_len);
		return;
	}

	/* Unsolicited events are not tagged with the scan sequence.  Decode the
	 * interesting ones here instead of dropping them as "ignore event".
	 * EVENT_CH_PRIVILEGE starts at buf[28]: bss, token, status, channel...
	 */
	/* Quietly drop periodic capability/power-save announcements; they are
	 * not used yet and would otherwise spam the log as "ignore event". */
	if (eid == 0x01 /* NIC_CAPABILITY */ ||
	    eid == 0x07 /* SLEEPY_INFO */)
		return;
	if (eid == EVENT_ID_CH_PRIVILEGE && rx_len >= 44) {
		pr_crit("WFWD: EVENT_CH_PRIV status=%u chan=%u token=%u grant_ms=%u\n",
			buf[30], buf[31], buf[29],
			buf[40] | (buf[41] << 8) | (buf[42] << 16) |
			((u32)buf[43] << 24));
		if (buf[30] == 0) { /* EVENT_CH_STATUS_GRANT */
			complete(&w->conn.ch_wait);
			return;
		}
	}
	if (eid == EVENT_ID_TX_DONE && rx_len >= 56) {
		/* struct EVENT_TX_DONE body starts at buf[28].  Decode the
		 * applied TX rate here: the compact log previously hid the
		 * fact that MMPDUs were still going out at CCK 1M.
		 */
		tx_seq = buf[30] | (buf[31] << 8);
#if 0 /* fullmac driver: softmac disabled */
		wfwdl_softmac_tx_status(w, tx_seq, buf[29]);
#endif
		tx_rate = buf[34] | (buf[35] << 8);
		tx_delay = buf[44] | (buf[45] << 8) |
			   (buf[46] << 16) | ((u32)buf[47] << 24);
		applied = buf[52] | (buf[53] << 8) |
			  (buf[54] << 16) | ((u32)buf[55] << 24);
		if (wfwdl_dbg_tick(&dbg_txdone))
			pr_crit("WFWD: TX_DONE pid=%u status=%u seq=%u wlan=%u "
				"cnt=%u rate=0x%04x flag=0x%02x "
				"rsp=0x%02x tbl=%u power=0x%02x "
				"delay=%u applied=0x%08x\n",
				buf[28], buf[29], tx_seq, buf[32], buf[33],
				tx_rate, buf[36], buf[38], buf[39],
				buf[41], tx_delay, applied);
		/* Keep the full TXS for failures: cnt=31 with a ~1 s lifetime
		 * suggests the frame may never have been retried on air.
		 */
		if (rx_len >= 84 && wfwdl_dbg_tick(&dbg_txdone))
			pr_crit("WFWD: TXS raw=%28ph\n", buf + 56);
	} else if (eid == EVENT_ID_TX_DONE && rx_len >= 34) {
		pr_crit_ratelimited("WFWD: TX_DONE status=%u cnt=%u\n",
				    buf[29], buf[33]);
	}
	/* struct EVENT_BSS_ABSENCE_PRESENCE: bss, is_absent, free_quota,
	 * reserved.  Firmware's queue manager stops scheduling TX for a BSS
	 * marked absent, which would make an MMPDU expire at its lifetime
	 * without ever being sent -- exactly the TX_DONE we are seeing.
	 */
	if (eid == EVENT_ID_BSS_ABSENCE && rx_len >= 32) {
		pr_crit_ratelimited("WFWD: BSS_ABSENCE bss=%u absent=%u quota=%u\n",
				    buf[28], buf[29], buf[30]);
		return;
	}
	/* EVENT_ACTIVATE_STA_REC: mac[6], sta_rec_idx, bss_index. */
	if (eid == EVENT_ID_ACTIVATE_STA && rx_len >= 36) {
		pr_crit_ratelimited("WFWD: ACTIVATE_STA mac=%pM idx=%u bss=%u\n",
				    buf + 28, buf[34], buf[35]);
		return;
	}
	/* EVENT_STA_CHANGE_PS_MODE: sta_rec_idx, is_in_ps, update_mode,
	 * free_quota.  A stale PS=1 would hold our MMPDU until lifetime.
	 */
	if (eid == EVENT_ID_STA_PS_MODE && rx_len >= 32) {
		pr_crit_ratelimited("WFWD: STA_PS sta=%u in_ps=%u mode=%u quota=%u\n",
				    buf[28], buf[29], buf[30], buf[31]);
		return;
	}
	if (eid == EVENT_ID_BSS_BEACON_TIMEOUT) {
		pr_crit_ratelimited("WFWD: BSS_BEACON_TIMEOUT\n");
#if 0 /* fullmac driver: softmac disabled */
		if (READ_ONCE(w->softmac_started) && w->softmac_vif) {
			wfwdl_softmac_flush_pending_tx(w);
			ieee80211_beacon_loss(w->softmac_vif);
		}
#endif
		return;
	}

	if (!scan_seq || (seq != scan_seq && body_seq != scan_seq)) {
		pr_crit_ratelimited("WFWD: ignore event 0x%02x(%s) "
				    "eid=0x%02x seq=%u/%u\n",
				    eid, wfwdl_event_name(eid), eid,
				    seq, body_seq);
		return;
	}

	switch (eid) {
	case EVENT_ID_SCAN_DONE:
		pr_crit("WFWD: EVENT_SCAN_DONE seq=%u\n", seq);
		mutex_lock(&w->scan_mutex);
		w->scan_done = true;
		mutex_unlock(&w->scan_mutex);
		complete(&w->scan_wait);
		break;
	case EVENT_ID_CMD_NOT_FOUND:
		status = buf[28];
		pr_crit("WFWD: command not found eid=0xfd seq=%u status=%u\n",
			seq, status);
		mutex_lock(&w->scan_mutex);
		w->scan_failed = true;
		mutex_unlock(&w->scan_mutex);
		complete(&w->scan_wait);
		break;
	case INIT_EVT_ID_CMD_RESULT:
		status = buf[24];
		pr_crit("WFWD: normal cmd_result seq=%u status=%u\n",
			seq, status);
		mutex_lock(&w->scan_mutex);
		if (status)
			w->scan_failed = true;
		mutex_unlock(&w->scan_mutex);
		complete(&w->scan_wait);
		break;
	default:
		wfwdl_dump_rx("event", buf, rx_len, &dbg_cnt);
		pr_crit_ratelimited("WFWD: unexpected event eid=0x%02x seq=%u\n",
				    eid, seq);
		break;
	}
}

static void wfwdl_process_event_ring(struct wfwdl *w)
{
	u32 cnt, cidx, didx, next, pending;
	int i;

	for (i = 0; i < RX_EVT_SZ; i++) {
		cnt = rd(w, RX_EVT_CNT);
		cidx = rd(w, RX_EVT_CIDX) & (RX_EVT_SZ - 1);
		didx = rd(w, RX_EVT_DIDX) & (RX_EVT_SZ - 1);
		if (!cnt || cnt > RX_EVT_SZ)
			return;

		if (cidx > didx)
			pending = cnt + didx - cidx - 1;
		else if (cidx < didx)
			pending = didx - cidx - 1;
		else
			pending = cnt - 1;
		if (!pending)
			return;

		next = (cidx + 1) & (RX_EVT_SZ - 1);
		rmb();
		if (!(w->rx_desc[next].w1 & BIT(31)))
			return;
		wfwdl_handle_event(w, w->rx_buf[next]);

		fill_rxd(&w->rx_desc[next], w->rx_buf_dma[next],
			 RX_EVT_BUF_SZ);
		wmb();
		wr(w, RX_EVT_CIDX, next);
	}
}

static void wfwdl_process_data_ring(struct wfwdl *w)
{
	static u32 dbg_cnt, dbg_ring;
	u32 cnt, cidx, didx, next, pending;
	u16 len;
	int i;

	for (i = 0; i < RX_DATA_SZ; i++) {
		cnt = rd(w, RX_DATA_CNT);
		cidx = rd(w, RX_DATA_CIDX) & (RX_DATA_SZ - 1);
		didx = rd(w, RX_DATA_DIDX) & (RX_DATA_SZ - 1);
		if (!cnt || cnt > RX_DATA_SZ)
			return;

		if (cidx > didx)
			pending = cnt + didx - cidx - 1;
		else if (cidx < didx)
			pending = didx - cidx - 1;
		else
			pending = cnt - 1;

		next = (cidx + 1) & (RX_DATA_SZ - 1);
		rmb();
		if ((READ_ONCE(w->scan_seq) || READ_ONCE(w->conn.state)) &&
		    wfwdl_dbg_tick(&dbg_ring))
			pr_crit("WFWD: data ring cnt=%u cidx=%u didx=%u "
				"pending=%u next=%u next_w1=%08x\n",
				cnt, cidx, didx, pending, next,
				w->data_desc[next].w1);
		if (!pending)
			return;
		if (!(w->data_desc[next].w1 & BIT(31)))
			return;
		len = w->data_buf[next][0] |
		      (w->data_buf[next][1] << 8);
		if (READ_ONCE(w->conn.state) || wfwdl_dbg_tick(&dbg_cnt))
			wfwdl_dump_rx("data", w->data_buf[next], len, &dbg_cnt);
		wfwdl_handle_rx_frame(w, w->data_buf[next], len);

		fill_rxd(&w->data_desc[next], w->data_buf_dma[next],
			 RX_DATA_BUF_SZ);
		wmb();
		wr(w, RX_DATA_CIDX, next);
	}
}

/* Drain both RX rings (and the softmac TX overflow FIFO).  Called from the
 * threaded WPDMA IRQ handler for low-latency RX, and from wfwdl_poll_work()
 * as a safety net.  rx_lock serializes the two contexts; the threaded
 * handler runs in process context so the mutexes taken by event/frame
 * handling are safe here. */
static void wfwdl_drain_rx(struct wfwdl *w)
{
	mutex_lock(&w->rx_lock);
	wfwdl_process_event_ring(w);
	wfwdl_process_data_ring(w);
#if 0 /* fullmac driver: softmac disabled */
	wfwdl_softmac_flush_overflow(w);
#endif
	mutex_unlock(&w->rx_lock);
}

/* WPDMA interrupt now drives RX directly: the threaded handler ACKs the
 * interrupt and drains the rings in the same invocation instead of merely
 * waking poll_work.  Vendor kalDevReadIntStatus() ACKs INT_STA by writing
 * the read value back (W1C), and clears MCU2HOST_SW_INT_STA for the
 * software-error summary.  We keep the dynamic WPDMA mask untouched (as
 * the vendor does) -- IRQF_ONESHOT already prevents re-entry while the
 * thread runs, and the rings are drained before it returns.  The 10 ms
 * poll work remains enabled as a safety net in case an IRQ is lost.
 */
static irqreturn_t wfwdl_irq_thread(int irq, void *dev_id)
{
	struct wfwdl *w = dev_id;
	u32 sta = rd(w, WPDMA_INT_STA);

	if (!sta)
		return IRQ_NONE;

	/* ACK before draining: anything that arrives during the drain sets
	 * INT_STA again and raises a fresh IRQ (no lost wake-ups). */
	wr(w, WPDMA_INT_STA, sta);
	if (sta & BIT(29))
		wr(w, MCU2HOST_SW_INT_STA, ERROR_DETECT_MASK);

	if (!READ_ONCE(w->removing))
		wfwdl_drain_rx(w);
	return IRQ_HANDLED;
}

static void wfwdl_poll_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct wfwdl *w = container_of(dwork, struct wfwdl, poll_work);

	if (READ_ONCE(w->removing))
		return;

	wfwdl_drain_rx(w);
	schedule_delayed_work(&w->poll_work, msecs_to_jiffies(10));
}

/* Prefer firmware from mediatek/consys/ in the rootfs/initramfs.  If it is
 * not present, fall back to the .incbin images linked into the kernel so
 * bring-up does not depend on a mounted /lib/firmware.
 */
static void wfwdl_release_firmware(void *data)
{
	struct wfwdl *w = data;

	release_firmware(w->patch_fw);
	release_firmware(w->ram_fw);
	w->patch_fw = NULL;
	w->ram_fw = NULL;
	w->patch_image = NULL;
	w->ram_image = NULL;
}

static int wfwdl_load_firmware(struct wfwdl *w)
{
	int ret;

	ret = request_firmware(&w->patch_fw, WFWD_PATCH_FW_NAME, w->dev);
	if (ret) {
		pr_crit("WFWD: request_firmware %s failed %d, using built-in patch\n",
			WFWD_PATCH_FW_NAME, ret);
		w->patch_fw = NULL;
		w->patch_image = wifi_patch;
		w->patch_size = wifi_patch_end - wifi_patch;
	} else {
		w->patch_image = w->patch_fw->data;
		w->patch_size = w->patch_fw->size;
	}

	ret = request_firmware(&w->ram_fw, WFWD_RAM_FW_NAME, w->dev);
	if (ret) {
		pr_crit("WFWD: request_firmware %s failed %d, using built-in RAM code\n",
			WFWD_RAM_FW_NAME, ret);
		w->ram_fw = NULL;
		w->ram_image = wifi_ram_code;
		w->ram_size = wifi_ram_code_end - wifi_ram_code;
	} else {
		w->ram_image = w->ram_fw->data;
		w->ram_size = w->ram_fw->size;
	}

	ret = devm_add_action_or_reset(w->dev, wfwdl_release_firmware, w);
	if (ret)
		return ret;

	pr_crit("WFWD: firmware patch=%s/%zu ram=%s/%zu\n",
		w->patch_fw ? "file" : "builtin", w->patch_size,
		w->ram_fw ? "file" : "builtin", w->ram_size);
	return 0;
}

/* Vendor wlanDownloadPatch(): the CONSYS ROM patch loaded by consys-init is
 * not the same image as the Wi-Fi patch downloaded over the FWDL ring.  The
 * semaphore event tells us whether ROM already has it.
 */
static int wfwdl_patch_status(struct wfwdl *w, u8 *status)
{
	u8 payload[4];
	u8 seq = w->seq;
	int ret;

	payload[0] = PATCH_GET_SEMA_CONTROL;
	payload[1] = payload[2] = payload[3] = 0;
	ret = wfwdl_tx(w, INIT_CID_PATCH_SEMA, INIT_PKT_FT_CMD,
		       INIT_CMD_PQ_ID, payload, sizeof(payload));
	if (ret)
		return ret;
	return wfwdl_wait_event(w, seq, INIT_EVT_ID_PATCH_SEMA, status);
}

static int wfwdl_download_patch(struct wfwdl *w)
{
	const u8 *image = w->patch_image;
	const u8 *body;
	u32 len = w->patch_size;
	u32 body_len, off, chunk;
	u8 status = 0;
	u8 payload[12];
	u8 seq;
	int ret;

	ret = wfwdl_patch_status(w, &status);
	if (ret) {
		pr_crit("WFWD: patch status query failed %d, assuming needed\n",
			ret);
		status = 0;
	} else {
		pr_crit("WFWD: patch status=%u\n", status);
	}
	if (status == PATCH_STATUS_NO_NEED_TO_PATCH) {
		pr_crit("WFWD: Wi-Fi patch already downloaded\n");
		return 0;
	}

	if (len <= PATCH_FORMAT_HDR_SZ)
		return -EINVAL;
	body = image + PATCH_FORMAT_HDR_SZ;
	body_len = len - PATCH_FORMAT_HDR_SZ;

	seq = w->seq;
	put_le32(payload + 0, CONNAC_PATCH_START_ADDR);
	put_le32(payload + 4, body_len);
	put_le32(payload + 8, PATCH_DATA_MODE);
	ret = wfwdl_tx(w, INIT_CID_PATCH_START, INIT_PKT_FT_CMD,
		       INIT_CMD_PQ_ID, payload, sizeof(payload));
	if (ret)
		return ret;
	ret = wfwdl_wait_result(w, seq);
	if (ret) {
		pr_crit("WFWD: PATCH_START failed %d\n", ret);
		return ret;
	}

	for (off = 0; off < body_len; off += chunk) {
		chunk = min_t(u32, PDA_CHUNK, body_len - off);
		ret = wfwdl_tx(w, INIT_CID_PDA, INIT_PKT_FT_PDA,
			       INIT_CMD_PDA_PQ_ID, body + off, chunk);
		if (ret) {
			pr_crit("WFWD: patch PDA off=0x%x failed %d\n", off, ret);
			return ret;
		}
	}

	seq = w->seq;
	memset(payload, 0, 4);
	ret = wfwdl_tx(w, INIT_CID_PATCH_FINISH, INIT_PKT_FT_CMD,
		       INIT_CMD_PQ_ID, payload, 4);
	if (ret)
		return ret;
	ret = wfwdl_wait_result(w, seq);
	if (ret) {
		pr_crit("WFWD: PATCH_FINISH failed %d\n", ret);
		return ret;
	}

	pr_crit("WFWD: Wi-Fi patch downloaded len=0x%x\n", body_len);
	return 0;
}

static int wfwdl_parse_fw(struct wfwdl *w, struct fwdl_region *regions,
			  int *num)
{
	const u8 *image = w->ram_image;
	const u8 *common, *reg;
	u32 fw_len = w->ram_size;
	u32 i, n, off;

	if (fw_len < TAILER_COMMON_SZ)
		return -EINVAL;
	common = image + fw_len - TAILER_COMMON_SZ;
	n = common[2];
	if (!n || n > MAX_FWDL_REGIONS ||
	    fw_len < TAILER_COMMON_SZ + n * TAILER_REGION_SZ)
		return -EINVAL;
	reg = common - n * TAILER_REGION_SZ;

	off = 0;
	for (i = 0; i < n; i++) {
		const u8 *p = reg + i * TAILER_REGION_SZ;

		/* struct TAILER_REGION_FORMAT_T: CRC, real size, block size,
		 * reserved[4], addr, len, feature set, reserved[15].
		 */
		regions[i].addr = p[16] | (p[17] << 8) | (p[18] << 16) |
				  ((u32)p[19] << 24);
		regions[i].len = p[20] | (p[21] << 8) | (p[22] << 16) |
				 ((u32)p[23] << 24);
		regions[i].feature = p[24];
		regions[i].payload = image + off;
		off += regions[i].len;
		if (off > (u32)(reg - image))
			return -EINVAL;
	}
	*num = n;
	pr_crit("WFWD: fw size=0x%x regions=%u ver=%.10s\n",
		fw_len, n, common + 7);
	return 0;
}

static int wfwdl_download(struct wfwdl *w)
{
	struct fwdl_region regions[MAX_FWDL_REGIONS];
	int num, i, ret;
	u32 off, chunk;

	ret = wfwdl_download_patch(w);
	if (ret) {
		pr_crit("WFWD: Wi-Fi patch download failed %d\n", ret);
		return ret;
	}

	ret = wfwdl_parse_fw(w, regions, &num);
	if (ret)
		return ret;

	for (i = 0; i < num; i++) {
		const struct fwdl_region *r = &regions[i];

		pr_crit("WFWD: region %d addr=0x%08x len=0x%x feat=0x%02x\n",
			i, r->addr, r->len, r->feature);

		if (r->feature & FW_FEATURE_DL_TO_EMI) {
			u32 dst = r->addr & WIFI_EMI_ADDR_MASK;

			if (dst + r->len > w->emi_size) {
				pr_crit("WFWD: EMI overflow 0x%x+0x%x > 0x%zx\n",
					dst, r->len, w->emi_size);
				return -EINVAL;
			}
			memcpy_toio(w->emi + dst, r->payload, r->len);
			pr_crit("WFWD: region %d copied to 0x%llx len=0x%x\n",
				i, (unsigned long long)(w->emi_phys + dst),
				r->len);
			continue;
		}

		ret = wfwdl_send_config(w, r);
		if (ret) {
			pr_crit("WFWD: DOWNLOAD_CONFIG region %d failed %d\n",
				i, ret);
			return ret;
		}
		for (off = 0; off < r->len; off += chunk) {
			chunk = min_t(u32, PDA_CHUNK, r->len - off);
			ret = wfwdl_send_pda(w, r->payload + off, chunk);
			if (ret) {
				pr_crit("WFWD: PDA region %d off=0x%x failed %d\n",
					i, off, ret);
				return ret;
			}
		}
		pr_crit("WFWD: region %d downloaded\n", i);
	}

	pr_crit("WFWD: pre-start sync0=0x%x mcu+0x600=0x%x\n",
		rd(w, CONNAC_SW_SYNC0),
		readl(w->consys_mcu + CONSYS_MCU_READY_OFF));

	ret = wfwdl_send_start(w);
	if (ret) {
		pr_crit("WFWD: WIFI_START failed %d\n", ret);
		return ret;
	}

	wr(w, WPDMA_GLO_CFG, rd(w, WPDMA_GLO_CFG) & ~GLO_CFG_FWDL_BYPASS);
	pr_crit("WFWD: WIFI_START done, bypass cleared\n");
	return 0;
}

static int wfwdl_get_consys(struct wfwdl *w)
{
	struct device_node *cn, *mem;
	struct resource mcu_res, emi_res;
	int ret;

	cn = of_find_compatible_node(NULL, NULL, "mediatek,mt6765-consys");
	if (!cn) {
		pr_crit("WFWD: consys node not found\n");
		return -ENODEV;
	}
	mem = of_parse_phandle(cn, "memory-region", 0);
	if (!mem) {
		pr_crit("WFWD: consys memory-region missing\n");
		of_node_put(cn);
		return -ENODEV;
	}
	ret = of_address_to_resource(cn, 0, &mcu_res);
	if (ret) {
		pr_crit("WFWD: consys reg[0] failed %d\n", ret);
		goto out_mem;
	}
	ret = of_address_to_resource(mem, 0, &emi_res);
	if (ret) {
		pr_crit("WFWD: consys memory reg failed %d\n", ret);
		goto out_mem;
	}

	w->consys_mcu = ioremap(mcu_res.start, resource_size(&mcu_res));
	if (!w->consys_mcu) {
		pr_crit("WFWD: ioremap consys mcu failed\n");
		ret = -ENOMEM;
		goto out_mem;
	}
	w->emi_phys = emi_res.start;
	w->emi_size = resource_size(&emi_res);
	w->emi = ioremap(w->emi_phys, w->emi_size);
	if (!w->emi) {
		pr_crit("WFWD: ioremap consys EMI failed\n");
		iounmap(w->consys_mcu);
		w->consys_mcu = NULL;
		ret = -ENOMEM;
		goto out_mem;
	}

	pr_crit("WFWD: consys mcu=0x%llx emi=0x%llx size=0x%zx\n",
		(unsigned long long)mcu_res.start,
		(unsigned long long)w->emi_phys, w->emi_size);
out_mem:
	of_node_put(mem);
	of_node_put(cn);
	return ret;
}

/* Static 2.4 GHz capability used only to make the wiphy discoverable.
 * wiphy_register() mutates channel/bitrate fields, so each wiphy gets a
 * private copy rather than pointing at these templates.
 */
static const struct ieee80211_channel wfwdl_channels_2ghz[] = {
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2412, .hw_value = 1 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2417, .hw_value = 2 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2422, .hw_value = 3 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2427, .hw_value = 4 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2432, .hw_value = 5 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2437, .hw_value = 6 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2442, .hw_value = 7 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2447, .hw_value = 8 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2452, .hw_value = 9 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2457, .hw_value = 10 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2462, .hw_value = 11 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2467, .hw_value = 12 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2472, .hw_value = 13 },
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2484, .hw_value = 14 },
};

/* Common 5 GHz channels. [UNVERIFIED on hardware/board RF/regulatory] */
static const struct ieee80211_channel wfwdl_channels_5ghz[] = {
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5180, .hw_value = 36 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5200, .hw_value = 40 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5220, .hw_value = 44 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5240, .hw_value = 48 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5260, .hw_value = 52 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5280, .hw_value = 56 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5300, .hw_value = 60 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5320, .hw_value = 64 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5500, .hw_value = 100 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5520, .hw_value = 104 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5540, .hw_value = 108 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5560, .hw_value = 112 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5580, .hw_value = 116 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5600, .hw_value = 120 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5620, .hw_value = 124 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5640, .hw_value = 128 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5660, .hw_value = 132 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5680, .hw_value = 136 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5700, .hw_value = 140 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5720, .hw_value = 144 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5745, .hw_value = 149 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5765, .hw_value = 153 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5785, .hw_value = 157 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5805, .hw_value = 161 },
	{ .band = NL80211_BAND_5GHZ, .center_freq = 5825, .hw_value = 165 },
};

static const struct ieee80211_rate wfwdl_rates[] = {
	{ .bitrate = 10 },
	{ .bitrate = 20 },
	{ .bitrate = 55 },
	{ .bitrate = 110 },
	{ .bitrate = 60 },
	{ .bitrate = 90 },
	{ .bitrate = 120 },
	{ .bitrate = 180 },
	{ .bitrate = 240 },
	{ .bitrate = 360 },
	{ .bitrate = 480 },
	{ .bitrate = 540 },
};

/* 5 GHz OFDM-only rates. [UNVERIFIED on hardware] */
static const struct ieee80211_rate wfwdl_rates_5g[] = {
	{ .bitrate = 60 },
	{ .bitrate = 90 },
	{ .bitrate = 120 },
	{ .bitrate = 180 },
	{ .bitrate = 240 },
	{ .bitrate = 360 },
	{ .bitrate = 480 },
	{ .bitrate = 540 },
};

/* Cipher/AKM suites advertised to userspace.  The cfg80211-only fallback uses
 * this only to make CONNECT requests valid; the softmac path also installs
 * CCMP keys into firmware via .set_key().
 */
static const u32 wfwdl_cipher_suites[] = {
	WLAN_CIPHER_SUITE_WEP40,
	WLAN_CIPHER_SUITE_WEP104,
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

static const u32 wfwdl_akm_suites[] = {
	WLAN_AKM_SUITE_8021X,
	WLAN_AKM_SUITE_PSK,
	WLAN_AKM_SUITE_8021X_SHA256,
	WLAN_AKM_SUITE_PSK_SHA256,
};

static int wfwdl_scan(struct wiphy *wiphy,
		      struct cfg80211_scan_request *request)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;
	int ret = 0;

	if (!w->fw_ready)
		return -EAGAIN;

	mutex_lock(&w->scan_mutex);
	if (w->scan_request || w->removing) {
		ret = -EBUSY;
	} else {
		w->scan_request = request;
		w->scan_aborted = false;
		w->scan_failed = false;
		w->scan_done = false;
	}
	mutex_unlock(&w->scan_mutex);
	if (ret)
		return ret;

	schedule_work(&w->scan_work);
	pr_crit("WFWD: cfg80211 scan queued n_ssids=%u n_channels=%u\n",
		request->n_ssids, request->n_channels);
	return 0;
}

static void wfwdl_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;

	(void)wdev;
	mutex_lock(&w->scan_mutex);
	if (!w->scan_request) {
		mutex_unlock(&w->scan_mutex);
		return;
	}
	w->scan_aborted = true;
	mutex_unlock(&w->scan_mutex);

	wfwdl_send_scan_cancel(w);
	complete(&w->scan_wait);
	pr_crit("WFWD: cfg80211 scan abort requested\n");
}

static int wfwdl_connect(struct wiphy *wiphy, struct net_device *dev,
			 struct cfg80211_connect_params *sme)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;
	u32 ie_len;

	(void)dev;
	if (!w->fw_ready || w->removing)
		return -EAGAIN;
	if (sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	    sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC)
		return -EOPNOTSUPP;

	ie_len = min_t(size_t, sme->ie_len, 512);
	mutex_lock(&w->cmd_mutex);
	if (READ_ONCE(w->conn.state) != 0) {
		mutex_unlock(&w->cmd_mutex);
		return -EBUSY;
	}
	kfree(w->conn.ie);
	kfree(w->conn.resp_ie);
	w->conn.ie = NULL;
	w->conn.resp_ie = NULL;
	w->conn.ie_len = 0;
	w->conn.resp_ie_len = 0;
	w->conn.ht = false;
	w->conn.ht_cap_info = 0;
	w->conn.ht_ampdu_param = 0;
	memset(w->conn.ht_mcs, 0, sizeof(w->conn.ht_mcs));
	w->conn.ht_ext_cap = 0;
	w->conn.ht_txbf = 0;
	w->conn.ht_asel = 0;
	w->conn.ht_op_info1 = 0;
	w->conn.ap_capab = 0;
	if (ie_len) {
		w->conn.ie = kmemdup(sme->ie, ie_len, GFP_KERNEL);
		if (!w->conn.ie) {
			mutex_unlock(&w->cmd_mutex);
			return -ENOMEM;
		}
		w->conn.ie_len = ie_len;
	}
	memset(w->conn.bssid, 0, ETH_ALEN);
	if (sme->bssid)
		memcpy(w->conn.bssid, sme->bssid, ETH_ALEN);
	else if (sme->bssid_hint)
		memcpy(w->conn.bssid, sme->bssid_hint, ETH_ALEN);
	memset(w->conn.ssid, 0, sizeof(w->conn.ssid));
	w->conn.ssid_len = min_t(size_t, sme->ssid_len,
				 sizeof(w->conn.ssid));
	if (w->conn.ssid_len)
		memcpy(w->conn.ssid, sme->ssid, w->conn.ssid_len);
	/* Capability is taken from the AP's beacon in a full driver; use the
	 * usual infrastructure bits here (ESS + privacy + short preamble).
	 */
	w->conn.capability = sme->privacy ? 0x0431 : 0x0421;
	w->conn.channel = sme->channel ? sme->channel->hw_value : 0;
	/* Resolve the channel (and BSSID when the caller only supplied the
	 * SSID) from the cfg80211 scan cache.  Without a BSSID the FSM would
	 * address auth/assoc to 00:00:00:00:00:00 and never associate.
	 */
	if (!w->conn.channel || is_zero_ether_addr(w->conn.bssid)) {
		struct cfg80211_bss *bss;

		bss = cfg80211_get_bss(wiphy, sme->channel,
				       is_zero_ether_addr(w->conn.bssid) ?
				       NULL : w->conn.bssid,
				       sme->ssid, sme->ssid_len,
				       IEEE80211_BSS_TYPE_ESS,
				       IEEE80211_PRIVACY_ANY);
		if (bss) {
			if (is_zero_ether_addr(w->conn.bssid))
				memcpy(w->conn.bssid, bss->bssid, ETH_ALEN);
			if (!w->conn.channel)
				w->conn.channel = bss->channel->hw_value;
			cfg80211_put_bss(wiphy, bss);
		}
	}
	if (!w->conn.channel)
		w->conn.channel = 1;
	w->conn.assoc_id = 0;
	w->conn.resp_status = 0;
	/* A fresh FSM run starts with no keys and no link; a stale pairwise
	 * flag would otherwise mark the new EAPOL M2 as protected before the
	 * firmware has the key and the AP would drop it.
	 */
	w->key_pairwise = false;
	w->key_group = false;
	w->default_key_id = 0;
	WRITE_ONCE(w->associated, false);
	WRITE_ONCE(w->conn.state, 0);
	mutex_unlock(&w->cmd_mutex);

	schedule_work(&w->conn.work);
	pr_crit("WFWD: connect queued ssid=%.*s bssid=%pM ie=%u\n",
		w->conn.ssid_len, w->conn.ssid, w->conn.bssid, ie_len);
	return 0;
}

static int wfwdl_disconnect(struct wiphy *wiphy, struct net_device *dev,
			    u16 reason_code)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;

	(void)dev;
	mutex_lock(&w->cmd_mutex);
	w->disconnect_reason = reason_code;
	mutex_unlock(&w->cmd_mutex);
	schedule_work(&w->disconn_work);
	pr_crit("WFWD: disconnect queued reason=%u\n", reason_code);
	return 0;
}

static int wfwdl_add_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			 int link_id, u8 key_index, bool pairwise,
			 const u8 *mac_addr, struct key_params *params)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;
	u8 ssid[32], bssid[ETH_ALEN];
	u8 ssid_len;
	int ret;

	(void)wdev;
	if (link_id > 0 || !params || !params->key ||
	    params->key_len > 32 || params->key_len <= 0)
		return -EINVAL;
	if (params->cipher != WLAN_CIPHER_SUITE_CCMP)
		return -EOPNOTSUPP;

	ret = wfwdl_cmd_key(w, true, pairwise, key_index, mac_addr,
			    params->key, params->key_len,
			    params->seq, params->seq_len);
	if (ret)
		return ret;

	mutex_lock(&w->cmd_mutex);
	if (pairwise)
		w->key_pairwise = true;
	else
		w->key_group = true;
	memcpy(ssid, w->conn.ssid, sizeof(ssid));
	ssid_len = w->conn.ssid_len;
	memcpy(bssid, w->conn.bssid, ETH_ALEN);
	mutex_unlock(&w->cmd_mutex);

	/* Once a key exists the firmware must encrypt/decrypt data frames. */
	ret = wfwdl_cmd_set_bss_info(w, ssid, ssid_len, bssid, w->conn.channel,
				     ENCRYPTION_CCMP_ENABLED);
	pr_crit("WFWD: key added idx=%u pairwise=%d len=%d\n",
		key_index, pairwise, params->key_len);
	return ret;
}

static int wfwdl_del_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			 int link_id, u8 key_index, bool pairwise,
			 const u8 *mac_addr)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;
	int ret;

	(void)wdev;
	if (link_id > 0)
		return -EINVAL;
	ret = wfwdl_cmd_key(w, false, pairwise, key_index, mac_addr,
			    NULL, 0, NULL, 0);
	if (ret)
		return ret;
	mutex_lock(&w->cmd_mutex);
	if (pairwise)
		w->key_pairwise = false;
	else
		w->key_group = false;
	mutex_unlock(&w->cmd_mutex);
	return 0;
}

static int wfwdl_set_default_key(struct wiphy *wiphy,
				 struct net_device *netdev, int link_id,
				 u8 key_index, bool unicast, bool multicast)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(wiphy);
	struct wfwdl *w = priv->w;
	int ret;

	(void)netdev;
	if (link_id > 0)
		return -EINVAL;
	ret = wfwdl_cmd_default_key(w, key_index, multicast && !unicast);
	if (!ret) {
		mutex_lock(&w->cmd_mutex);
		w->default_key_id = key_index;
		mutex_unlock(&w->cmd_mutex);
	}
	pr_crit("WFWD: default key idx=%u uc=%d mc=%d ret=%d\n",
		key_index, unicast, multicast, ret);
	return ret;
}

static const struct cfg80211_ops wfwdl_cfg80211_ops = {
	.scan = wfwdl_scan,
	.abort_scan = wfwdl_abort_scan,
	.connect = wfwdl_connect,
	.disconnect = wfwdl_disconnect,
	.add_key = wfwdl_add_key,
	.del_key = wfwdl_del_key,
	.set_default_key = wfwdl_set_default_key,
	/* No add_virtual_intf: cfg80211 warns if del_virtual_intf is absent,
	 * and this bring-up driver only pre-creates one station netdev.
	 */
};

static int wfwdl_wiphy_init(struct wfwdl *w)
{
	struct wfwdl_wiphy_priv *priv;
	struct wiphy *wiphy;
	int ret;

	eth_random_addr(w->mac_addr);

	wiphy = wiphy_new(&wfwdl_cfg80211_ops, sizeof(*priv));
	if (!wiphy) {
		pr_crit("WFWD: wiphy_new failed\n");
		return -ENOMEM;
	}
	priv = wiphy_priv(wiphy);
	priv->w = w;
	set_wiphy_dev(wiphy, w->dev);
	memcpy(wiphy->perm_addr, w->mac_addr, ETH_ALEN);
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->max_scan_ssids = 1;
	wiphy->max_scan_ie_len = 0;
	wiphy->n_cipher_suites = ARRAY_SIZE(wfwdl_cipher_suites);
	wiphy->cipher_suites = wfwdl_cipher_suites;
	wiphy->n_akm_suites = ARRAY_SIZE(wfwdl_akm_suites);
	wiphy->akm_suites = wfwdl_akm_suites;
	wiphy->max_num_akm_suites = ARRAY_SIZE(wfwdl_akm_suites);

	memcpy(priv->channels, wfwdl_channels_2ghz, sizeof(priv->channels));
	memcpy(priv->rates, wfwdl_rates, sizeof(priv->rates));
	memset(&priv->band, 0, sizeof(priv->band));
	priv->band.channels = priv->channels;
	priv->band.n_channels = ARRAY_SIZE(priv->channels);
	priv->band.bitrates = priv->rates;
	priv->band.n_bitrates = ARRAY_SIZE(priv->rates);
	wiphy->bands[NL80211_BAND_2GHZ] = &priv->band;

	memcpy(priv->channels_5g, wfwdl_channels_5ghz, sizeof(priv->channels_5g));
	memcpy(priv->rates_5g, wfwdl_rates_5g, sizeof(priv->rates_5g));
	memset(&priv->band_5g, 0, sizeof(priv->band_5g));
	priv->band_5g.channels = priv->channels_5g;
	priv->band_5g.n_channels = ARRAY_SIZE(priv->channels_5g);
	priv->band_5g.bitrates = priv->rates_5g;
	priv->band_5g.n_bitrates = ARRAY_SIZE(priv->rates_5g);
	wiphy->bands[NL80211_BAND_5GHZ] = &priv->band_5g;

	ret = wiphy_register(wiphy);
	if (ret) {
		pr_crit("WFWD: wiphy_register failed %d\n", ret);
		wiphy_free(wiphy);
		return ret;
	}
	w->wiphy = wiphy;
	pr_crit("WFWD: %s registered addr=%pM\n",
		wiphy_name(wiphy), wiphy->perm_addr);
	return 0;
}

static int wfwdl_net_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	pr_crit("WFWD: netdev %s opened\n", ndev->name);
	return 0;
}

static int wfwdl_net_stop(struct net_device *ndev)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(ndev->ieee80211_ptr->wiphy);
	struct wfwdl *w = priv->w;
	struct cfg80211_scan_request *req;
	struct cfg80211_scan_info info = { .aborted = true };

	/* cfg80211 aborts an active scan on NETDEV_DOWN.  Finish it here (before
	 * the notifier runs) and drop our pointer so scan_work cannot report the
	 * same request a second time.
	 */
	mutex_lock(&w->scan_mutex);
	req = w->scan_request;
	w->scan_request = NULL;
	w->scan_seq = 0;
	w->scan_aborted = true;
	mutex_unlock(&w->scan_mutex);
	if (req) {
		cfg80211_scan_done(req, &info);
		complete(&w->scan_wait);
		pr_crit("WFWD: scan aborted on netdev down\n");
	}

	netif_stop_queue(ndev);
	pr_crit("WFWD: netdev %s stopped\n", ndev->name);
	return 0;
}

static netdev_tx_t wfwdl_net_xmit(struct sk_buff *skb,
				  struct net_device *ndev)
{
	struct wfwdl_wiphy_priv *priv = wiphy_priv(ndev->ieee80211_ptr->wiphy);
	struct wfwdl *w = priv->w;
	bool protect, eapol;
	int ret;

	if (!w->fw_ready || !READ_ONCE(w->associated) ||
	    skb->len > 2048 || skb->len < ETH_HLEN) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb(skb);
		return NETDEV_TX_OK;
	}

	/* EAPOL key exchange frames must stay unprotected even after the PTK
	 * is installed; the 4-way handshake has to complete first.
	 */
	eapol = skb->data[12] == 0x88 && skb->data[13] == 0x8e;
	mutex_lock(&w->cmd_mutex);
	protect = w->key_pairwise && !eapol;
	mutex_unlock(&w->cmd_mutex);

	ret = wfwdl_tx_data_frame(w, skb->data, skb->len, false, protect, NULL);
	if (ret) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb(skb);
		return NETDEV_TX_OK;
	}

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	consume_skb(skb);
	return NETDEV_TX_OK;
}

static void wfwdl_net_tx_timeout(struct net_device *ndev,
				 unsigned int txqueue)
{
	ndev->stats.tx_errors++;
}

static const struct net_device_ops wfwdl_netdev_ops = {
	.ndo_open		= wfwdl_net_open,
	.ndo_stop		= wfwdl_net_stop,
	.ndo_start_xmit		= wfwdl_net_xmit,
	.ndo_tx_timeout		= wfwdl_net_tx_timeout,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

static void wfwdl_cfg80211_exit(struct wfwdl *w)
{
	struct cfg80211_scan_request *req = NULL;
	struct cfg80211_scan_info info = { .aborted = true };
#if 0 /* fullmac driver: softmac disabled */
	bool softmac = w->hw != NULL;
#endif

	if (!w->wiphy)
		return;

	mutex_lock(&w->scan_mutex);
	w->removing = true;
	req = w->scan_request;
#if 0 /* fullmac driver: softmac disabled */
	if (!softmac)
		w->scan_request = NULL;
#else
	w->scan_request = NULL;
#endif
	w->scan_seq = 0;
	mutex_unlock(&w->scan_mutex);
	complete(&w->scan_wait);
	complete(&w->conn.wait);
	cancel_work_sync(&w->scan_work);
	cancel_work_sync(&w->conn.work);
	cancel_work_sync(&w->disconn_work);
	cancel_delayed_work_sync(&w->poll_work);
	mutex_lock(&w->cmd_mutex);
	kfree(w->conn.ie);
	kfree(w->conn.resp_ie);
	w->conn.ie = NULL;
	w->conn.resp_ie = NULL;
	WRITE_ONCE(w->conn.state, 0);
	WRITE_ONCE(w->associated, false);
	mutex_unlock(&w->cmd_mutex);
#if 0 /* fullmac driver: softmac disabled */
	if (softmac) {
		wfwdl_softmac_exit(w);
		return;
	}
#endif
	if (req)
		cfg80211_scan_done(req, &info);

	if (w->ndev) {
		rtnl_lock();
		wiphy_lock(w->wiphy);
		cfg80211_unregister_netdevice(w->ndev);
		wiphy_unlock(w->wiphy);
		rtnl_unlock();
		free_netdev(w->ndev);
		w->ndev = NULL;
	}
	if (w->wiphy) {
		wiphy_unregister(w->wiphy);
		wiphy_free(w->wiphy);
		w->wiphy = NULL;
	}
}

static int wfwdl_netdev_init(struct wfwdl *w)
{
	struct wfwdl_netdev_priv *npriv;
	struct net_device *ndev;
	int ret;

#if 0 /* fullmac driver: softmac disabled */
	/* mac80211 creates wlan%d automatically in ieee80211_register_hw(). */
	return wfwdl_softmac_init(w);
#endif

	ret = wfwdl_wiphy_init(w);
	if (ret)
		return ret;

	/* alloc_etherdev() uses the fixed "eth%d" template; request the
	 * wlan name explicitly so the station appears as wlan0.
	 */
	ndev = alloc_netdev(sizeof(*npriv), "wlan%d", NET_NAME_ENUM,
			    ether_setup);
	if (!ndev) {
		pr_crit("WFWD: alloc_netdev failed\n");
		return -ENOMEM;
	}
	npriv = netdev_priv(ndev);
	npriv->w = w;
	ndev->ieee80211_ptr = &npriv->wdev;
	npriv->wdev.wiphy = w->wiphy;
	npriv->wdev.netdev = ndev;
	npriv->wdev.iftype = NL80211_IFTYPE_STATION;

	eth_hw_addr_set(ndev, w->mac_addr);
	ndev->addr_assign_type = NET_ADDR_RANDOM;
	ndev->netdev_ops = &wfwdl_netdev_ops;
	SET_NETDEV_DEV(ndev, wiphy_dev(w->wiphy));
	w->ndev = ndev;

	rtnl_lock();
	wiphy_lock(w->wiphy);
	ret = cfg80211_register_netdevice(ndev);
	wiphy_unlock(w->wiphy);
	rtnl_unlock();
	if (ret) {
		pr_crit("WFWD: cfg80211_register_netdevice failed %d\n", ret);
		free_netdev(ndev);
		w->ndev = NULL;
		return ret;
	}

	netif_carrier_on(ndev);
	pr_crit("WFWD: netdev %s registered addr=%pM phy=%s\n",
		ndev->name, ndev->dev_addr, wiphy_name(w->wiphy));
	return 0;
}

static int wfwdl_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct wfwdl *w;
	int ret, i;

	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_bss_activate) != 12);
	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_set_bss_info) != 116);
	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_update_sta) != 168);
	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_remove_sta) != 4);
	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_key) != 64);
	BUILD_BUG_ON(sizeof(struct wfwdl_cmd_default_key) != 4);

	pr_crit("WFWD: probe enter\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		pr_crit("WFWD: no MEM resource\n");
		return -ENODEV;
	}

	w = devm_kzalloc(&pdev->dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->dev = &pdev->dev;
	w->irq = -1;
	w->seq = 1;		/* vendor nicIncreaseCmdSeqNum() starts at 1 */
	atomic_set(&w->mgmt_sn, 0);	/* vendor nicTxSetMngPacket() u2SwSn */
	mutex_init(&w->cmd_mutex);
	spin_lock_init(&w->cmd_ring_lock);
	mutex_init(&w->scan_mutex);
	mutex_init(&w->rx_lock);
	init_completion(&w->scan_wait);
	init_completion(&w->conn.wait);
	init_completion(&w->conn.ch_wait);
	init_completion(&w->conn.probe_wait);
	INIT_WORK(&w->scan_work, wfwdl_scan_work);
	INIT_WORK(&w->conn.work, wfwdl_conn_work);
	INIT_WORK(&w->disconn_work, wfwdl_disconn_work);
	INIT_DELAYED_WORK(&w->poll_work, wfwdl_poll_work);

	w->csr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(w->csr)) {
		ret = PTR_ERR(w->csr);
		pr_crit("WFWD: cannot map CSR %d\n", ret);
		return ret;
	}

	ret = of_dma_configure(&pdev->dev, pdev->dev.of_node, true);
	if (ret) {
		pr_crit("WFWD: of_dma_configure failed %d\n", ret);
		return ret;
	}
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(36));
	if (ret) {
		pr_crit("WFWD: dma mask failed %d\n", ret);
		return ret;
	}

	ret = wfwdl_get_consys(w);
	if (ret) {
		pr_crit("WFWD: get_consys failed %d\n", ret);
		return ret;
	}

	/*
	 * consys-init is a separate platform driver whose probe cannot run
	 * while this initcall is sleeping in wait_consys_ready().  Defer
	 * instead so the driver core can finish registering consys-init and
	 * retry us from the deferred-probe workqueue.
	 *
	 * wait_consys_ready() returns 0 only when consys-init completed in
	 * this boot AND the MCU ready value is present.  Any error means
	 * "not ready yet" -- do not fall through into PDMA setup.
	 */
	ret = wait_consys_ready(w);
	if (ret) {
		pr_crit("WFWD: CONSYS not ready init=%d stp_wifi=%d mcu+0x600=0x%x, deferring probe\n",
			consys_init_ready, stp_wifi_enabled,
			readl(w->consys_mcu + CONSYS_MCU_READY_OFF));
		ret = -EPROBE_DEFER;
		goto err_unmap;
	}
	pr_crit("WFWD: CONSYS ready init=%d stp_wifi=%d mcu+0x600=0x%x, continuing\n",
		consys_init_ready, stp_wifi_enabled,
		readl(w->consys_mcu + CONSYS_MCU_READY_OFF));
	if ((rd(w, CONNAC_SW_SYNC0) & WIFI_READY_MASK) == WIFI_READY_MASK) {
		pr_crit("WFWD: Wi-Fi already ready, refusing re-download\n");
		ret = -EBUSY;
		goto err_unmap;
	}
	pr_crit("WFWD: probe csr=0x%llx sync0=0x%x\n",
		(unsigned long long)res->start, rd(w, CONNAC_SW_SYNC0));

	ret = wfwdl_load_firmware(w);
	if (ret)
		goto err_unmap;

	w->tx_desc = dma_alloc_coherent(&pdev->dev,
			TX_RING_SZ * sizeof(*w->tx_desc), &w->tx_desc_dma,
			GFP_KERNEL);
	w->cmd_desc = dma_alloc_coherent(&pdev->dev,
			TX_RING_SZ * sizeof(*w->cmd_desc), &w->cmd_desc_dma,
			GFP_KERNEL);
	w->data_tx_desc = dma_alloc_coherent(&pdev->dev,
			TX_DATA_SZ * sizeof(*w->data_tx_desc),
			&w->data_tx_desc_dma, GFP_KERNEL);
	w->data_tx_buf = dma_alloc_coherent(&pdev->dev,
			TX_DATA_SZ * TX_DATA_BUF_SZ, &w->data_tx_buf_dma,
			GFP_KERNEL);
	w->cmd_buf = dma_alloc_coherent(&pdev->dev, CMD_PKT_BUF_SZ,
			&w->cmd_buf_dma, GFP_KERNEL);
	w->rx_desc = dma_alloc_coherent(&pdev->dev,
			RX_EVT_SZ * sizeof(*w->rx_desc), &w->rx_desc_dma,
			GFP_KERNEL);
	w->data_desc = dma_alloc_coherent(&pdev->dev,
			RX_DATA_SZ * sizeof(*w->data_desc), &w->data_desc_dma,
			GFP_KERNEL);
	w->tx_buf = dma_alloc_coherent(&pdev->dev, TX_PKT_BUF_SZ,
			&w->tx_buf_dma, GFP_KERNEL);
	for (i = 0; i < RX_EVT_SZ; i++)
		w->rx_buf[i] = dma_alloc_coherent(&pdev->dev, RX_EVT_BUF_SZ,
			&w->rx_buf_dma[i], GFP_KERNEL);
	for (i = 0; i < RX_DATA_SZ; i++)
		w->data_buf[i] = dma_alloc_coherent(&pdev->dev, RX_DATA_BUF_SZ,
			&w->data_buf_dma[i], GFP_KERNEL);
	if (!w->tx_desc || !w->cmd_desc || !w->data_tx_desc ||
	    !w->data_tx_buf || !w->cmd_buf || !w->rx_desc ||
	    !w->data_desc || !w->tx_buf) {
		ret = -ENOMEM;
		goto err_free;
	}
	for (i = 0; i < RX_EVT_SZ; i++) {
		if (!w->rx_buf[i]) {
			ret = -ENOMEM;
			goto err_free;
		}
	}
	for (i = 0; i < RX_DATA_SZ; i++) {
		if (!w->data_buf[i]) {
			ret = -ENOMEM;
			goto err_free;
		}
	}

	pr_crit("WFWD: dma buffers allocated\n");

	ret = wfwdl_pdma_setup(w);
	if (ret)
		goto err_free;
	ret = wfwdl_download(w);
	if (ret)
		goto err_free;

	for (i = 0; i < 500; i++) {
		if ((rd(w, CONNAC_SW_SYNC0) & WIFI_READY_MASK) ==
		    WIFI_READY_MASK) {
			pr_crit("WFWD: success sync0=0x%x\n",
				rd(w, CONNAC_SW_SYNC0));
			ret = wfwdl_send_basic_config(w);
			if (ret) {
				pr_crit("WFWD: basic config failed %d\n", ret);
				goto err_free;
			}
			w->fw_ready = true;
			ret = wfwdl_netdev_init(w);
			if (ret)
				goto err_free;

			w->irq = platform_get_irq(pdev, 0);
			if (w->irq < 0) {
				pr_crit("WFWD: no wifi IRQ in DT, polling only (%d)\n",
					w->irq);
				w->irq = -1;
			} else {
				ret = devm_request_threaded_irq(&pdev->dev,
					w->irq, NULL, wfwdl_irq_thread,
					IRQF_SHARED | IRQF_ONESHOT,
					"wifi-fwdl", w);
				if (ret) {
					pr_crit("WFWD: request_irq %d failed %d, polling only\n",
						w->irq, ret);
					w->irq = -1;
				} else {
					pr_crit("WFWD: WPDMA IRQ %d registered, polling remains enabled\n",
						w->irq);
				}
			}

			schedule_delayed_work(&w->poll_work,
					      msecs_to_jiffies(10));
			platform_set_drvdata(pdev, w);
			return 0;
		}
		msleep(10);
	}
	pr_crit("WFWD: ready timeout sync0=0x%x\n", rd(w, CONNAC_SW_SYNC0));
	ret = -ETIMEDOUT;

err_free:
	wfwdl_cfg80211_exit(w);
	for (i = 0; i < RX_DATA_SZ; i++)
		if (w->data_buf[i])
			dma_free_coherent(&pdev->dev, RX_DATA_BUF_SZ,
					  w->data_buf[i], w->data_buf_dma[i]);
	for (i = 0; i < RX_EVT_SZ; i++)
		if (w->rx_buf[i])
			dma_free_coherent(&pdev->dev, RX_EVT_BUF_SZ,
					  w->rx_buf[i], w->rx_buf_dma[i]);
	if (w->tx_buf)
		dma_free_coherent(&pdev->dev, TX_PKT_BUF_SZ,
				  w->tx_buf, w->tx_buf_dma);
	if (w->cmd_buf)
		dma_free_coherent(&pdev->dev, CMD_PKT_BUF_SZ,
				  w->cmd_buf, w->cmd_buf_dma);
	if (w->data_tx_buf)
		dma_free_coherent(&pdev->dev, TX_DATA_SZ * TX_DATA_BUF_SZ,
				  w->data_tx_buf, w->data_tx_buf_dma);
	if (w->data_tx_desc)
		dma_free_coherent(&pdev->dev,
				  TX_DATA_SZ * sizeof(*w->data_tx_desc),
				  w->data_tx_desc, w->data_tx_desc_dma);
	if (w->data_desc)
		dma_free_coherent(&pdev->dev, RX_DATA_SZ * sizeof(*w->data_desc),
				  w->data_desc, w->data_desc_dma);
	if (w->rx_desc)
		dma_free_coherent(&pdev->dev, RX_EVT_SZ * sizeof(*w->rx_desc),
				  w->rx_desc, w->rx_desc_dma);
	if (w->cmd_desc)
		dma_free_coherent(&pdev->dev, TX_RING_SZ * sizeof(*w->cmd_desc),
				  w->cmd_desc, w->cmd_desc_dma);
	if (w->tx_desc)
		dma_free_coherent(&pdev->dev, TX_RING_SZ * sizeof(*w->tx_desc),
				  w->tx_desc, w->tx_desc_dma);
err_unmap:
	iounmap(w->emi);
	iounmap(w->consys_mcu);
	return ret;
}

static void wfwdl_remove(struct platform_device *pdev)
{
	struct wfwdl *w = platform_get_drvdata(pdev);
	int i;

	if (!w)
		return;

	wfwdl_cfg80211_exit(w);

	for (i = 0; i < RX_DATA_SZ; i++)
		if (w->data_buf[i])
			dma_free_coherent(&pdev->dev, RX_DATA_BUF_SZ,
					  w->data_buf[i], w->data_buf_dma[i]);
	for (i = 0; i < RX_EVT_SZ; i++)
		if (w->rx_buf[i])
			dma_free_coherent(&pdev->dev, RX_EVT_BUF_SZ,
					  w->rx_buf[i], w->rx_buf_dma[i]);
	if (w->tx_buf)
		dma_free_coherent(&pdev->dev, TX_PKT_BUF_SZ,
				  w->tx_buf, w->tx_buf_dma);
	if (w->cmd_buf)
		dma_free_coherent(&pdev->dev, CMD_PKT_BUF_SZ,
				  w->cmd_buf, w->cmd_buf_dma);
	if (w->data_tx_buf)
		dma_free_coherent(&pdev->dev, TX_DATA_SZ * TX_DATA_BUF_SZ,
				  w->data_tx_buf, w->data_tx_buf_dma);
	if (w->data_tx_desc)
		dma_free_coherent(&pdev->dev,
				  TX_DATA_SZ * sizeof(*w->data_tx_desc),
				  w->data_tx_desc, w->data_tx_desc_dma);
	if (w->data_desc)
		dma_free_coherent(&pdev->dev, RX_DATA_SZ * sizeof(*w->data_desc),
				  w->data_desc, w->data_desc_dma);
	if (w->rx_desc)
		dma_free_coherent(&pdev->dev, RX_EVT_SZ * sizeof(*w->rx_desc),
				  w->rx_desc, w->rx_desc_dma);
	if (w->cmd_desc)
		dma_free_coherent(&pdev->dev, TX_RING_SZ * sizeof(*w->cmd_desc),
				  w->cmd_desc, w->cmd_desc_dma);
	if (w->tx_desc)
		dma_free_coherent(&pdev->dev, TX_RING_SZ * sizeof(*w->tx_desc),
				  w->tx_desc, w->tx_desc_dma);

	if (w->emi)
		iounmap(w->emi);
	if (w->consys_mcu)
		iounmap(w->consys_mcu);

	platform_set_drvdata(pdev, NULL);
	pr_crit("WFWD: remove\n");
}

static const struct of_device_id wfwdl_of_ids[] = {
	{ .compatible = "mediatek,wifi" },
	{ }
};
MODULE_DEVICE_TABLE(of, wfwdl_of_ids);

static struct platform_driver wfwdl_driver = {
	.probe = wfwdl_probe,
	.remove = wfwdl_remove,
	.driver = {
		.name = "wifi-fwdl-fullmac-mt6765",
		.of_match_table = wfwdl_of_ids,
	},
};

static int __init wfwdl_init(void)
{
	struct device_node *np;
	int ret;

	pr_crit("WFWD: module init\n");
	np = of_find_compatible_node(NULL, NULL, "mediatek,wifi");
	pr_crit("WFWD: DT node %s\n", np ? "found" : "missing");
	of_node_put(np);

	ret = platform_driver_register(&wfwdl_driver);
	if (ret)
		pr_crit("WFWD: register failed %d\n", ret);
	return ret;
}

static void __exit wfwdl_exit(void)
{
	platform_driver_unregister(&wfwdl_driver);
	pr_crit("WFWD: module exit\n");
}

module_init(wfwdl_init);
module_exit(wfwdl_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6765 CONSYS Wi-Fi cfg80211 fullmac driver (WIP)");
