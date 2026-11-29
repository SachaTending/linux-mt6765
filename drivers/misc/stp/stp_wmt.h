/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal on-wire WMT packet format, mirrored from vendor wmt_core.h.
 * Only the fields needed by the basic Wi-Fi client are defined here.
 */
#ifndef _STP_WMT_H
#define _STP_WMT_H

#include <linux/types.h>

#define WMT_PKT_TYPE_CMD		1
#define WMT_PKT_TYPE_EVENT		2

#define WMT_OPCODE_FUNC_CTRL		6

#define WMT_HDR_LEN			4
#define WMT_STS_LEN			1
#define WMT_FUNC_CTRL_PARAM_LEN		2

/* ENUM_WMTDRV_TYPE_T values from vendor wmt_exp.h. */
#define WMT_DRV_WIFI			3
#define WMT_DRV_WMT			4

struct wmt_pkt {
	u8 type;
	u8 opcode;
	u16 len;			/* little endian */
	u8 param[];
} __packed;

#endif /* _STP_WMT_H */
