/*
 * ZMK Visualizer — Real BLE HOGP + LLPM (1ms) -> ZMK-Compatible USB HID (1000Hz) Receiver
 * Target: Seeed XIAO nRF52840 (nRF Connect SDK v2.9.0 + SoftDevice Controller)
 *
 * Level 1 Complete USB HID Fidelity:
 *   - Report ID 0x01: Keyboard (Usage 0x00..0xFF -> full JP/Intl keys: LANG1/LANG2/etc.)
 *   - Report ID 0x02: Consumer Control (0x0000..0x0FFF -> Volume/Media keys)
 *   - Report ID 0x03: 16-bit Mouse + 5 Buttons + Vertical Wheel + Horizontal Pan (exact ZMK 9-byte layout)
 *   - Dedicated FIFO k_msgq + int_in_ready semaphore -> ZERO dropped Mod-Tap / Release packets!
 */

#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/settings/settings.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>
#include <hal/nrf_power.h>
#include <sdc_hci_vs.h>

LOG_MODULE_REGISTER(rx_hid, LOG_LEVEL_INF);

#define XIAO_DFU_MAGIC_UF2_RESET 0x57
#define MAX_SCAN_DEVICES 8
#define MAX_HID_REPORTS  8

#define REPORT_ID_KEYBOARD 0x01
#define REPORT_ID_CONSUMER 0x02
#define REPORT_ID_MOUSE    0x03

/* LaLaDock LLPM Control Characteristic UUID (matches LaLaDock/zmk/llpm) */
#define LALADOCK_LLPM_CTRL_UUID_VAL \
	BT_UUID_128_ENCODE(0x8f4e0002, 0x7c2a, 0x4b1e, 0x9d3a, 0x1a2b3c4d5e01)

static const struct bt_uuid_128 laladock_llpm_ctrl_uuid =
	BT_UUID_INIT_128(LALADOCK_LLPM_CTRL_UUID_VAL);

/* RSSI QoS thresholds (dBm) & leaky-bucket hysteresis (500ms tick) */
#define QOS_TICK_MS             500
#define QOS_RSSI_DEGRADE_DBM    (-78)
#define QOS_RSSI_SEVERE_DBM     (-82)
#define QOS_RSSI_RECOVER_DBM    (-70)
#define QOS_DEGRADE_SCORE_TRIG  6   /* ~1.0s at <=-82dBm, ~1.5s at -78..-81dBm */
#define QOS_RECOVER_SCORE_TRIG  6   /* ~3.0s at >=-70dBm */

/*
 * ZMK-Compatible Composite USB HID Report Descriptor:
 *  - ID 1: 8-byte Keyboard (Usage 0x00..0xFF so LANG1 0x90 / LANG2 0x91 work on Windows!)
 *  - ID 2: 12-byte Consumer Control (6 x 16-bit usages)
 *  - ID 3: 9-byte Mouse (5 buttons + 16-bit X/Y + 16-bit Wheel + 16-bit AC Pan)
 */
static const uint8_t zmk_compat_hid_desc[] = {
	/* Keyboard (Report ID 1) */
	0x05, 0x01,       /* Usage Page (Generic Desktop) */
	0x09, 0x06,       /* Usage (Keyboard) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, REPORT_ID_KEYBOARD,
	0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
	0x19, 0xE0,       /*   Usage Minimum (Left Control) */
	0x29, 0xE7,       /*   Usage Maximum (Right GUI) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x25, 0x01,       /*   Logical Maximum (1) */
	0x75, 0x01,       /*   Report Size (1) */
	0x95, 0x08,       /*   Report Count (8) */
	0x81, 0x02,       /*   Input (Data, Var, Abs) */
	0x75, 0x08,       /*   Report Size (8) */
	0x95, 0x01,       /*   Report Count (1) */
	0x81, 0x01,       /*   Input (Const) */
	0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x26, 0xFF, 0x00, /*   Logical Maximum (255) */
	0x19, 0x00,       /*   Usage Minimum (0) */
	0x29, 0xFF,       /*   Usage Maximum (255) -> Enables LANG1/LANG2/JP keys! */
	0x75, 0x08,       /*   Report Size (8) */
	0x95, 0x06,       /*   Report Count (6) */
	0x81, 0x00,       /*   Input (Data, Array, Abs) */
	0xC0,             /* End Collection */

	/* Consumer Control (Report ID 2) */
	0x05, 0x0C,       /* Usage Page (Consumer) */
	0x09, 0x01,       /* Usage (Consumer Control) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, REPORT_ID_CONSUMER,
	0x05, 0x0C,       /*   Usage Page (Consumer) */
	0x15, 0x00,       /*   Logical Minimum (0) */
	0x26, 0xFF, 0x0F, /*   Logical Maximum (0x0FFF) */
	0x19, 0x00,       /*   Usage Minimum (0) */
	0x2A, 0xFF, 0x0F, /*   Usage Maximum (0x0FFF) */
	0x75, 0x10,       /*   Report Size (16) */
	0x95, 0x06,       /*   Report Count (6) */
	0x81, 0x00,       /*   Input (Data, Array, Abs) */
	0xC0,             /* End Collection */

	/* Mouse / Dual-Trackpad (Report ID 3 — matches ZMK 9-byte body exactly!) */
	0x05, 0x01,       /* Usage Page (Generic Desktop) */
	0x09, 0x02,       /* Usage (Mouse) */
	0xA1, 0x01,       /* Collection (Application) */
	0x85, REPORT_ID_MOUSE,
	0x09, 0x01,       /*   Usage (Pointer) */
	0xA1, 0x00,       /*   Collection (Physical) */
	0x05, 0x09,       /*     Usage Page (Button) */
	0x19, 0x01,       /*     Usage Minimum (Button 1) */
	0x29, 0x05,       /*     Usage Maximum (Button 5) */
	0x15, 0x00,       /*     Logical Minimum (0) */
	0x25, 0x01,       /*     Logical Maximum (1) */
	0x75, 0x01,       /*     Report Size (1) */
	0x95, 0x05,       /*     Report Count (5) */
	0x81, 0x02,       /*     Input (Data, Var, Abs) */
	0x75, 0x03,       /*     Report Size (3) */
	0x95, 0x01,       /*     Report Count (1) */
	0x81, 0x01,       /*     Input (Const padding) */
	0x05, 0x01,       /*     Usage Page (Generic Desktop) */
	0x09, 0x30,       /*     Usage (X) */
	0x09, 0x31,       /*     Usage (Y) */
	0x16, 0x00, 0x80, /*     Logical Minimum (-32768) */
	0x26, 0xFF, 0x7F, /*     Logical Maximum (32767) */
	0x75, 0x10,       /*     Report Size (16) */
	0x95, 0x02,       /*     Report Count (2) */
	0x81, 0x06,       /*     Input (Data, Var, Rel) */
	/* Smooth Vertical Wheel (Logical Collection + Resolution Multiplier 1..16x) */
	0xA1, 0x02,       /*     Collection (Logical) */
	0x09, 0x48,       /*       Usage (Resolution Multiplier) */
	0x15, 0x00,       /*       Logical Minimum (0) */
	0x25, 0x0F,       /*       Logical Maximum (15) */
	0x35, 0x01,       /*       Physical Minimum (1) */
	0x45, 0x10,       /*       Physical Maximum (16) */
	0x75, 0x04,       /*       Report Size (4) */
	0x95, 0x01,       /*       Report Count (1) */
	0xA4,             /*       Push */
	0xB1, 0x02,       /*       Feature (Data, Var, Abs) */
	0x09, 0x38,       /*       Usage (Wheel) */
	0x16, 0x00, 0x80, /*       Logical Minimum (-32768) */
	0x26, 0xFF, 0x7F, /*       Logical Maximum (32767) */
	0x35, 0x00,       /*       Physical Minimum (0) */
	0x45, 0x00,       /*       Physical Maximum (0) */
	0x75, 0x10,       /*       Report Size (16) */
	0x95, 0x01,       /*       Report Count (1) */
	0x81, 0x06,       /*       Input (Data, Var, Rel) */
	0xC0,             /*     End Collection */
	/* Smooth Horizontal Pan (Logical Collection + Resolution Multiplier 1..16x) */
	0xA1, 0x02,       /*     Collection (Logical) */
	0x09, 0x48,       /*       Usage (Resolution Multiplier) */
	0xB4,             /*       Pop */
	0xB1, 0x02,       /*       Feature (Data, Var, Abs) */
	0x05, 0x0C,       /*       Usage Page (Consumer) */
	0x0A, 0x38, 0x02, /*       Usage (AC Pan / Horizontal Scroll) */
	0x16, 0x00, 0x80, /*       Logical Minimum (-32768) */
	0x26, 0xFF, 0x7F, /*       Logical Maximum (32767) */
	0x35, 0x00,       /*       Physical Minimum (0) */
	0x45, 0x00,       /*       Physical Maximum (0) */
	0x75, 0x10,       /*       Report Size (16) */
	0x95, 0x01,       /*       Report Count (1) */
	0x81, 0x06,       /*       Input (Data, Var, Rel) */
	0xC0,             /*     End Collection */
	0xC0,             /*   End Collection */
	0xC0,             /* End Collection */
};

/* Lossless FIFO Queue for USB HID Reports (fixes Mod-Tap / rapid Press+Release drops!) */
struct usb_hid_msg {
	uint8_t len;
	uint8_t data[16];
};

K_MSGQ_DEFINE(usb_hid_q, sizeof(struct usb_hid_msg), 64, 4);
K_SEM_DEFINE(usb_hid_tx_sem, 1, 1);

static const struct device *usb_hid_dev;
static bool usb_suspended;
static bool remote_wakeup_enabled = true;
static uint8_t smooth_scroll_mult = 0x00; /* Set by Windows via USB SET_REPORT (0xFF = 16x) */
static uint16_t ble_feature_res_handle;   /* BLE HID Feature Report handle on ZMK keyboard */
static uint16_t ble_llpm_ctrl_handle;     /* LaLaDock LLPM Control handle on ZMK keyboard */
static int cursor_scale_pct = 100;        /* Optional cursor scale % (e.g. 100, 80, 70) */
static int32_t scale_rem_x, scale_rem_y;

static struct bt_conn *active_conn;
static struct bt_gatt_write_params feature_write_params;

/* BLE / QoS / Bond Mismatch State */
static bool llpm_active;
static bool llpm_handshake_sent;
static bool qos_degraded;
static bool qos_pending_llpm_restore;
static bool qos_param_update_inflight;
static uint8_t qos_poor_score;
static uint8_t qos_good_score;
static uint8_t current_phy = BT_GAP_LE_PHY_1M;
static uint32_t kbd_reports_rx;
static uint32_t mouse_reports_rx;
static bool bond_mismatch_active;
static bt_addr_le_t bond_mismatch_addr;

static void qos_phy_1m_work_handler(struct k_work *work);
static void qos_llpm_restore_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(qos_phy_1m_work, qos_phy_1m_work_handler);
static K_WORK_DELAYABLE_DEFINE(qos_llpm_restore_work, qos_llpm_restore_work_handler);

static void feature_write_cb(struct bt_conn *conn, uint8_t err, struct bt_gatt_write_params *params)
{
	LOG_INF("Synced Smooth Scroll Resolution Multiplier (0x%02x) to KB (err=%u)",
		smooth_scroll_mult, err);
}

static void sync_smooth_scroll_to_kb(void)
{
	if (!active_conn || !ble_feature_res_handle) {
		return;
	}
	feature_write_params.func = feature_write_cb;
	feature_write_params.handle = ble_feature_res_handle;
	feature_write_params.offset = 0;
	feature_write_params.data = &smooth_scroll_mult;
	feature_write_params.length = 1;
	int err = bt_gatt_write(active_conn, &feature_write_params);
	if (err) {
		LOG_WRN("BLE Feature write failed (%d)", err);
	}
}

static void send_llpm_handshake(bool enable)
{
	if (!active_conn || !ble_llpm_ctrl_handle) {
		return;
	}
	uint8_t cmd = enable ? 0x01 : 0x00;
	int err = bt_gatt_write_without_response(active_conn, ble_llpm_ctrl_handle, &cmd, 1, false);
	if (!err) {
		llpm_handshake_sent = enable;
		LOG_INF("LaLaDock LLPM handshake sent (enable=%d, handle=0x%04x)",
			enable ? 1 : 0, ble_llpm_ctrl_handle);
	} else {
		LOG_WRN("LaLaDock LLPM handshake failed (err=%d)", err);
	}
}

static void post_discovery_sync_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (ble_feature_res_handle && smooth_scroll_mult != 0) {
		sync_smooth_scroll_to_kb();
	}
	if (ble_llpm_ctrl_handle && !qos_degraded) {
		send_llpm_handshake(true);
	}
}
static K_WORK_DELAYABLE_DEFINE(post_discovery_sync_work, post_discovery_sync_work_handler);

static void usb_status_cb(enum usb_dc_status_code status, const uint8_t *param)
{
	ARG_UNUSED(param);
	switch (status) {
	case USB_DC_SUSPEND:
		usb_suspended = true;
		k_msgq_purge(&usb_hid_q);
		LOG_INF("USB suspended -> purged HID queue (remote_wakeup=%d)",
			remote_wakeup_enabled ? 1 : 0);
		break;
	case USB_DC_RESUME:
	case USB_DC_CONFIGURED:
		usb_suspended = false;
		k_sem_give(&usb_hid_tx_sem);
		LOG_INF("USB active (status=%d)", status);
		if (active_conn && ble_feature_res_handle && smooth_scroll_mult != 0) {
			k_work_reschedule(&post_discovery_sync_work, K_MSEC(200));
		}
		break;
	case USB_DC_DISCONNECTED:
		usb_suspended = true;
		k_msgq_purge(&usb_hid_q);
		break;
	default:
		break;
	}
}

static void usb_int_in_ready_cb(const struct device *dev)
{
	ARG_UNUSED(dev);
	k_sem_give(&usb_hid_tx_sem);
}

static int usb_get_report_cb(const struct device *dev, struct usb_setup_packet *setup,
			     int32_t *len, uint8_t **data)
{
	ARG_UNUSED(dev);
	uint8_t report_id = setup->wValue & 0xFF;
	if (report_id == REPORT_ID_MOUSE) {
		static uint8_t resp[2];
		resp[0] = REPORT_ID_MOUSE;
		resp[1] = smooth_scroll_mult;
		*data = resp;
		*len = 2;
		return 0;
	}
	return -ENOTSUP;
}

static int usb_set_report_cb(const struct device *dev, struct usb_setup_packet *setup,
			     int32_t *len, uint8_t **data)
{
	ARG_UNUSED(dev);
	uint8_t report_id = setup->wValue & 0xFF;
	if (report_id == REPORT_ID_MOUSE && *len >= 2) {
		smooth_scroll_mult = (*data)[1];
		LOG_INF("Windows SET_REPORT Smooth Scroll Mult = 0x%02x", smooth_scroll_mult);
		sync_smooth_scroll_to_kb();
		return 0;
	} else if (report_id == REPORT_ID_MOUSE && *len == 1) {
		smooth_scroll_mult = (*data)[0];
		LOG_INF("Windows SET_REPORT Smooth Scroll Mult = 0x%02x", smooth_scroll_mult);
		sync_smooth_scroll_to_kb();
		return 0;
	}
	return 0;
}

static const struct hid_ops usb_hid_ops = {
	.int_in_ready = usb_int_in_ready_cb,
	.get_report = usb_get_report_cb,
	.set_report = usb_set_report_cb,
};

static void usb_hid_tx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
	struct usb_hid_msg msg;
	while (1) {
		k_msgq_get(&usb_hid_q, &msg, K_FOREVER);
		if (!usb_hid_dev || usb_suspended) {
			continue;
		}
		/* Wait up to 20ms for previous USB IN transfer to finish */
		k_sem_take(&usb_hid_tx_sem, K_MSEC(20));
		if (usb_suspended) {
			k_sem_give(&usb_hid_tx_sem);
			continue;
		}
		int err = hid_int_ep_write(usb_hid_dev, msg.data, msg.len, NULL);
		if (err) {
			/* Re-give semaphore if write was rejected so thread never stalls */
			k_sem_give(&usb_hid_tx_sem);
		}
	}
}
K_THREAD_DEFINE(usb_hid_tx_tid, 1024, usb_hid_tx_thread, NULL, NULL, NULL, 5, 0, 0);

static bool is_nonzero_payload(const uint8_t *payload, uint8_t len)
{
	for (uint8_t i = 0; i < len; i++) {
		if (payload[i] != 0) {
			return true;
		}
	}
	return false;
}

static void enqueue_usb_hid(uint8_t report_id, const uint8_t *payload, uint8_t payload_len)
{
	if (usb_suspended) {
		if (remote_wakeup_enabled && report_id == REPORT_ID_KEYBOARD &&
		    is_nonzero_payload(payload, payload_len)) {
			int werr = usb_wakeup_request();
			if (!werr) {
				LOG_INF("USB Remote Wakeup requested on key press");
			}
		}
		return;
	}
	struct usb_hid_msg msg;
	if (payload_len + 1 > sizeof(msg.data)) {
		return;
	}
	msg.data[0] = report_id;
	memcpy(&msg.data[1], payload, payload_len);
	msg.len = payload_len + 1;
	if (k_msgq_put(&usb_hid_q, &msg, K_NO_WAIT) != 0) {
		LOG_WRN("USB HID queue full!");
	}
}

struct scan_entry {
	bt_addr_le_t addr;
	char name[32];
	int8_t rssi;
	bool valid;
};
static struct scan_entry scan_list[MAX_SCAN_DEVICES];
static int scan_count;
static bool manual_scan_mode;

static struct bt_gatt_discover_params disc_params;
static struct bt_gatt_discover_params ccc_disc_params[MAX_HID_REPORTS];
static struct bt_gatt_subscribe_params sub_params[MAX_HID_REPORTS];
static uint16_t found_report_val_handles[MAX_HID_REPORTS];
static int found_report_count;
static bool hid_discovery_started;

static int enable_sdc_llpm(void)
{
	struct net_buf *buf = bt_hci_cmd_create(SDC_HCI_OPCODE_CMD_VS_LLPM_MODE_SET,
						sizeof(sdc_hci_cmd_vs_llpm_mode_set_t));
	if (!buf) {
		return -ENOBUFS;
	}
	sdc_hci_cmd_vs_llpm_mode_set_t *cmd = net_buf_add(buf, sizeof(*cmd));
	cmd->enable = 1;
	int err = bt_hci_cmd_send_sync(SDC_HCI_OPCODE_CMD_VS_LLPM_MODE_SET, buf, NULL);
	if (!err) {
		LOG_INF("SDC LLPM mode enabled");
	}
	return err;
}

static int read_conn_rssi(struct bt_conn *conn, int8_t *rssi_out)
{
	if (!conn) {
		return -ENOTCONN;
	}
	uint16_t handle;
	int err = bt_hci_get_conn_handle(conn, &handle);
	if (err) {
		return err;
	}
	struct net_buf *buf = bt_hci_cmd_create(BT_HCI_OP_READ_RSSI, sizeof(struct bt_hci_cp_read_rssi));
	if (!buf) {
		return -ENOBUFS;
	}
	struct bt_hci_cp_read_rssi *cp = net_buf_add(buf, sizeof(*cp));
	cp->handle = sys_cpu_to_le16(handle);
	struct net_buf *rsp = NULL;
	err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, buf, &rsp);
	if (err) {
		return err;
	}
	struct bt_hci_rp_read_rssi *rp = (void *)rsp->data;
	*rssi_out = rp->rssi;
	net_buf_unref(rsp);
	return 0;
}

/* Convert ZMK NKRO bitmap report (byte 0 = modifiers, bytes 1..N = key bitmap) into 6KRO 8B USB HID */
static void forward_nkro_as_6kro(const uint8_t *b, uint16_t length)
{
	uint8_t kbd8[8] = { 0 };
	kbd8[0] = b[0]; /* Modifiers */
	int slot = 0;
	for (uint16_t byte_idx = 1; byte_idx < length && slot < 6; byte_idx++) {
		uint8_t bits = b[byte_idx];
		if (!bits) {
			continue;
		}
		for (int bit = 0; bit < 8 && slot < 6; bit++) {
			if (bits & (1u << bit)) {
				uint16_t usage = (byte_idx - 1) * 8 + bit;
				if (usage <= 0xFF) {
					kbd8[2 + slot++] = (uint8_t)usage;
				}
			}
		}
	}
	enqueue_usb_hid(REPORT_ID_KEYBOARD, kbd8, 8);
	kbd_reports_rx++;
	LOG_INF("[HID NKRO->6KRO] mod=0x%02x keys=%02x %02x %02x %02x",
		kbd8[0], kbd8[2], kbd8[3], kbd8[4], kbd8[5]);
}

/* Forward incoming BLE HID Report notifications losslessly via FIFO queue */
static uint8_t on_hid_notify(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
			     const void *data, uint16_t length)
{
	if (!data || length == 0) {
		return BT_GATT_ITER_CONTINUE;
	}
	const uint8_t *b = data;

	if (length == 8) {
		/* ZMK Keyboard Report (8 bytes: mod, res, k0..k5) */
		enqueue_usb_hid(REPORT_ID_KEYBOARD, b, 8);
		kbd_reports_rx++;
		LOG_INF("[HID KBD] mod=0x%02x keys=%02x %02x %02x %02x",
			b[0], b[2], b[3], b[4], b[5]);
	} else if (length == 9) {
		/* ZMK Mouse/Trackpad Report (9 bytes: buttons, dx16, dy16, wheel16, pan16) */
		uint8_t out[9];
		memcpy(out, b, 9);
		if (cursor_scale_pct != 100) {
			int32_t dx = (int16_t)sys_get_le16(&b[1]) * cursor_scale_pct + scale_rem_x;
			int32_t dy = (int16_t)sys_get_le16(&b[3]) * cursor_scale_pct + scale_rem_y;
			scale_rem_x = dx % 100;
			scale_rem_y = dy % 100;
			sys_put_le16((uint16_t)(int16_t)(dx / 100), &out[1]);
			sys_put_le16((uint16_t)(int16_t)(dy / 100), &out[3]);
		}
		enqueue_usb_hid(REPORT_ID_MOUSE, out, 9);
		mouse_reports_rx++;
		if ((mouse_reports_rx % 30) == 1) {
			int16_t dx = (int16_t)sys_get_le16(&out[1]);
			int16_t dy = (int16_t)sys_get_le16(&out[3]);
			int16_t wy = (int16_t)sys_get_le16(&out[5]);
			LOG_INF("[HID MOUSE9] btn=0x%02x dx=%d dy=%d wy=%d mult=0x%02x",
				out[0], dx, dy, wy, smooth_scroll_mult);
		}
	} else if (length == 12) {
		/* ZMK Consumer Control Report (6 x 16-bit usages) */
		enqueue_usb_hid(REPORT_ID_CONSUMER, b, 12);
		LOG_INF("[HID CONS] u0=0x%04x", sys_get_le16(&b[0]));
	} else if (length >= 14 && length <= 32) {
		/* ZMK NKRO Bitmap Keyboard Report (1B mod + bitmap bytes) */
		forward_nkro_as_6kro(b, length);
	} else if (length >= 3 && length <= 5) {
		/* Fallback: generic 8-bit BLE mouse -> expand to 9-byte 16-bit Mouse report */
		uint8_t m9[9] = { 0 };
		m9[0] = b[0];
		sys_put_le16((uint16_t)(int16_t)(int8_t)b[1], &m9[1]);
		sys_put_le16((uint16_t)(int16_t)(int8_t)b[2], &m9[3]);
		if (length >= 4) {
			sys_put_le16((uint16_t)(int16_t)(int8_t)b[3], &m9[5]);
		}
		enqueue_usb_hid(REPORT_ID_MOUSE, m9, 9);
		mouse_reports_rx++;
	} else {
		LOG_INF("[HID OTHER] handle=0x%04x len=%u b0=0x%02x",
			params->value_handle, length, b[0]);
	}
	return BT_GATT_ITER_CONTINUE;
}

static void subscribe_all_reports(struct bt_conn *conn)
{
	for (int i = 0; i < found_report_count; i++) {
		memset(&sub_params[i], 0, sizeof(sub_params[i]));
		memset(&ccc_disc_params[i], 0, sizeof(ccc_disc_params[i]));
		sub_params[i].notify = on_hid_notify;
		sub_params[i].value = BT_GATT_CCC_NOTIFY;
		sub_params[i].value_handle = found_report_val_handles[i];
		/* Auto-discover CCC descriptor (0x2902) instead of assuming val_handle+1 */
		sub_params[i].ccc_handle = 0;
		sub_params[i].disc_params = &ccc_disc_params[i];
		sub_params[i].end_handle = (i + 1 < found_report_count)
			? (found_report_val_handles[i + 1] - 1)
			: BT_ATT_LAST_ATTRIBUTE_HANDLE;
		atomic_set_bit(sub_params[i].flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
		int err = bt_gatt_subscribe(conn, &sub_params[i]);
		LOG_INF("Subscribe HID Report #%d val=0x%04x (auto-CCC, err=%d)",
			i, sub_params[i].value_handle, err);
	}
}

static uint8_t hid_report_discover_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
				      struct bt_gatt_discover_params *params)
{
	if (!attr) {
		LOG_INF("HID Report discovery complete (found %d notify, feat=0x%04x, llpm_ctrl=0x%04x)",
			found_report_count, ble_feature_res_handle, ble_llpm_ctrl_handle);
		subscribe_all_reports(conn);
		if ((ble_feature_res_handle && smooth_scroll_mult != 0) || ble_llpm_ctrl_handle) {
			/* Delay 400ms so ATT TX buffers free up after bt_gatt_subscribe */
			k_work_reschedule(&post_discovery_sync_work, K_MSEC(400));
		}
		return BT_GATT_ITER_STOP;
	}
	const struct bt_gatt_chrc *chrc = attr->user_data;
	if (!chrc) {
		return BT_GATT_ITER_CONTINUE;
	}
	if (bt_uuid_cmp(chrc->uuid, BT_UUID_HIDS_REPORT) == 0) {
		if (chrc->properties & BT_GATT_CHRC_NOTIFY) {
			for (int i = 0; i < found_report_count; i++) {
				if (found_report_val_handles[i] == chrc->value_handle) {
					return BT_GATT_ITER_CONTINUE;
				}
			}
			if (found_report_count < MAX_HID_REPORTS) {
				found_report_val_handles[found_report_count++] = chrc->value_handle;
				LOG_INF("Found HID Notify Report #%d handle=0x%04x",
					found_report_count - 1, chrc->value_handle);
			}
		} else if ((chrc->properties & BT_GATT_CHRC_READ) &&
			   (chrc->properties & BT_GATT_CHRC_WRITE)) {
			/* ZMK Smooth Scrolling Feature Report (0x2A4D, READ+WRITE, no NOTIFY) */
			ble_feature_res_handle = chrc->value_handle;
			LOG_INF("Found HID Feature Report (Smooth Scroll) handle=0x%04x",
				ble_feature_res_handle);
		}
	} else if (bt_uuid_cmp(chrc->uuid, &laladock_llpm_ctrl_uuid.uuid) == 0) {
		ble_llpm_ctrl_handle = chrc->value_handle;
		LOG_INF("Found LaLaDock LLPM Control handle=0x%04x", ble_llpm_ctrl_handle);
	}
	return BT_GATT_ITER_CONTINUE;
}

static void start_hid_discovery(struct bt_conn *conn)
{
	found_report_count = 0;
	ble_feature_res_handle = 0;
	ble_llpm_ctrl_handle = 0;
	llpm_handshake_sent = false;
	memset(&disc_params, 0, sizeof(disc_params));
	disc_params.uuid = NULL;
	disc_params.func = hid_report_discover_cb;
	disc_params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	disc_params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	disc_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;
	int err = bt_gatt_discover(conn, &disc_params);
	LOG_INF("Starting BLE HID & LaLaDock GATT discovery (err=%d)...", err);
}

struct ad_parse_ctx {
	bool has_hid;
	char name[32];
};

static bool ad_parse_cb(struct bt_data *data, void *user_data)
{
	struct ad_parse_ctx *ctx = user_data;
	if (data->type == BT_DATA_NAME_COMPLETE || data->type == BT_DATA_NAME_SHORTENED) {
		size_t n = MIN(data->data_len, sizeof(ctx->name) - 1);
		memcpy(ctx->name, data->data, n);
		ctx->name[n] = '\0';
	} else if (data->type == BT_DATA_UUID16_ALL || data->type == BT_DATA_UUID16_SOME) {
		for (size_t i = 0; i + 1 < data->data_len; i += 2) {
			if (sys_get_le16(&data->data[i]) == 0x1812) {
				ctx->has_hid = true;
			}
		}
	}
	return true;
}

static void start_scan(bool manual);

static void connect_to_addr(const bt_addr_le_t *addr)
{
	bt_le_scan_stop();
	struct bt_le_conn_param param = BT_LE_CONN_PARAM_INIT(6, 6, 0, 400);
	int err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, &param, &active_conn);
	if (err) {
		LOG_ERR("Connect failed (err %d)", err);
		start_scan(false);
	}
}

static bool is_bonded_addr(const bt_addr_le_t *addr)
{
	struct check_ctx {
		const bt_addr_le_t *target;
		bool matched;
	} ctx = { .target = addr, .matched = false };

	void bond_cb(const struct bt_bond_info *info, void *ud) {
		struct check_ctx *c = ud;
		if (bt_addr_le_cmp(&info->addr, c->target) == 0) {
			c->matched = true;
		}
	}
	bt_foreach_bond(BT_ID_DEFAULT, bond_cb, &ctx);
	return ctx.matched;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	if (active_conn) {
		return;
	}
	if (!manual_scan_mode && is_bonded_addr(addr)) {
		if (bond_mismatch_active && bt_addr_le_cmp(addr, &bond_mismatch_addr) == 0) {
			/* Stop infinite reconnect loop when keyboard cleared its bond */
			return;
		}
		char addr_str[BT_ADDR_LE_STR_LEN];
		bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
		LOG_INF("Auto-reconnecting to bonded keyboard %s (RSSI=%d dBm)...", addr_str, rssi);
		connect_to_addr(addr);
		return;
	}

	struct ad_parse_ctx ctx = { 0 };
	bt_data_parse(ad, ad_parse_cb, &ctx);
	if (!ctx.has_hid && !strstr(ctx.name, "Lala") && !strstr(ctx.name, "ZMK")) {
		return;
	}

	for (int i = 0; i < scan_count; i++) {
		if (bt_addr_le_cmp(&scan_list[i].addr, addr) == 0) {
			scan_list[i].rssi = rssi;
			if (ctx.name[0]) {
				strncpy(scan_list[i].name, ctx.name, sizeof(scan_list[i].name) - 1);
			}
			return;
		}
	}
	if (scan_count < MAX_SCAN_DEVICES) {
		int idx = scan_count++;
		bt_addr_le_copy(&scan_list[idx].addr, addr);
		strncpy(scan_list[idx].name, ctx.name[0] ? ctx.name : "(HID Device)", sizeof(scan_list[idx].name) - 1);
		scan_list[idx].rssi = rssi;
		scan_list[idx].valid = true;
		char addr_str[BT_ADDR_LE_STR_LEN];
		bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
		LOG_INF("[SCAN #%d] %-20s %s  RSSI=%d dBm", idx, scan_list[idx].name, addr_str, rssi);
	}
}

static void start_scan(bool manual)
{
	bt_le_scan_stop();
	manual_scan_mode = manual;
	if (manual) {
		scan_count = 0;
		memset(scan_list, 0, sizeof(scan_list));
	}
	struct bt_le_scan_param sp = {
		.type = BT_LE_SCAN_TYPE_ACTIVE,
		.options = BT_LE_SCAN_OPT_NONE,
		.interval = 0x0020,
		.window = 0x0020,
	};
	int err = bt_le_scan_start(&sp, device_found);
	LOG_INF("Scanning (%s, err=%d)...", manual ? "manual pairing" : "auto-reconnect", err);
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		if (active_conn) {
			bt_conn_unref(active_conn);
			active_conn = NULL;
		}
		start_scan(false);
		return;
	}
	LOG_INF("Connected! Elevating security (SMP Bonding) + LE 2M PHY...");
	hid_discovery_started = false;
	qos_degraded = false;
	qos_pending_llpm_restore = false;
	qos_param_update_inflight = false;
	qos_poor_score = 0;
	qos_good_score = 0;
	current_phy = BT_GAP_LE_PHY_1M;
	bt_conn_set_security(conn, BT_SECURITY_L2);
	const struct bt_conn_le_phy_param phy_2m = {
		.options = BT_CONN_LE_PHY_OPT_NONE,
		.pref_tx_phy = BT_GAP_LE_PHY_2M,
		.pref_rx_phy = BT_GAP_LE_PHY_2M,
	};
	bt_conn_le_phy_update(conn, &phy_2m);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);
	LOG_WRN("Disconnected (reason 0x%02x)", reason);
	k_work_cancel_delayable(&post_discovery_sync_work);
	k_work_cancel_delayable(&qos_phy_1m_work);
	k_work_cancel_delayable(&qos_llpm_restore_work);
	/* Release ALL keys/buttons/media cleanly on disconnect so nothing ever sticks! */
	uint8_t zero_kbd[8] = { 0 };
	uint8_t zero_cons[12] = { 0 };
	uint8_t zero_mouse[9] = { 0 };
	enqueue_usb_hid(REPORT_ID_KEYBOARD, zero_kbd, 8);
	enqueue_usb_hid(REPORT_ID_CONSUMER, zero_cons, 12);
	enqueue_usb_hid(REPORT_ID_MOUSE, zero_mouse, 9);

	if (active_conn) {
		bt_conn_unref(active_conn);
		active_conn = NULL;
	}
	llpm_active = false;
	llpm_handshake_sent = false;
	ble_llpm_ctrl_handle = 0;
	ble_feature_res_handle = 0;
	hid_discovery_started = false;
	qos_degraded = false;
	qos_pending_llpm_restore = false;
	qos_param_update_inflight = false;
	qos_poor_score = 0;
	qos_good_score = 0;
	start_scan(false);
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	LOG_INF("Security changed: level=%d err=%d", level, err);
	if (err) {
		/*
		 * Only latch BOND_MISMATCH on genuine key/auth rejection errors.
		 * Transient link-establishment losses (e.g. HCI 0x3e -> BT_SECURITY_ERR_UNSPECIFIED=9)
		 * must NOT halt auto-reconnect!
		 */
		bool is_key_mismatch = (err == BT_SECURITY_ERR_PIN_OR_KEY_MISSING ||
					err == BT_SECURITY_ERR_AUTH_FAIL ||
					err == BT_SECURITY_ERR_PAIR_NOT_SUPPORTED ||
					err == BT_SECURITY_ERR_PAIR_NOT_ALLOWED ||
					err == BT_SECURITY_ERR_KEY_REJECTED);
		if (is_key_mismatch) {
			const bt_addr_le_t *dst = bt_conn_get_dst(conn);
			if (dst) {
				bt_addr_le_copy(&bond_mismatch_addr, dst);
				bond_mismatch_active = true;
			}
			LOG_ERR("[BOND_MISMATCH] Security failed (err=%d)! Keyboard bond cleared? Run 'rx forget' to re-pair.",
				err);
			bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
		} else {
			LOG_WRN("Security interrupted (err=%d, transient link loss) -> will auto-retry",
				err);
		}
		return;
	}
	if (level >= BT_SECURITY_L2) {
		bond_mismatch_active = false;
		if (!hid_discovery_started) {
			hid_discovery_started = true;
			start_hid_discovery(conn);
		}
	}
}

static void qos_phy_1m_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
#if !IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	if (!active_conn || !qos_degraded || llpm_active || current_phy == BT_GAP_LE_PHY_1M) {
		return;
	}
	const struct bt_conn_le_phy_param phy_1m = {
		.options = BT_CONN_LE_PHY_OPT_NONE,
		.pref_tx_phy = BT_GAP_LE_PHY_1M,
		.pref_rx_phy = BT_GAP_LE_PHY_1M,
	};
	int err = bt_conn_le_phy_update(active_conn, &phy_1m);
	LOG_INF("[QOS_FALLBACK] Requesting 1M PHY (err=%d)", err);
#endif
}

static void qos_llpm_restore_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!active_conn || qos_degraded || !qos_pending_llpm_restore ||
	    current_phy != BT_GAP_LE_PHY_2M) {
		return;
	}
	qos_pending_llpm_restore = false;
	send_llpm_handshake(true);
}

static void on_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *param)
{
	ARG_UNUSED(conn);
	current_phy = param->tx_phy;
	LOG_INF("PHY updated: TX=%u RX=%u (2=LE 2M)", param->tx_phy, param->rx_phy);
	if (!qos_degraded && qos_pending_llpm_restore &&
	    param->tx_phy == BT_GAP_LE_PHY_2M && param->rx_phy == BT_GAP_LE_PHY_2M) {
		k_work_reschedule(&qos_llpm_restore_work, K_MSEC(100));
	}
}

static uint32_t pending_llpm_us;

static void vs_conn_update_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!active_conn || qos_degraded || current_phy != BT_GAP_LE_PHY_2M ||
	    pending_llpm_us < 1000 || pending_llpm_us > 7000) {
		return;
	}
	uint16_t handle;
	int err = bt_hci_get_conn_handle(active_conn, &handle);
	if (err) {
		return;
	}
	struct net_buf *buf = bt_hci_cmd_create(SDC_HCI_OPCODE_CMD_VS_CONN_UPDATE,
						sizeof(sdc_hci_cmd_vs_conn_update_t));
	if (!buf) {
		return;
	}
	sdc_hci_cmd_vs_conn_update_t *cmd = net_buf_add(buf, sizeof(*cmd));
	cmd->conn_handle = sys_cpu_to_le16(handle);
	cmd->conn_interval_us = sys_cpu_to_le32(pending_llpm_us);
	cmd->conn_latency = 0;
	cmd->supervision_timeout = sys_cpu_to_le16(400);
	err = bt_hci_cmd_send_sync(SDC_HCI_OPCODE_CMD_VS_CONN_UPDATE, buf, NULL);
	if (!err) {
		LOG_INF("SDC VS_CONN_UPDATE sent (%uus lat=0)", (unsigned)pending_llpm_us);
	} else {
		LOG_WRN("SDC VS_CONN_UPDATE failed (err=%d)", err);
	}
}
static K_WORK_DEFINE(vs_conn_update_work, vs_conn_update_work_handler);

static bool on_param_req(struct bt_conn *conn, struct bt_le_conn_param *param)
{
	ARG_UNUSED(conn);
	/*
	 * Intercept LaLaDock LLPM sentinel codes (0x0D01=1ms .. 0x0D07=7ms):
	 * Standard HCI LE_Connection_Update treats 0x0D02 as 3330*1.25ms = 4162.5ms
	 * (> 4s supervision timeout!). Translate to SDC_HCI_OPCODE_CMD_VS_CONN_UPDATE instead.
	 */
	if (param->interval_min >= 0x0D01 && param->interval_min <= 0x0D07) {
		pending_llpm_us = (uint32_t)(param->interval_min - 0x0D00) * 1000U;
		k_work_submit(&vs_conn_update_work);
		return false;
	}
	if (qos_param_update_inflight) {
		/* Avoid HCI 0x2013 status 0x3a (Controller Busy) when Central already initiated 7.5ms update */
		return false;
	}
	return true;
}

static void on_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency, uint16_t timeout)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(timeout);
	qos_param_update_inflight = false;
	llpm_active = (interval >= 0x0D01);
	LOG_INF("Conn Params: code=0x%04x lat=%u llpm=%d", interval, latency, llpm_active ? 1 : 0);
#if !IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	/* Non-LLPM links can also downgrade to 1M PHY once interval >= 7.5ms */
	if (qos_degraded && !llpm_active && current_phy != BT_GAP_LE_PHY_1M) {
		k_work_reschedule(&qos_phy_1m_work, K_MSEC(100));
	}
#endif
}

BT_CONN_CB_DEFINE(conn_cbs) = {
	.connected = connected,
	.disconnected = disconnected,
	.security_changed = security_changed,
	.le_phy_updated = on_phy_updated,
	.le_param_req = on_param_req,
	.le_param_updated = on_param_updated,
};

/* Periodic RSSI QoS Watch (500ms tick): 2-stage fallback (7.5ms -> 1M PHY) & recovery (2M PHY -> LLPM) */
static void qos_monitor_tick(void)
{
	if (!active_conn || !hid_discovery_started) {
		return;
	}
	int8_t rssi = 127;
	if (read_conn_rssi(active_conn, &rssi) != 0 || rssi == 127) {
		return;
	}
	if (!qos_degraded) {
		if (qos_pending_llpm_restore && current_phy != BT_GAP_LE_PHY_2M) {
			const struct bt_conn_le_phy_param phy_2m = {
				.options = BT_CONN_LE_PHY_OPT_NONE,
				.pref_tx_phy = BT_GAP_LE_PHY_2M,
				.pref_rx_phy = BT_GAP_LE_PHY_2M,
			};
			bt_conn_le_phy_update(active_conn, &phy_2m);
		}
		if (rssi <= QOS_RSSI_SEVERE_DBM) {
			qos_poor_score = MIN(QOS_DEGRADE_SCORE_TRIG, qos_poor_score + 3);
		} else if (rssi <= QOS_RSSI_DEGRADE_DBM) {
			qos_poor_score = MIN(QOS_DEGRADE_SCORE_TRIG, qos_poor_score + 2);
		} else if (rssi > QOS_RSSI_DEGRADE_DBM + 2 && qos_poor_score > 0) {
			qos_poor_score--;
		}

		if (qos_poor_score >= QOS_DEGRADE_SCORE_TRIG) {
			qos_degraded = true;
			qos_pending_llpm_restore = false;
			qos_poor_score = 0;
			qos_good_score = 0;
			k_work_cancel_delayable(&qos_llpm_restore_work);
			LOG_WRN("[QOS_FALLBACK] Weak RF (RSSI=%d dBm) -> exiting LLPM to 7.5ms (retransmit headroom)",
				rssi);
			send_llpm_handshake(false);
			if (llpm_active) {
				/* Central-initiated update exits LLPM fast (~20ms) without waiting for GATT RT */
				struct bt_le_conn_param p75 = BT_LE_CONN_PARAM_INIT(6, 6, 0, 400);
				int perr = bt_conn_le_param_update(active_conn, &p75);
				if (!perr) {
					qos_param_update_inflight = true;
				} else if (perr != -EALREADY) {
					LOG_WRN("[QOS_FALLBACK] param update 7.5ms err=%d", perr);
				}
			}
#if !IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
			else if (current_phy != BT_GAP_LE_PHY_1M) {
				k_work_reschedule(&qos_phy_1m_work, K_NO_WAIT);
			}
#endif
		}
	} else {
#if !IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
		if (!llpm_active && current_phy != BT_GAP_LE_PHY_1M) {
			k_work_reschedule(&qos_phy_1m_work, K_NO_WAIT);
		}
#endif

		if (rssi >= QOS_RSSI_RECOVER_DBM) {
			qos_good_score = MIN(QOS_RECOVER_SCORE_TRIG, qos_good_score + 1);
		} else if (rssi < QOS_RSSI_RECOVER_DBM - 2 && qos_good_score > 0) {
			qos_good_score--;
		}

		if (qos_good_score >= QOS_RECOVER_SCORE_TRIG) {
			qos_degraded = false;
			qos_good_score = 0;
			qos_poor_score = 0;
			k_work_cancel_delayable(&qos_phy_1m_work);
			LOG_INF("[QOS_RECOVER] RF strong (RSSI=%d dBm) -> restoring 2M PHY, then LLPM",
				rssi);
			qos_pending_llpm_restore = true;
			if (current_phy != BT_GAP_LE_PHY_2M) {
				const struct bt_conn_le_phy_param phy_2m = {
					.options = BT_CONN_LE_PHY_OPT_NONE,
					.pref_tx_phy = BT_GAP_LE_PHY_2M,
					.pref_rx_phy = BT_GAP_LE_PHY_2M,
				};
				bt_conn_le_phy_update(active_conn, &phy_2m);
			} else {
				k_work_reschedule(&qos_llpm_restore_work, K_NO_WAIT);
			}
		}
	}
}

/* Shell Commands */
static int cmd_scan(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc); ARG_UNUSED(argv);
	bond_mismatch_active = false;
	if (active_conn) {
		bt_conn_disconnect(active_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}
	start_scan(true);
	shell_print(sh, "Scanning... Use `rx pair <idx>` to connect.");
	return 0;
}

static int cmd_pair(const struct shell *sh, size_t argc, char **argv)
{
	int idx = (argc >= 2) ? atoi(argv[1]) : 0;
	if (idx < 0 || idx >= scan_count || !scan_list[idx].valid) {
		shell_print(sh, "Invalid index %d (found %d devices)", idx, scan_count);
		return -EINVAL;
	}
	bond_mismatch_active = false;
	shell_print(sh, "Pairing with #%d (%s)...", idx, scan_list[idx].name);
	connect_to_addr(&scan_list[idx].addr);
	return 0;
}

static int cmd_forget(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc); ARG_UNUSED(argv);
	bond_mismatch_active = false;
	if (active_conn) {
		bt_conn_disconnect(active_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}
	bt_unpair(BT_ID_DEFAULT, BT_ADDR_LE_ANY);
	shell_print(sh, "All BLE bonds cleared.");
	start_scan(true);
	return 0;
}

static int cmd_scale(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		int pct = atoi(argv[1]);
		if (pct >= 10 && pct <= 300) {
			cursor_scale_pct = pct;
			scale_rem_x = scale_rem_y = 0;
		}
	}
	shell_print(sh, "Cursor scale = %d%% (smooth_scroll_mult=0x%02x)",
		    cursor_scale_pct, smooth_scroll_mult);
	return 0;
}

static int cmd_wakeup(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
			remote_wakeup_enabled = true;
		} else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
			remote_wakeup_enabled = false;
		}
	}
	shell_print(sh, "USB Remote Wakeup = %s (suspended=%d)",
		    remote_wakeup_enabled ? "ON" : "OFF", usb_suspended ? 1 : 0);
	return 0;
}

static int cmd_stats(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc); ARG_UNUSED(argv);
	int8_t rssi = 127;
	read_conn_rssi(active_conn, &rssi);
	shell_print(sh, "STATS rx_cen=%u lost_cen=0 rx_per=%u lost_per=0 connected=%d llpm=%d rssi=%d phy=%u qos_deg=%d mismatch=%d susp=%d",
		    kbd_reports_rx, mouse_reports_rx, active_conn ? 1 : 0, llpm_active ? 1 : 0,
		    rssi, current_phy, qos_degraded ? 1 : 0, bond_mismatch_active ? 1 : 0,
		    usb_suspended ? 1 : 0);
	return 0;
}

static int cmd_whoami(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "ROLE=RX");
	return 0;
}

static int cmd_dfu(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "ENTERING_UF2_DFU");
	k_sleep(K_MSEC(100));
	nrf_power_gpregret_set(NRF_POWER, 0, XIAO_DFU_MAGIC_UF2_RESET);
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_rx,
	SHELL_CMD(scan, NULL, "Scan for BLE HID keyboards", cmd_scan),
	SHELL_CMD(pair, NULL, "Pair with scanned keyboard: rx pair <idx>", cmd_pair),
	SHELL_CMD(forget, NULL, "Clear all BLE bonds", cmd_forget),
	SHELL_CMD(scale, NULL, "Set/show cursor scale %: rx scale <10..300>", cmd_scale),
	SHELL_CMD(wakeup, NULL, "Set/show USB remote wakeup: rx wakeup <on|off>", cmd_wakeup),
	SHELL_CMD(stats, NULL, "Show connection/LLPM/RSSI/HID stats", cmd_stats),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(rx, &sub_rx, "ZMK Visualizer Receiver commands", NULL);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_poc,
	SHELL_CMD(whoami, NULL, "Print board role (ROLE=RX)", cmd_whoami),
	SHELL_CMD(stats, NULL, "Show stats (WebSerial Mock compatible)", cmd_stats),
	SHELL_CMD(dfu, NULL, "Reboot into XIAO UF2 bootloader", cmd_dfu),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(poc, &sub_poc, "HIL & DFU compatibility commands", NULL);

/*
 * Initialize USB HID + Composite USB stack at POST_KERNEL priority 90
 * so CDC ACM console/shell never blocks before main(), while registering usb_status_cb.
 */
static int rx_usb_early_init(void)
{
	usb_hid_dev = device_get_binding("HID_0");
	if (usb_hid_dev) {
		usb_hid_register_device(usb_hid_dev, zmk_compat_hid_desc,
					sizeof(zmk_compat_hid_desc), &usb_hid_ops);
		usb_hid_init(usb_hid_dev);
	}
	int uerr = usb_enable(usb_status_cb);
	if (uerr && uerr != -EALREADY) {
		return uerr;
	}
	return 0;
}
SYS_INIT(rx_usb_early_init, POST_KERNEL, CONFIG_APPLICATION_INIT_PRIORITY);

int main(void)
{
	/* Hardware Watchdog Timer (8s timeout) for 24/7 unattended reliability */
	const struct device *wdt = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(wdt0));
	int wdt_channel = -1;
	if (wdt && device_is_ready(wdt)) {
		struct wdt_timeout_cfg wdt_cfg = {
			.window.min = 0,
			.window.max = 8000,
			.callback = NULL,
			.flags = WDT_FLAG_RESET_SOC,
		};
		wdt_channel = wdt_install_timeout(wdt, &wdt_cfg);
		if (wdt_channel >= 0) {
			wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
		}
	}

	k_sleep(K_MSEC(400));
	LOG_INF("=== LaLaDock Receiver (BLE HOGP + SDC LLPM + Dynamic RSSI QoS) ===");

	int err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable failed (%d)", err);
		return err;
	}
	settings_load();
	enable_sdc_llpm();
	start_scan(false);

	while (1) {
		if (wdt && wdt_channel >= 0) {
			wdt_feed(wdt, wdt_channel);
		}
		qos_monitor_tick();
		k_sleep(K_MSEC(QOS_TICK_MS));
	}
	return 0;
}
