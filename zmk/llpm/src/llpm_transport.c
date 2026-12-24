/*
 * ZMK Level 3 — Low-Latency BLE Transport & Dynamic Slave Latency Module (v3 - HIL Verified)
 *
 * Fixes vs v2 (identified via 3-node Real-Hardware ZMK HIL):
 *   1. Split Peripheral NEVER initiates bt_conn_le_param_update() — Central is the single
 *      controller of the Split link, eliminating LMP/LL param-update collisions and
 *      split-brain Idle thrashing (where Peripheral went Idle while Central was Active).
 *   2. Registers .le_param_updated callback to detect when Zephyr's 5s
 *      CONFIG_BT_GAP_AUTO_UPDATE_CONN_PARAMS overwrites Active (7.5ms/lat=0) back to
 *      15ms/lat=30, and automatically restores Active params (bounded retry cap so strict
 *      OS hosts are never spammed).
 *   3. Still tracks ZMK's unified activity_state_changed (keys + IQS9151 trackpad) and
 *      waits 2s after security_changed before touching connection parameters.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>
#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
#include <sdc_hci_vs.h>
#endif
#if IS_ENABLED(CONFIG_POWEROFF)
#include <zephyr/sys/poweroff.h>
#endif
#if IS_ENABLED(CONFIG_SOC_SERIES_NRF52X)
#include <hal/nrf_power.h>
#endif

#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#if !IS_ENABLED(CONFIG_ZMK_SPLIT) || IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#if IS_ENABLED(CONFIG_ZMK_BLE)
#include <zmk/ble.h>
#include <zmk/events/ble_active_profile_changed.h>
#endif
#endif
#if IS_ENABLED(CONFIG_ZMK_PM_SOFT_OFF)
#include <zmk/pm.h>
#endif

LOG_MODULE_REGISTER(zmk_llpm, CONFIG_ZMK_LOG_LEVEL);

#define IS_SPLIT_PERIPHERAL \
	(IS_ENABLED(CONFIG_ZMK_SPLIT) && !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL))

#define MAX_ACTIVE_RESTORE_RETRIES 3

/* LaLaDock LLPM Handshake Service & Control Characteristic UUIDs */
#define LALADOCK_LLPM_SVC_UUID_VAL \
	BT_UUID_128_ENCODE(0x8f4e0001, 0x7c2a, 0x4b1e, 0x9d3a, 0x1a2b3c4d5e01)
#define LALADOCK_LLPM_CTRL_UUID_VAL \
	BT_UUID_128_ENCODE(0x8f4e0002, 0x7c2a, 0x4b1e, 0x9d3a, 0x1a2b3c4d5e01)

#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
static bool sdc_llpm_enabled;
static void sdc_llpm_init_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(sdc_llpm_init_work, sdc_llpm_init_work_handler);

static int enable_sdc_llpm(void)
{
	if (sdc_llpm_enabled) {
		return 0;
	}
	struct net_buf *buf = bt_hci_cmd_create(SDC_HCI_OPCODE_CMD_VS_LLPM_MODE_SET,
						sizeof(sdc_hci_cmd_vs_llpm_mode_set_t));
	if (!buf) {
		return -ENOBUFS;
	}
	sdc_hci_cmd_vs_llpm_mode_set_t *cmd = net_buf_add(buf, sizeof(*cmd));
	cmd->enable = 1;
	int err = bt_hci_cmd_send_sync(SDC_HCI_OPCODE_CMD_VS_LLPM_MODE_SET, buf, NULL);
	if (!err) {
		sdc_llpm_enabled = true;
		LOG_INF("ZMK Level 3: SDC LLPM mode enabled (1-2ms ready)");
	} else {
		LOG_WRN("ZMK Level 3: SDC LLPM mode enable failed (err=%d)", err);
	}
	return err;
}

static void sdc_llpm_init_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (!sdc_llpm_enabled && enable_sdc_llpm() != 0) {
		k_work_reschedule(&sdc_llpm_init_work, K_MSEC(10));
	}
}
#endif

#if !IS_SPLIT_PERIPHERAL

static struct bt_conn *tracked_conns[CONFIG_BT_MAX_CONN];
static bool conn_ready[CONFIG_BT_MAX_CONN];
static bool conn_is_idle[CONFIG_BT_MAX_CONN];
static bool conn_is_laladock[CONFIG_BT_MAX_CONN];
static uint8_t active_restore_retries[CONFIG_BT_MAX_CONN];
static bool system_is_idle;

static void post_bond_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(post_bond_work, post_bond_work_handler);

static int find_slot(struct bt_conn *conn)
{
	for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
		if (tracked_conns[i] == conn) {
			return i;
		}
	}
	return -1;
}

static bool is_slot_active_target(int slot)
{
	struct bt_conn *conn = tracked_conns[slot];
	if (!conn) {
		return false;
	}
	struct bt_conn_info info;
	if (bt_conn_get_info(conn, &info) != 0) {
		return true;
	}
	/* Split link (Central -> Peripheral) is always active when keyboard is active */
	if (info.role == BT_CONN_ROLE_CENTRAL) {
		return true;
	}
#if IS_ENABLED(CONFIG_ZMK_BLE)
	/*
	 * Host link (Peripheral -> Host/Receiver): ONLY keep the currently selected
	 * ZMK BLE profile in ACTIVE (2ms / 7.5ms) mode. Inactive background host
	 * connections stay in IDLE (15ms, lat=40) so they never starve Split + active Host.
	 */
	bt_addr_le_t *active_addr = zmk_ble_active_profile_addr();
	if (active_addr && bt_addr_le_cmp(active_addr, bt_conn_get_dst(conn)) != 0) {
		return false;
	}
#endif
	return true;
}

static uint16_t target_active_interval_for_slot(int slot)
{
	struct bt_conn *conn = tracked_conns[slot];
#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	struct bt_conn_info info;
	if (conn && bt_conn_get_info(conn, &info) == 0) {
		if (info.role == BT_CONN_ROLE_CENTRAL) {
			/* Split link (Central -> Peripheral) */
			return CONFIG_LALADOCK_LLPM_SPLIT_INTERVAL_CODE;
		}
		if (conn_is_laladock[slot]) {
			/* Authenticated LaLaDock Receiver host link */
			return CONFIG_LALADOCK_LLPM_HOST_INTERVAL_CODE;
		}
	}
	/* Standard BLE host (phone / tablet / PC): NEVER send proprietary LLPM codes */
	return 6; /* 7.5 ms (standard BLE minimum) */
#else
	ARG_UNUSED(conn);
	ARG_UNUSED(slot);
	return 6; /* 7.5 ms (standard BLE minimum) */
#endif
}

static void request_active_mode(int slot)
{
	struct bt_conn *conn = tracked_conns[slot];
	if (!conn || !conn_ready[slot]) {
		return;
	}
	uint16_t code = target_active_interval_for_slot(slot);
	int err;

#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	struct bt_conn_info info;
	if (code >= 0x0D01 && bt_conn_get_info(conn, &info) == 0 &&
	    info.role == BT_CONN_ROLE_CENTRAL) {
		uint16_t handle;
		err = bt_hci_get_conn_handle(conn, &handle);
		if (!err) {
			struct net_buf *buf = bt_hci_cmd_create(
				SDC_HCI_OPCODE_CMD_VS_CONN_UPDATE,
				sizeof(sdc_hci_cmd_vs_conn_update_t));
			if (buf) {
				sdc_hci_cmd_vs_conn_update_t *cmd =
					net_buf_add(buf, sizeof(*cmd));
				cmd->conn_handle = sys_cpu_to_le16(handle);
				cmd->conn_interval_us = sys_cpu_to_le32((uint32_t)(code - 0x0D00) * 1000U);
				cmd->conn_latency = 0;
				cmd->supervision_timeout = sys_cpu_to_le16(400);
				err = bt_hci_cmd_send_sync(SDC_HCI_OPCODE_CMD_VS_CONN_UPDATE, buf, NULL);
			} else {
				err = -ENOBUFS;
			}
		}
		if (!err) {
			conn_is_idle[slot] = false;
			LOG_INF("LLPM slot %d -> ACTIVE via VS_CONN_UPDATE (%uus lat=0)",
				slot, (unsigned)((code - 0x0D00) * 1000U));
			return;
		}
		LOG_WRN("LLPM slot %d VS_CONN_UPDATE failed (err=%d) -> fallback to 7.5ms",
			slot, err);
		code = 6;
	}
#endif

	struct bt_le_conn_param param = {
		.interval_min = code,
		.interval_max = code,
		.latency = 0,
		.timeout = 400,
	};
	err = bt_conn_le_param_update(conn, &param);
	if (!err) {
		conn_is_idle[slot] = false;
		LOG_INF("LLPM slot %d -> ACTIVE (code=0x%04x lat=0 laladock=%d)",
			slot, code, conn_is_laladock[slot] ? 1 : 0);
	} else if (err == -EALREADY) {
		conn_is_idle[slot] = false;
	}
}

static void request_idle_latency(int slot)
{
	struct bt_conn *conn = tracked_conns[slot];
	if (!conn || !conn_ready[slot] || conn_is_idle[slot]) {
		return;
	}
	struct bt_le_conn_param idle_param = {
		.interval_min = CONFIG_LALADOCK_LLPM_IDLE_INTERVAL,
		.interval_max = CONFIG_LALADOCK_LLPM_IDLE_INTERVAL,
		.latency = CONFIG_LALADOCK_LLPM_IDLE_LATENCY,
		.timeout = 400,
	};
	int err = bt_conn_le_param_update(conn, &idle_param);
	if (!err) {
		conn_is_idle[slot] = true;
		LOG_INF("LLPM slot %d -> IDLE (int=%d lat=%d)", slot,
			CONFIG_LALADOCK_LLPM_IDLE_INTERVAL, CONFIG_LALADOCK_LLPM_IDLE_LATENCY);
	}
}

static void apply_slot_mode(int slot)
{
	if (!tracked_conns[slot] || !conn_ready[slot]) {
		return;
	}
	if (!system_is_idle && is_slot_active_target(slot)) {
		request_active_mode(slot);
	} else {
		request_idle_latency(slot);
	}
}

/* GATT write handler: LaLaDock receiver writes 0x01 to authorize LLPM, 0x00 to fallback to 7.5ms */
static struct bt_uuid_128 llpm_svc_uuid = BT_UUID_INIT_128(LALADOCK_LLPM_SVC_UUID_VAL);
static struct bt_uuid_128 llpm_ctrl_uuid = BT_UUID_INIT_128(LALADOCK_LLPM_CTRL_UUID_VAL);

static ssize_t llpm_ctrl_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			       const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(attr);
	ARG_UNUSED(flags);
	if (offset != 0 || len < 1) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}
	uint8_t cmd = ((const uint8_t *)buf)[0];
	int slot = find_slot(conn);
	if (slot >= 0) {
		bool enable = (cmd != 0);
		conn_is_laladock[slot] = enable;
		active_restore_retries[slot] = 0;
		LOG_INF("LaLaDock LLPM handshake slot %d: %s",
			slot, enable ? "ENABLED (LLPM authorized)" : "FALLBACK (7.5ms safe mode)");
		if (conn_ready[slot]) {
			if (enable) {
				apply_slot_mode(slot);
			} else {
				/* Let Receiver Central complete direct 7.5ms LL update first; defer 200ms as safety net */
				k_work_reschedule(&post_bond_work, K_MSEC(200));
			}
		}
	}
	return len;
}

BT_GATT_SERVICE_DEFINE(laladock_llpm_svc,
	BT_GATT_PRIMARY_SERVICE(&llpm_svc_uuid),
	BT_GATT_CHARACTERISTIC(&llpm_ctrl_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE_ENCRYPT,
			       NULL, llpm_ctrl_write, NULL),
);

static void post_bond_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
		if (tracked_conns[i] && conn_ready[i]) {
			apply_slot_mode(i);
		}
	}
}

static void on_connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		return;
	}
	for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
		if (!tracked_conns[i]) {
			tracked_conns[i] = bt_conn_ref(conn);
			conn_ready[i] = false;
			conn_is_idle[i] = false;
			conn_is_laladock[i] = false;
			active_restore_retries[i] = 0;
			break;
		}
	}
}

static void on_security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	if (err || level < BT_SECURITY_L2) {
		return;
	}
#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	(void)enable_sdc_llpm();
#endif
	int slot = find_slot(conn);
	if (slot >= 0) {
		conn_ready[slot] = true;
		active_restore_retries[slot] = 0;
		/* Wait 2s after bonding/encryption so ZMK's own GATT discovery finishes cleanly */
		k_work_reschedule(&post_bond_work, K_SECONDS(2));
	}
}

static void on_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency, uint16_t timeout)
{
	ARG_UNUSED(timeout);
	int slot = find_slot(conn);
	if (slot < 0 || !conn_ready[slot]) {
		return;
	}
	/*
	 * If Zephyr's 5s BT_GAP_AUTO_UPDATE_CONN_PARAMS (or a host) degrades the link to
	 * high latency while ZMK is ACTIVE, schedule a bounded restore back to Active mode.
	 */
	uint16_t target = target_active_interval_for_slot(slot);
	bool want_active = !system_is_idle && is_slot_active_target(slot);
	bool interval_mismatch = (target >= 0x0D01) ? (interval != target) : (interval > target);
	if (want_active && (latency != 0 || interval_mismatch)) {
		if (active_restore_retries[slot] < MAX_ACTIVE_RESTORE_RETRIES) {
			active_restore_retries[slot]++;
			LOG_INF("LLPM slot %d degraded (int=0x%04x lat=%u, want 0x%04x) while ACTIVE -> restoring (%u/%u)",
				slot, interval, latency, target,
				active_restore_retries[slot], MAX_ACTIVE_RESTORE_RETRIES);
			k_work_reschedule(&post_bond_work, K_MSEC(400));
		}
	} else if (want_active && latency == 0 && interval == target) {
		conn_is_idle[slot] = false;
	}
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(reason);
	int slot = find_slot(conn);
	if (slot >= 0) {
		bt_conn_unref(tracked_conns[slot]);
		tracked_conns[slot] = NULL;
		conn_ready[slot] = false;
		conn_is_idle[slot] = false;
		conn_is_laladock[slot] = false;
		active_restore_retries[slot] = 0;
	}
}

BT_CONN_CB_DEFINE(zmk_llpm_conn_cbs) = {
	.connected = on_connected,
	.security_changed = on_security_changed,
	.le_param_updated = on_param_updated,
	.disconnected = on_disconnected,
};

/* Follow ZMK's unified activity manager (covers BOTH keys AND IQS9151 trackpad!) */
static int zmk_llpm_activity_listener(const zmk_event_t *eh)
{
	const struct zmk_activity_state_changed *act = as_zmk_activity_state_changed(eh);
	if (!act) {
		return ZMK_EV_EVENT_BUBBLE;
	}
	if (act->state == ZMK_ACTIVITY_ACTIVE) {
		system_is_idle = false;
		for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
			if (tracked_conns[i] && conn_ready[i]) {
				active_restore_retries[i] = 0;
				apply_slot_mode(i);
			}
		}
	} else if (act->state == ZMK_ACTIVITY_IDLE) {
		system_is_idle = true;
		for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
			if (tracked_conns[i] && conn_ready[i]) {
				request_idle_latency(i);
			}
		}
	}
	return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(zmk_llpm, zmk_llpm_activity_listener);
ZMK_SUBSCRIPTION(zmk_llpm, zmk_activity_state_changed);

#if IS_ENABLED(CONFIG_ZMK_BLE)
static int zmk_llpm_profile_listener(const zmk_event_t *eh)
{
	ARG_UNUSED(eh);
	for (int i = 0; i < CONFIG_BT_MAX_CONN; i++) {
		if (tracked_conns[i] && conn_ready[i]) {
			active_restore_retries[i] = 0;
			apply_slot_mode(i);
		}
	}
	return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(zmk_llpm_prof, zmk_llpm_profile_listener);
ZMK_SUBSCRIPTION(zmk_llpm_prof, zmk_ble_active_profile_changed);
#endif

#else /* IS_SPLIT_PERIPHERAL */

#if CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC > 0
static void periph_disconnect_sleep_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_WRN("Peripheral disconnected for %d s -> entering System OFF (LiPo failsafe)",
		CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC);
	k_sleep(K_MSEC(50));
#if IS_ENABLED(CONFIG_ZMK_PM_SOFT_OFF)
	zmk_pm_soft_off();
#elif IS_ENABLED(CONFIG_POWEROFF)
	sys_poweroff();
#elif IS_ENABLED(CONFIG_SOC_SERIES_NRF52X)
	nrf_power_system_off(NRF_POWER);
#else
	LOG_WRN("System OFF unavailable on this target; disable BT advertising");
	bt_le_adv_stop();
#endif
}

static K_WORK_DELAYABLE_DEFINE(periph_disconnect_sleep_work, periph_disconnect_sleep_handler);

static void periph_on_connected(struct bt_conn *conn, uint8_t err)
{
	ARG_UNUSED(conn);
	if (!err) {
		k_work_cancel_delayable(&periph_disconnect_sleep_work);
	}
}

static void periph_on_disconnected(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(reason);
	k_work_reschedule(&periph_disconnect_sleep_work,
			  K_SECONDS(CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC));
}

BT_CONN_CB_DEFINE(zmk_llpm_periph_cbs) = {
	.connected = periph_on_connected,
	.disconnected = periph_on_disconnected,
};
#endif /* CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC > 0 */

#endif /* !IS_SPLIT_PERIPHERAL */

static int zmk_llpm_sys_init(void)
{
#if IS_SPLIT_PERIPHERAL && (CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC > 0)
	k_work_schedule(&periph_disconnect_sleep_work,
			K_SECONDS(CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC));
#endif
#if IS_ENABLED(CONFIG_BT_CTLR_SDC_LLPM)
	/*
	 * CRITICAL: SDC_HCI_OPCODE_CMD_VS_LLPM_MODE_SET MUST be called AFTER bt_enable()
	 * (CONFIG_ZMK_BLE_INIT_PRIORITY) and BEFORE any BLE connection is established!
	 * Calling it synchronously at CONFIG_ZMK_BLE_INIT_PRIORITY + 1 guarantees it runs
	 * right after bt_enable(NULL) and before ZMK starts advertising/scanning.
	 */
	int err = enable_sdc_llpm();
	if (err != 0) {
		k_work_schedule(&sdc_llpm_init_work, K_MSEC(10));
	}
	LOG_INF("ZMK Level 3 v4: SDC LLPM init (%s, err=%d)",
		IS_SPLIT_PERIPHERAL ? "Peripheral passive + LiPo failsafe" : "Central host-gated LLPM",
		err);
	return 0;
#elif IS_SPLIT_PERIPHERAL
	LOG_INF("ZMK Level 3-Lite v3: Peripheral passive + LiPo failsafe (%ds)",
		CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC);
	return 0;
#else
	LOG_INF("ZMK Level 3-Lite v3: Central Dynamic Slave Latency + Auto-Restore ready");
	return 0;
#endif
}

/* Run right after zmk_ble_init (CONFIG_ZMK_BLE_INIT_PRIORITY=50) before settings/connections start */
SYS_INIT(zmk_llpm_sys_init, APPLICATION, 51);
