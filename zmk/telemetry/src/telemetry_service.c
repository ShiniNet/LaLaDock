/*
 * ZMK Visualizer v1 — Keyboard-Side External Module (No ZMK Core Fork)
 *
 * Subscribes to standard ZMK events and notifies the paired ZMK Visualizer
 * receiver over a custom BLE GATT characteristic. When connected to a normal
 * PC/tablet/phone (CCCD not subscribed), zero extra radio traffic is sent.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/keymap.h>

#include "zmk_visualizer_telemetry.h"

LOG_MODULE_REGISTER(zmk_vis_telemetry, CONFIG_ZMK_LOG_LEVEL);

static struct bt_uuid_128 vis_service_uuid = BT_UUID_INIT_128(ZMK_VIS_SERVICE_UUID_VAL);
static struct bt_uuid_128 vis_char_uuid    = BT_UUID_INIT_128(ZMK_VIS_CHAR_TELEMETRY_UUID_VAL);

static bool notify_enabled = false;
static uint8_t last_bat_left = 0xFF;
static uint8_t last_bat_right = 0xFF;

static void vis_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    ARG_UNUSED(attr);
    notify_enabled = (value == BT_GATT_CCC_NOTIFY);
    LOG_INF("ZMK Visualizer telemetry notifications %s", notify_enabled ? "ENABLED" : "DISABLED");
}

BT_GATT_SERVICE_DEFINE(zmk_vis_svc,
    BT_GATT_PRIMARY_SERVICE(&vis_service_uuid),
    BT_GATT_CHARACTERISTIC(&vis_char_uuid.uuid,
                           BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE,
                           NULL, NULL, NULL),
    BT_GATT_CCC(vis_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

static void send_telemetry_pkt(const struct zmk_vis_telemetry_pkt *pkt) {
    if (!notify_enabled) {
        return;
    }
    int err = bt_gatt_notify(NULL, &zmk_vis_svc.attrs[1], pkt, sizeof(*pkt));
    if (err && err != -ENOTCONN) {
        LOG_DBG("Telemetry notify err=%d", err);
    }
}

static int vis_event_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *pos_ev = as_zmk_position_state_changed(eh);
    if (pos_ev != NULL) {
        struct zmk_vis_telemetry_pkt pkt = {
            .type = ZMK_VIS_PKT_KEY_POS,
            .data = {
                (uint8_t)(pos_ev->position & 0xFF),
                (uint8_t)((pos_ev->position >> 8) & 0xFF),
                pos_ev->state ? 1 : 0,
            },
        };
        send_telemetry_pkt(&pkt);
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_layer_state_changed *layer_ev = as_zmk_layer_state_changed(eh);
    if (layer_ev != NULL) {
        uint8_t top = zmk_keymap_highest_layer_active();
        uint32_t mask = zmk_keymap_layer_state();
        struct zmk_vis_telemetry_pkt pkt = {
            .type = ZMK_VIS_PKT_LAYER,
            .data = {
                top,
                (uint8_t)(mask & 0xFF),
                (uint8_t)((mask >> 8) & 0xFF),
            },
        };
        send_telemetry_pkt(&pkt);
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_battery_state_changed *bat_ev = as_zmk_battery_state_changed(eh);
    if (bat_ev != NULL) {
        last_bat_left = bat_ev->state_of_charge;
        struct zmk_vis_telemetry_pkt pkt = {
            .type = ZMK_VIS_PKT_BATTERY,
            .data = { last_bat_left, last_bat_right, 0x01 },
        };
        send_telemetry_pkt(&pkt);
        return ZMK_EV_EVENT_BUBBLE;
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(zmk_vis_telemetry, vis_event_listener);
ZMK_SUBSCRIPTION(zmk_vis_telemetry, zmk_position_state_changed);
ZMK_SUBSCRIPTION(zmk_vis_telemetry, zmk_layer_state_changed);
ZMK_SUBSCRIPTION(zmk_vis_telemetry, zmk_battery_state_changed);
