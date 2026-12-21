#pragma once

#include <stdint.h>
#include <zephyr/bluetooth/uuid.h>

/*
 * ZMK Visualizer v1 — Custom BLE GATT Telemetry Protocol
 * Shared between keyboard-side ZMK external module and receiver firmware.
 */

/* Service UUID: 7e570001-5a4d-4b56-6973-75616c697a65 ("ZMKVisualiz...") */
#define ZMK_VIS_SERVICE_UUID_VAL \
    BT_UUID_128_ENCODE(0x7e570001, 0x5a4d, 0x4b56, 0x6973, 0x75616c697a65)

/* Telemetry Notify Characteristic UUID: 7e570002-... */
#define ZMK_VIS_CHAR_TELEMETRY_UUID_VAL \
    BT_UUID_128_ENCODE(0x7e570002, 0x5a4d, 0x4b56, 0x6973, 0x75616c697a65)

enum zmk_vis_pkt_type {
    ZMK_VIS_PKT_KEY_POS   = 0x01, /* payload: [pos_lo, pos_hi, pressed(0/1)] */
    ZMK_VIS_PKT_LAYER     = 0x02, /* payload: [top_layer, mask_lo, mask_hi]  */
    ZMK_VIS_PKT_BATTERY   = 0x03, /* payload: [left_pct, right_pct, flags]   */
};

struct __attribute__((packed)) zmk_vis_telemetry_pkt {
    uint8_t type;
    uint8_t data[3];
};
