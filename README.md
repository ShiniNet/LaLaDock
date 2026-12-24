# LaLaDock

Dedicated 1000Hz USB HID Receiver & Low-Latency ZMK Module (Nordic SoftDevice Controller + BLE LLPM) for wireless split keyboards (such as **LaLaPadGen2**).

## Repository Contents

- `receiver/` — Seeed XIAO nRF52840 USB HID Receiver firmware (nRF Connect SDK v2.9.0 + SoftDevice Controller)
  - Composite 1000Hz USB HID:
    - **Keyboard** (`0x00..0xFF` full usage range including JP `LANG1` / `LANG2`, plus automatic **NKRO → 6KRO** translation)
    - **Consumer Control** (6 × 16-bit media/volume usages)
    - **16-bit Mouse / Dual-Trackpad** (5 buttons, 16-bit X/Y, 16-bit Wheel + Horizontal Pan with Windows **16x Smooth Scroll Resolution Multiplier** forwarding)
  - Lossless 64-deep FIFO TX queue (zero dropped Mod-Tap / rapid Press+Release packets)
  - Clean zero-report release (Keyboard, Consumer, Mouse) on BLE disconnect
  - **USB Suspend / Resume & Remote Wakeup** support (`rx wakeup on|off`, queue purge while suspended)
  - Auto-discovered GATT CCC descriptors, **Bond Mismatch Guard** (stops infinite reconnect loops after `&bt BT_CLR`), and 8s **Hardware Watchdog Timer**
  - **BLE HOGP + LE 2M PHY + 2ms SDC LLPM** with fast leaky-bucket **RSSI QoS** (`2ms LLPM` ↔ `7.5ms` automatic retransmit-headroom fallback & recovery)
- `zmk/llpm/` — ZMK Transport & Power Module (`CONFIG_LALADOCK_LLPM=y`)
  - **Host-gated BLE LLPM**: Authenticates LaLaDock Receiver via GATT handshake (`8f4e0002-7c2a-4b1e-9d3a-1a2b3c4d5e01`) before requesting proprietary LLPM (`2ms` default), keeping standard BLE hosts (PC / macOS / iOS / Android) on standard `7.5ms`
  - **Inactive BLE Profile Gating**: Only the currently selected ZMK BLE profile enters Active (`2ms` / `7.5ms`) mode; background connected profiles remain in Idle (`15ms × Latency 40`) to prevent multi-host radio contention
  - **Central-managed Split Link**: `7.5ms` (`0x0006`, default) with `CONN_EVENT_EXTEND=y` for zero-lag dual-trackpad bursts while preserving 3m+ Host retransmission headroom (configurable via `CONFIG_LALADOCK_LLPM_SPLIT_INTERVAL_CODE`)
  - **Activity-synced Dynamic Slave Latency** (`Lat=0` active ↔ `15ms × Lat=40` idle) + automatic Peripheral LiPo disconnect failsafe (`CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC`, default 3600s → System OFF)
- `zmk/sdc/` & `snippets/laladock-sdc/` — Nordic SoftDevice Controller + MPSL Radio-Synced Flash integration for ZMK (Zephyr 4.1)
- `zmk/telemetry/` — Optional ZMK Telemetry GATT Module (`CONFIG_LALADOCK_TELEMETRY=y`)

## Using LaLaDock in Your ZMK `west.yml`

Add `ShiniNet/LaLaDock` (and Nordic `sdk-nrfxlib` / `sdk-nrf` SDC components if enabling `-S laladock-sdc`) as modules in your `config/west.yml`:

```yaml
manifest:
  remotes:
    - name: ShiniNet
      url-base: https://github.com/ShiniNet
  projects:
    - name: LaLaDock
      remote: ShiniNet
      revision: main
```

Enable in your keyboard `.conf`:

```ini
# Central & Peripheral
CONFIG_LALADOCK_LLPM=y

# Peripheral only (eliminates multi-second deep sleep wake delay;
# automatic 1-hour disconnect System OFF failsafe protects LiPo battery)
CONFIG_ZMK_SLEEP=n
```

When building with Nordic SoftDevice Controller + BLE LLPM, include the `-S laladock-sdc` Zephyr snippet (templates available in `zmk/llpm/config/level3_central.conf` and `level3_peripheral.conf`).

### Key Kconfig Options (`LaLaDock/Kconfig`)

| Symbol | Default | Description |
|---|---|---|
| `CONFIG_LALADOCK_LLPM` | `n` | Enable LaLaDock low-latency BLE transport & Dynamic Slave Latency |
| `CONFIG_LALADOCK_LLPM_HOST_INTERVAL_CODE` | `0x0D02` | Host (`Central <-> Receiver`) active interval (`0x0D02` = 2ms LLPM, `0x0D01` = 1ms) |
| `CONFIG_LALADOCK_LLPM_SPLIT_INTERVAL_CODE` | `0x0006` | Split (`Peripheral <-> Central`) active interval (`0x0006` = 7.5ms + Event Extend, `0x0D02` = 2ms) |
| `CONFIG_LALADOCK_LLPM_IDLE_INTERVAL` | `12` | Idle interval in 1.25ms units (`12` = 15ms) |
| `CONFIG_LALADOCK_LLPM_IDLE_LATENCY` | `40` | Idle peripheral latency (`40` → ~600ms effective keepalive) |
| `CONFIG_LALADOCK_PERIPHERAL_DISCONNECT_SLEEP_SEC` | `3600` | Auto System OFF timeout (seconds) when Peripheral is disconnected (`0` = disabled) |

## Pairing & Managing the Receiver

Connect the XIAO BLE Receiver over USB and open its CDC ACM serial console (`115200 bps`):

```text
rx forget         # Clear existing BLE bonds (also clears [BOND_MISMATCH] latch)
rx scan           # Scan for BLE HID keyboards
rx pair 0         # Pair with scanned index #0
rx stats          # Show connection, PHY, LLPM, RSSI, QoS state, and HID counters
rx scale 100      # Set/show cursor scaling percentage (10..300%)
rx wakeup on      # Enable/disable USB Remote Wakeup from host sleep (on|off)
```
