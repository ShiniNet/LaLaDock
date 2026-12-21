# LaLaDock

Dedicated USB HID Receiver & Low-Latency ZMK Module for wireless split keyboards (such as **LaLaPadGen2**).

## Repository Contents

- `receiver/` — Seeed XIAO nRF52840 USB HID Receiver firmware (nRF Connect SDK v2.9.0 + SoftDevice Controller)
  - Composite 1000Hz USB HID: Keyboard (`0x00..0xFF` incl. JP LANG1/LANG2), Consumer Control, 16-bit Mouse + 16x Smooth Scroll Resolution Multiplier
  - Lossless FIFO TX queue (zero dropped Mod-Tap / rapid key events)
  - BLE HOGP + LE 2M PHY + SDC LLPM ready
- `zmk/llpm/` — ZMK Module (`CONFIG_LALADOCK_LLPM=y`)
  - Activity-synced Dynamic Slave Latency (`7.5ms / Lat=0` active ↔ `15ms / Lat=40` idle, or `1ms/2ms` when SDC LLPM is enabled)
  - Central-controlled Split parameters (eliminates Split param-update collisions)
  - Automatic recovery from Zephyr's 5s `BT_GAP_AUTO_UPDATE_CONN_PARAMS`
- `zmk/telemetry/` — Optional ZMK Telemetry GATT Module (`CONFIG_LALADOCK_TELEMETRY=y`)

## Using LaLaDock in Your ZMK `west.yml`

Add `ShiniNet/LaLaDock` as a Zephyr module in your `config/west.yml`:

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

Then enable in your keyboard `.conf`:

```ini
# Central (and Peripheral)
CONFIG_LALADOCK_LLPM=y

# Peripheral only (eliminates multi-second deep sleep wake delay)
CONFIG_ZMK_SLEEP=n
```

## Pairing with the Receiver

Connect the XIAO BLE Receiver over USB and open its CDC ACM serial console (`115200 bps`):

```text
rx forget     # Clear existing bonds (optional)
rx scan       # Scan for BLE HID keyboards
rx pair 0     # Pair with index #0
rx stats      # Check connection, PHY, LLPM, RSSI, and HID counters
rx scale 100  # Optional cursor scaling (10..300%)
```
