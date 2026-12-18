# GARO GLB Wallbox (ESPHome)

ESPHome replacement for the GARO WLAN/Raspberry Pi module 353437 on classic GLB wallboxes (e.g. `GLBPDC-T222FC`).

## What it does

- Talks to the wallbox AVR over UART 9600 8N1 via the `garo_wallbox` external component.
- Publishes telemetry: charging state, power/currents (raw + scaled), energy, temperatures, limits, identity/firmware, diagnostics.
- Bounded control: charge current limit, charge output and clear inhibit; writes only
  happen while the `GLB control enable` arm switch is ON.

## Where to connect

The ESP32 replaces the **WLAN module 353437** in the **2×20 (40-pin) socket** on the wallbox mainboard.

| 40-pin socket | ESP32-S3 |
| --- | --- |
| Pin 2 (5V) | 5V input |
| Pin 6 (GND) | GND |
| Pin 8 (TXD) | GPIO17 (TX) |
| Pin 10 (RXD) | GPIO18 (RX) |

`TXD`/`RXD` are named as on the original Pi module. Pin numbering is shown in the diagram (odd left, even right, pin 1 bottom-left).

## Wiring diagram

![Wiring schematic](wiring.svg)

Set the DIP switches (SW1/SW2) per the GARO manual and match `max_current_limit` in `garo-wallbox.yaml` to them.
Otherwise limits can fail silently and the requested value is not actually available as charging current.

## Control safety

- The runtime safety arm is the Home Assistant switch `GLB control enable`  (`kind: control_enabled`).
  It is always OFF at boot (`restore_mode: ALWAYS_OFF`), cannot restore ON, and must be armed manually in Home Assistant after every reboot.
- `arm_timeout: 0s` in the current YAML disables auto-disarm; the arm stays ON until switched off.

## Safety

- Wallbox switches **230/400 V AC**. Work only as a qualified person, with power off.
- Mainboard pinout, UART levels and SELV/isolation are **not verified yet**; verify them before connecting.
- Never disable RCD/DC-leakage, temperature, contactor or CP/PP safety functions.
- Never OTA while charging; never leave prototype control hardware charging unattended.
