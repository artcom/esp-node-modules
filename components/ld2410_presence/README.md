# ld2410_presence

Presence adapter for the HLK-LD2410B / LD2410C mmWave radar over UART. Brings the module up,
applies tuning, runs a monitoring task and reports zone changes through a callback. It knows
nothing about MQTT or ACMS.

Built on the registry driver [`jef-sure/ld2410c`](https://components.espressif.com/components/jef-sure/ld2410c),
written for the LD2410C; the LD2410B speaks the same protocol (verified with module firmware
V2.44.25070917). The driver does no locking, so the component guards its handle with a mutex:
the monitoring task reads frames while `ld2410_sensor_reconfigure()` sends commands from another
task. Only presence and configuration commands are used; engineering mode, light sensor and
noise calibration are not wired up.

## API

```c
bool ld2410_sensor_init(const ld2410_sensor_config_t *config);         // retryable, see below
bool ld2410_sensor_reconfigure(const ld2410_sensor_config_t *config);  // live, keeps task and callback
bool ld2410_sensor_get_presence(void);                                 // last real reading
void ld2410_sensor_deinit(void);
```

`ld2410_sensor_config_t`: resolution (20 or 75 cm), max distance gates, no-presence timeout,
per-gate moving and stationary sensitivity (`LD2410_SENSOR_GATE_COUNT` = 9 entries, `NULL` keeps
the module's values), onboard Bluetooth on/off, callback.

## UART wiring: Kconfig

`Kconfig.projbuild` adds the menu **LD2410 presence sensor** to `idf.py menuconfig`:

| Symbol | Default |
|---|---|
| `CONFIG_LD2410_UART_PORT_NUM` | 2 on ESP32 / ESP32-S3, else 1 |
| `CONFIG_LD2410_UART_TX` | 13 |
| `CONFIG_LD2410_UART_RX` | 14 |
| `CONFIG_LD2410_UART_BAUD_RATE` | 256000 (module factory default) |

**Set them in the app's `sdkconfig.defaults`, never only in menuconfig.** `sdkconfig` is
regenerated from `sdkconfig.defaults`; a value set only in the menu is gone on the next clone, the
build falls back to TX 13 / RX 14, and a healthy module never answers
(`Failed to communicate with the sensor`, then the app's retry loop).

## Applying tuning

Each write waits for the module's ACK (1 s). Steps fail independently, and a write the module
never acknowledges leaves the **previous** value in force. So the outcome line is either

- `Sensor ready: 20cm x 2 gates (0-40cm), vacate after 2s, BT on`, or
- a `WARN` `Sensor applied with failures (...)` naming the steps whose values are not in effect.

The usual cause of failures is a phone connected to the module over Bluetooth (vendor app): the
module serves the phone and UART commands time out. Disconnect and re-send the config.

The return value still means "could not talk to the module at all"; a partial apply returns
true, so the app does not drop into its unreachable-sensor retry.

Resolution and Bluetooth only take effect after a module restart. Both are read first; the module
restarts only when one of them actually changes. Per-step detail is at `DEBUG`:
`esp_log_level_set("LD2410_SENSOR", ESP_LOG_DEBUG)`.

## Silence is not vacancy

The module streams a data frame about every 100 ms whether or not anyone is there; the status
byte says `0` none, `1` moving, `2` stationary, `3` both. An empty room is reported as often as
an occupied one.

A dead or unplugged sensor must therefore not read as an empty room. If zone state were derived
from "presence detected and data fresh", losing the cable would publish a vacancy that looks
exactly like a real one, followed by permanent silence that looks like a stable empty room.
Downstream acts on it (lights off, room free) and nothing raises an alarm.

So two concerns are kept apart:

- **Zone state changes only on a frame that arrived and parsed.** No frame, no edge, no event.
  Calibration states `4` to `6` count as no presence.
- **Silence is a fault, logged.** After `LD2410_SENSOR_SILENCE_MS` (3 s, about 30 frames) without
  a frame the task logs `Sensor stopped responding`, naming the zone state it holds, once on the
  edge. Recovery logs once too.

The fault is logged, not published: a subscriber still cannot tell "sensor dead" from "nobody
there", but no longer gets a false vacancy. `ld2410_sensor_get_presence()` returns the last real
reading. Publishing a health state is the next step if operators need it on a dashboard.

## Why init is retryable

If the module does not answer its handshake, the app should retry rather than stall or reboot.
A reboot loop is the worst outcome: log batches live only in RAM, so each loop destroys the
evidence of why.

`ld2410_sensor_init()` is safe to call repeatedly:

- The UART is installed by the component, guarded by `uart_is_driver_installed()`. The driver
  would fail a second install, and `ESP_ERROR_CHECK` on that aborts.
- The driver handle and mutex are created once, so retrying does not leak.
- Until the monitoring task exists, each attempt probes the module (enter config mode, read the
  firmware version, leave). The probe fails while the module is silent and logs the firmware
  version on the first success.

The retry **loop** belongs to the app: how long to keep trying is policy. The app should rebuild
the config on every attempt so tuning that arrived meanwhile is applied when the sensor answers.
Start everything else (network, MQTT, log upload, OTA server) before the sensor, so the node
stays observable and updatable while it waits.
