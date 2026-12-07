# esp-node-modules

ESP-IDF components for hardware attached to a node: sensors, and later actuators and other devices.
They build on [esp-node-platform](https://github.com/artcom/esp-node-platform)
apps but do not depend on its components.

Requires ESP-IDF v6.1 or newer.

## Components

| Component | Purpose |
|---|---|
| [`ld2410_presence`](components/ld2410_presence/README.md) | LD2410B / LD2410C presence adapter: retryable init, reconfigure at runtime, tells sensor silence apart from vacancy, presence callback |

`ld2410_presence` talks to the module through the registry driver [`jef-sure/ld2410c`](https://components.espressif.com/components/jef-sure/ld2410c). It is written for the LD2410C; the LD2410B speaks the same UART protocol.

## Use in an app

Add the component to the app's `main/idf_component.yml`, pinned to a tag of this repo. The driver comes with it from the registry:

```yaml
dependencies:
  ld2410_presence:
    git: https://github.com/artcom/esp-node-modules.git
    path: components/ld2410_presence
    version: v2.0.0
```

UART port, pins and baud rate are set via Kconfig (`CONFIG_LD2410_UART_PORT_NUM`, `CONFIG_LD2410_UART_TX`, `CONFIG_LD2410_UART_RX`, `CONFIG_LD2410_UART_BAUD_RATE`) in the app's `sdkconfig.defaults`.

## Versioning

One tag for the whole repo (`vMAJOR.MINOR.PATCH`).

## Development

`test_app/` builds every component from this checkout; CI runs it on each push:

```sh
. ~/.espressif/tools/activate_idf_v6.1.sh
cd test_app && idf.py build
```

## License

MIT, see [LICENSE](LICENSE).
