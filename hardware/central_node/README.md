# Central Controller Hardware

## Main components

- ESP32 DevKitC / ESP32-WROOM
- TTL-to-RS485 transceiver
- SPI microSD reader
- Two incremental encoder channels
- Two L298N H-bridge channels
- Azimuth and elevation limit switches

## Interfaces

| Function | ESP32 pin |
|---|---:|
| RS485 RX / TX | GPIO16 / GPIO17 |
| RS485 DE and /RE | GPIO21 |
| microSD CS | GPIO22 |
| microSD SCK / MISO / MOSI | GPIO18 / GPIO19 / GPIO23 |
| Azimuth encoder A / B | GPIO34 / GPIO35 |
| Elevation encoder A / B | GPIO36 / GPIO39 |
| Azimuth H-bridge IN1 / IN2 / ENA | GPIO25 / GPIO26 / GPIO27 |
| Elevation H-bridge IN3 / IN4 / ENB | GPIO13 / GPIO14 / GPIO4 |
| Lower-limit inputs, azimuth / elevation | GPIO32 / GPIO33 |

The central RS485 transceiver and microSD interfaces are described in [Hardware Connections](../../docs/hardware_connections.md).
