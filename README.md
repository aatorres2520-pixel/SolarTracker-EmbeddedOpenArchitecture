# Solar Tracker Open Architecture

Open embedded architecture for dual-axis solar tracking, environmental monitoring, and solar-resource acquisition.

## Overview

The platform is organized around an ESP32 central controller and ATmega328P-based monitoring nodes. The central controller manages the two-axis tracking subsystem, receives encoder feedback, coordinates remote measurements, and records system information. Monitoring nodes acquire sensor data locally and exchange addressed messages with the central controller through an RS485 communication network.

The environmental monitoring node uses one ATmega328P to manage multiple measurement zones. The solar monitoring node interfaces with irradiance, ambient-illuminance, and wind-speed instruments. A separate extension-node project provides a template for adding future monitoring modules.

## Repository contents

| Directory | Description |
|---|---|
| `docs/` | System architecture, firmware reference, communication protocol, and hardware documentation. |
| `firmware/` | PlatformIO projects for the ESP32 controller and ATmega328P nodes. |
| `hardware/` | Interconnection diagrams, electrical schematics, pin assignments, and bills of materials. |
| `libraries/` | Shared firmware libraries. |
| `mechanical/` | General assembly visualization files and rendered views. |

## Firmware projects

| Project | Target platform | Function |
|---|---|---|
| `01_Central_ESP32` | ESP32 Dev Module | Central tracking controller, encoder feedback, motor interface, RS485 coordination, and data logging. |
| `02_Environmental_Node` | Arduino Nano ATmega328P | Multi-zone environmental data acquisition. |
| `03_Solar_Monitoring_Node` | Arduino Nano ATmega328P | Solar-resource and wind measurement acquisition. |
| `04_Extension_Node_Template` | Arduino Nano ATmega328P | Reference project for additional addressed nodes. |

## Build

The firmware projects use PlatformIO. Build each project from its own directory:

```bash
cd firmware/01_Central_ESP32
pio run
```

```bash
cd firmware/02_Environmental_Node
pio run
```

```bash
cd firmware/03_Solar_Monitoring_Node
pio run
```

```bash
cd firmware/04_Extension_Node_Template
pio run
```

The shared `RS485Protocol` library is located in `libraries/RS485Protocol` and is referenced by the PlatformIO projects.

## Documentation

Start with the [system architecture documentation](docs/system_architecture/README.md). The [communication protocol](docs/communication_protocol.md), [firmware reference](docs/firmware_reference.md), and [hardware connections](docs/hardware_connections.md) provide additional implementation details.

## License

See the `LICENSE` file for the terms governing use and redistribution of the software in this repository.

## Acknowledgements

This project was developed at the Unidad Profesional Interdisciplinaria en Ingeniería y Tecnologías Avanzadas (UPIITA), Instituto Politécnico Nacional (IPN), within the research environment of the Laboratorio de Sistemas Dinámicos Aplicados.

The authors acknowledge the academic guidance and institutional environment that contributed to the development of this project.
