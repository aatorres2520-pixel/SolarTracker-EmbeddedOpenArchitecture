# Firmware

This directory contains the PlatformIO firmware projects for the central controller and the modular monitoring nodes.

## Projects

- `01_Central_ESP32/`: ESP32-based central tracking controller.
- `02_Environmental_Node/`: ATmega328P environmental monitoring node.
- `03_Solar_Monitoring_Node/`: ATmega328P solar-resource monitoring node.
- `04_Extension_Node_Template/`: ATmega328P template for additional addressed nodes.

Each project includes its own `platformio.ini` configuration and source directory. The shared communication library is maintained in `../../libraries/RS485Protocol` relative to each project.
