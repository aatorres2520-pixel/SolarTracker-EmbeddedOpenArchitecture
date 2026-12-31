# Extension Node Template — ATmega328P

This PlatformIO project provides a reference structure for additional addressed nodes in the RS485 network.

The template implements the common communication interface and provides an application-level location for adding module-specific acquisition routines. Sensor interfaces and measurement definitions are selected when a new node application is developed.

## Build

```bash
pio run
```

Target: `nanoatmega328new` (Arduino Nano ATmega328P, new bootloader).
