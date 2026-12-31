# Solar Monitoring Node — ATmega328P

This PlatformIO project implements the solar-resource monitoring node using an Arduino Nano ATmega328P.

The node polls the irradiance, ambient-illuminance, and wind-speed instruments through separate local RS485/Modbus RTU interfaces. It consolidates the acquired values into an addressed response for the central controller.

## Build

```bash
pio run
```

Target: `nanoatmega328new` (Arduino Nano ATmega328P, new bootloader).
