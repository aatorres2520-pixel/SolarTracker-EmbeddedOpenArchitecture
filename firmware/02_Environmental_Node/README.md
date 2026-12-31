# Environmental Monitoring Node — ATmega328P

This PlatformIO project implements the environmental monitoring node using one Arduino Nano ATmega328P.

The node acquires measurements from multiple environmental zones. An I2C switch selects the sensor channel, while digital sensors use dedicated microcontroller inputs. Measurement data is returned to the central controller through the addressed RS485 interface.

## Build

```bash
pio run
```

Target: `nanoatmega328new` (Arduino Nano ATmega328P, new bootloader).
