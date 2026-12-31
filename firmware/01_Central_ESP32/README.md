# Central Controller — ESP32

This PlatformIO project implements the central controller of the dual-axis solar-tracking platform.

The firmware coordinates solar-position references, encoder feedback, motor commands, RS485 node communication, operating modes, and microSD data logging. The source is organized into dedicated modules under `include/` and the application entry point under `src/`.

## Build

```bash
pio run
```

Target: `esp32dev` (ESP32 Dev Module).
