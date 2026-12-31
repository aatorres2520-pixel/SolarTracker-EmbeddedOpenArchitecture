# Firmware Reference

## Central controller

The ESP32 firmware contains the solar-position calculation, reference generation, encoder feedback, PD/PID/GPI control selection, H-bridge outputs, RS485 scheduler, and microSD logger.

The solar-position routine follows the Cooper-based implementation. The site coordinates and UTC offset are configured from the serial interface. The date and local time are entered at startup through the `TIME` command. The real-time control laws execute on the ESP32.

The tracking controller uses the model parameters and controller gains present in the MATLAB simulation sources. The motor interface converts the resulting torque command into PWM using the per-axis torque-to-PWM calibration constants in `Config.h`.

## Environmental monitoring node

One ATmega328P manages the three environmental zones. The TCA9545A selects the I2C channel for AHT21/ENS160/LM75B, AHT10, and MLX90614 devices. DHT22 and DHT11 sensors are connected to separate digital inputs. Each acquisition request returns the sensor validity mask and the measurement fields defined in the communication protocol.

## Solar monitoring node

The solar monitoring node polls the irradiance, illuminance, and wind-speed instruments over their individual Modbus RTU links. Responses are checked for address, function, byte count, and CRC. Valid raw values are consolidated into a single payload.

## Extension node

The extension template implements the same address, request, and response structure. A new module adds its own acquisition code to `acquireCustomMeasurements()` and returns its payload to the master. The payload is also stored in `node_frames.csv`, independently of the central controller's sensor-specific decoders.
