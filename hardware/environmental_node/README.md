# Environmental Monitoring Hardware

One Arduino Nano ATmega328P acquires all three measurement zones. A TCA9545A I2C switch selects the I2C sensor group; DHT22 and DHT11 use dedicated digital inputs.

| Zone | Interface | Devices |
|---|---|---|
| Ambient environment | TCA9545A channel 0 | AHT21, ENS160, LM75B |
| Cabinet | TCA9545A channel 1 and D2 | AHT10, DHT22 |
| Photovoltaic module | TCA9545A channel 2 and D3 | MLX90614, DHT11 |

The central RS485 bus uses the Nano hardware UART (D0/RX and D1/TX). Transceiver DE and /RE are tied together and controlled by D7.
