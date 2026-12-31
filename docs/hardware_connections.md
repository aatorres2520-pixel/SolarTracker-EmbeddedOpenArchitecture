# Hardware Connections

## Central controller: ESP32 DevKitC

| Function | ESP32 pin |
|---|---:|
| RS485 UART2 RX | GPIO16 |
| RS485 UART2 TX | GPIO17 |
| RS485 DE and /RE | GPIO21 |
| microSD CS | GPIO22 |
| microSD SCK | GPIO18 |
| microSD MISO | GPIO19 |
| microSD MOSI | GPIO23 |
| Azimuth encoder A | GPIO34 |
| Azimuth encoder B | GPIO35 |
| Elevation encoder A | GPIO36 |
| Elevation encoder B | GPIO39 |
| Azimuth L298N IN1 | GPIO25 |
| Azimuth L298N IN2 | GPIO26 |
| Azimuth L298N ENA | GPIO27 |
| Elevation L298N IN3 | GPIO13 |
| Elevation L298N IN4 | GPIO14 |
| Elevation L298N ENB | GPIO4 |
| Azimuth lower-limit input | GPIO32 |
| Elevation lower-limit input | GPIO33 |

The encoder pins are input-only ESP32 pins. The encoder outputs must provide valid logic levels; add external pull-ups when required by the encoder output stage. The firmware counts rising edges on channel A and reads channel B for direction. The default conversion assumes a 1024-PPR encoder mounted on the motor shaft and a 65:1 gearbox.

The two limit inputs are configured with internal pull-ups. The default wiring is a normally-closed switch between the input and GND; the input becomes HIGH when the switch opens. Software travel limits are also applied to both axes. The pin assignments and polarity can be changed in `Config.h`.

The two enable pins use ESP32 LEDC PWM at 20 kHz. Remove the L298N enable jumpers when driving ENA and ENB from the ESP32. Connect motor power to the motor-driver supply terminals and maintain a common reference ground with the controller. Select the motor supply and driver according to the motor's rated voltage and current.

## RS485 network

The central, environmental, solar, and extension nodes share one two-wire differential bus:

- Connect all A terminals to the bus A conductor.
- Connect all B terminals to the bus B conductor.
- Connect the reference grounds as required by the transceiver installation.
- Use a linear bus topology with termination at the two physical ends of the trunk.
- Avoid star branches and ensure that only the addressed slave responds to a master request.

Tie DE and /RE together on each transceiver and connect the pair to the firmware direction pin. The central ESP32 uses UART2 at GPIO16/GPIO17 and GPIO21 for direction control. Both ATmega328P nodes use the hardware UART on D0/RX and D1/TX; their USB serial interface is therefore not available for simultaneous console output while connected to the RS485 bus.

The TTL side of the central transceiver must be compatible with the ESP32's 3.3-V logic. If the selected transceiver module drives RO at 5 V, use a suitable level shifter or a 3.3-V-compatible transceiver interface on the ESP32 RX line.

## Environmental node: Arduino Nano ATmega328P

| Function | Nano pin |
|---|---:|
| RS485 RX | D0 / RX |
| RS485 TX | D1 / TX |
| RS485 DE and /RE | D7 |
| DHT22 cabinet sensor | D2 |
| DHT11 photovoltaic-zone sensor | D3 |
| TCA9545A SDA | A4 |
| TCA9545A SCL | A5 |

The TCA9545A default address is `0x70`. The firmware selects one channel at a time:

| TCA9545A channel | Zone | I2C devices |
|---:|---|---|
| 0 | Ambient environment | AHT21, ENS160, LM75B |
| 1 | Cabinet | AHT10 |
| 2 | Photovoltaic module | MLX90614 |

The DHT22 and DHT11 use their dedicated digital pins and are sampled with their corresponding zones. The environmental node acquires all three zones with one ATmega328P.

## Solar monitoring node: Arduino Nano ATmega328P

The hardware UART (D0/RX and D1/TX) connects to the central RS485 bus. D12 controls the external bus transceiver direction.

| Internal instrument | SoftwareSerial RX | SoftwareSerial TX | DE and /RE |
|---|---:|---:|---:|
| Irradiance | D2 | D3 | D8 |
| Illuminance | D4 | D5 | D9 |
| Wind speed | D6 | D7 | D10 |

The three internal sensor links are polled sequentially. The node then returns one consolidated measurement frame to the ESP32.

## microSD reader

The central controller uses the SPI microSD reader with the ESP32 VSPI pins listed above. Format the card as FAT16 or FAT32. The product reference specifies SPI operation and 3.3-V to 5-V module input compatibility; use a supply and signal levels appropriate for the ESP32 interface.