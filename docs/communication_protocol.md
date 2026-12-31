# RS485 Communication Protocol

## Physical layer

The central controller is the bus master. Monitoring nodes are addressed slaves and transmit only in response to a master request. The shared bus uses half-duplex RS485 at 9600 baud, 8 data bits, no parity, and one stop bit.

The transmitter-enable and receiver-enable signals of each transceiver are driven together. The direction signal is HIGH during transmission and LOW during reception.

## Frame format

```text
!DD,SS,CMD,SEQ,PAYLOAD*CRC16\n
```

| Field | Description |
|---|---|
| `!` | Frame start character. |
| `DD` | Destination node address in two-digit hexadecimal. |
| `SS` | Source node address in two-digit hexadecimal. |
| `CMD` | Command or response name. |
| `SEQ` | Decimal sequence number matching a request and response. |
| `PAYLOAD` | Comma-separated command data or sensor values. |
| `CRC16` | Four hexadecimal digits. |

CRC is Modbus CRC-16 (initial value `0xFFFF`, reflected polynomial `0xA001`) calculated over the bytes between `!` and `*`, excluding both delimiters.

## Node addresses

| Address | Node |
|---:|---|
| `00` | Central controller |
| `01` | Environmental monitoring |
| `02` | Solar monitoring |
| `03` | Extension-node template |
| `FF` | Broadcast destination |

## Commands

| Command | Direction | Description |
|---|---|---|
| `PING` | Master to node | Requests node identification. |
| `PONG` | Node to master | Returns the node function. |
| `SAMPLE` | Master to node | Acquires a new measurement set and returns `DATA`. |
| `GET_DATA` | Master to node | Returns the latest measurement set. |
| `STATUS` | Master to node | Returns node availability and sensor status. |
| `DATA` | Node to master | Carries the requested measurement payload. |

Only the addressed node responds to a request. The master waits for the matching source address and sequence number before scheduling another request. Payload fields are comma-separated ASCII values; the frame delimiters `!`, `*`, carriage return, and line feed are reserved and must not appear inside a payload value.

## Environmental payload

The environmental node returns 14 comma-separated integer fields:

```text
mask,aht21_temp_x100,aht21_rh_x100,ens160_aqi,ens160_eco2_ppm,ens160_tvoc_ppb,lm75b_temp_x100,dht22_temp_x100,dht22_rh_x100,aht10_temp_x100,aht10_rh_x100,dht11_temp_x100,dht11_rh_x100,mlx90614_object_temp_x100
```

The validity mask uses the following bits:

| Bit | Measurement group |
|---:|---|
| 0 | AHT21 temperature and relative humidity |
| 1 | ENS160 air-quality values |
| 2 | LM75B temperature |
| 3 | DHT22 temperature and relative humidity |
| 4 | AHT10 temperature and relative humidity |
| 5 | DHT11 temperature and relative humidity |
| 6 | MLX90614 object temperature |

Temperature and relative humidity are scaled by 100. A value of `-32768` indicates an unavailable scaled measurement. An unavailable ENS160 integer field is reported as `-1`. The validity mask determines which sensor groups returned valid measurements.

## Solar payload

The solar node returns four comma-separated integer fields:

```text
mask,irradiance_raw,illuminance_raw,wind_raw
```

| Bit | Measurement |
|---:|---|
| 0 | Irradiance sensor |
| 1 | Ambient illuminance sensor |
| 2 | Wind-speed sensor |

The raw values use the sensor scaling retained from the Modbus acquisition routines:

- Irradiance: `irradiance_raw / 10` W/m².
- Illuminance: `illuminance_raw / 1000` lux.
- Wind speed: `wind_raw / 10` m/s.

An unavailable measurement is reported as `-1`; the validity mask identifies which values are available.

## Internal solar-sensor Modbus links

The solar node polls each instrument through its own RS485 transceiver and SoftwareSerial interface.

| Instrument | Slave address | Baud rate | Function | Start register | Register count |
|---|---:|---:|---:|---:|---:|
| Irradiance | 1 | 4800 | 03 | `0x0000` | 1 |
| Illuminance | 1 | 9600 | 03 | `0x0002` | 2 |
| Wind speed | 2 | 9600 | 03 | `0x0000` | 1 |

The node validates the Modbus response address, function, byte count, and CRC before accepting a measurement.
