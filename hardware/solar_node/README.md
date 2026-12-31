# Solar Monitoring Hardware

One Arduino Nano ATmega328P reads the irradiance, ambient-illuminance, and wind-speed instruments through three internal RS485 links. The acquired values are combined into one addressed response for the central controller.

| Instrument | RX / TX | DE and /RE | Baud rate |
|---|---|---:|---:|
| Irradiance | D2 / D3 | D8 | 4800 |
| Ambient illuminance | D4 / D5 | D9 | 9600 |
| Wind speed | D6 / D7 | D10 | 9600 |

The external central RS485 bus uses the Nano hardware UART (D0/RX and D1/TX), with DE and /RE controlled by D12.
