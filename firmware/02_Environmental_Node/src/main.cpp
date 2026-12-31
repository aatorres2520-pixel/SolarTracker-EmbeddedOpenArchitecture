#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <SparkFun_ENS160.h>
#include <Adafruit_MLX90614.h>
#include <DHT.h>
#include <RS485Protocol.h>

static const uint8_t NODE_ID = 1;
static const uint8_t MASTER_ID = 0;
static const uint32_t BUS_BAUD = 9600;
static const uint8_t RS485_DE_RE_PIN = 7;
static const uint8_t DHT22_PIN = 2;
static const uint8_t DHT11_PIN = 3;
static const uint8_t DHT22_TYPE = DHT22;
static const uint8_t DHT11_TYPE = DHT11;
static const uint8_t TCA9545_ADDRESS = 0x70;
static const uint8_t ENVIRONMENT_CHANNEL = 0;
static const uint8_t CABINET_CHANNEL = 1;
static const uint8_t PV_CHANNEL = 2;
static const uint8_t LM75B_ADDRESS = 0x48;

Adafruit_AHTX0 aht21;
Adafruit_AHTX0 aht10;
SparkFun_ENS160 ens160;
Adafruit_MLX90614 mlx90614;
DHT cabinetDht(DHT22_PIN, DHT22_TYPE);
DHT pvDht(DHT11_PIN, DHT11_TYPE);
RS485Protocol::FrameReceiver receiver;

bool aht21Ready = false;
bool ens160Ready = false;
bool lm75Ready = false;
bool aht10Ready = false;
bool mlxReady = false;

struct EnvironmentalData {
    uint16_t mask;
    int32_t values[13];
};

bool selectMuxChannel(uint8_t channel) {
    if (channel > 3) return false;
    Wire.beginTransmission(TCA9545_ADDRESS);
    Wire.write(static_cast<uint8_t>(1U << channel));
    return Wire.endTransmission() == 0;
}

bool initializeLm75() {
    Wire.beginTransmission(LM75B_ADDRESS);
    Wire.write(0x00);
    return Wire.endTransmission() == 0;
}

float readLm75Temperature() {
    Wire.beginTransmission(LM75B_ADDRESS);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return NAN;
    if (Wire.requestFrom(LM75B_ADDRESS, static_cast<uint8_t>(2)) != 2) return NAN;
    const uint16_t raw = (static_cast<uint16_t>(Wire.read()) << 8)
                       | static_cast<uint16_t>(Wire.read());
    return static_cast<int16_t>(raw) / 256.0f;
}

int32_t toCentiUnits(float value) {
    if (!isfinite(value)) return -32768L;
    return static_cast<int32_t>(lroundf(value * 100.0f));
}

void initializeSensors() {
    Wire.begin();
    cabinetDht.begin();
    pvDht.begin();

    if (selectMuxChannel(ENVIRONMENT_CHANNEL)) {
        aht21Ready = aht21.begin();
        ens160Ready = ens160.begin();
        if (ens160Ready) ens160.setOperatingMode(SFE_ENS160_STANDARD);
        lm75Ready = initializeLm75();
    }

    if (selectMuxChannel(CABINET_CHANNEL)) {
        aht10Ready = aht10.begin();
    }

    if (selectMuxChannel(PV_CHANNEL)) {
        mlxReady = mlx90614.begin();
    }
}

EnvironmentalData acquireEnvironmentalData() {
    EnvironmentalData data = {};
    for (uint8_t i = 0; i < 13; ++i) data.values[i] = -32768L;
    data.values[2] = -1;
    data.values[3] = -1;
    data.values[4] = -1;

    if (selectMuxChannel(ENVIRONMENT_CHANNEL)) {
        if (aht21Ready) {
            sensors_event_t humidityEvent;
            sensors_event_t temperatureEvent;
            aht21.getEvent(&humidityEvent, &temperatureEvent);
            data.values[0] = toCentiUnits(temperatureEvent.temperature);
            data.values[1] = toCentiUnits(humidityEvent.relative_humidity);
            if (data.values[0] != -32768L && data.values[1] != -32768L) data.mask |= (1U << 0);
        }
        if (ens160Ready) {
            data.values[2] = ens160.getAQI();
            data.values[3] = ens160.getECO2();
            data.values[4] = ens160.getTVOC();
            data.mask |= (1U << 1);
        }
        if (lm75Ready) {
            data.values[5] = toCentiUnits(readLm75Temperature());
            if (data.values[5] != -32768L) data.mask |= (1U << 2);
        }
    }

    const float cabinetTemperature = cabinetDht.readTemperature();
    const float cabinetHumidity = cabinetDht.readHumidity();
    data.values[6] = toCentiUnits(cabinetTemperature);
    data.values[7] = toCentiUnits(cabinetHumidity);
    if (data.values[6] != -32768L && data.values[7] != -32768L) data.mask |= (1U << 3);

    if (selectMuxChannel(CABINET_CHANNEL) && aht10Ready) {
        sensors_event_t humidityEvent;
        sensors_event_t temperatureEvent;
        aht10.getEvent(&humidityEvent, &temperatureEvent);
        data.values[8] = toCentiUnits(temperatureEvent.temperature);
        data.values[9] = toCentiUnits(humidityEvent.relative_humidity);
        if (data.values[8] != -32768L && data.values[9] != -32768L) data.mask |= (1U << 4);
    }

    data.values[10] = toCentiUnits(pvDht.readTemperature());
    data.values[11] = toCentiUnits(pvDht.readHumidity());
    if (data.values[10] != -32768L && data.values[11] != -32768L) data.mask |= (1U << 5);

    if (selectMuxChannel(PV_CHANNEL) && mlxReady) {
        data.values[12] = toCentiUnits(mlx90614.readObjectTempC());
        if (data.values[12] != -32768L) data.mask |= (1U << 6);
    }

    return data;
}

void sendData(uint16_t sequence) {
    const EnvironmentalData data = acquireEnvironmentalData();
    char payload[RS485Protocol::MAX_PAYLOAD];
    snprintf(payload, sizeof(payload),
             "%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld",
             static_cast<unsigned int>(data.mask),
             static_cast<long>(data.values[0]), static_cast<long>(data.values[1]),
             static_cast<long>(data.values[2]), static_cast<long>(data.values[3]),
             static_cast<long>(data.values[4]), static_cast<long>(data.values[5]),
             static_cast<long>(data.values[6]), static_cast<long>(data.values[7]),
             static_cast<long>(data.values[8]), static_cast<long>(data.values[9]),
             static_cast<long>(data.values[10]), static_cast<long>(data.values[11]),
             static_cast<long>(data.values[12]));
    digitalWrite(RS485_DE_RE_PIN, HIGH);
    delayMicroseconds(200);
    RS485Protocol::sendFrame(Serial, MASTER_ID, NODE_ID, "DATA", sequence, payload);
    Serial.flush();
    delayMicroseconds(200);
    digitalWrite(RS485_DE_RE_PIN, LOW);
}

void handleFrame(const RS485Protocol::Frame &frame) {
    if (frame.destination != NODE_ID && frame.destination != RS485Protocol::BROADCAST_ID) return;

    if (strcmp(frame.command, "PING") == 0) {
        digitalWrite(RS485_DE_RE_PIN, HIGH);
        RS485Protocol::sendFrame(Serial, frame.source, NODE_ID, "PONG", frame.sequence, "ENVIRONMENTAL");
        Serial.flush();
        digitalWrite(RS485_DE_RE_PIN, LOW);
    } else if (strcmp(frame.command, "SAMPLE") == 0 || strcmp(frame.command, "GET_DATA") == 0) {
        sendData(frame.sequence);
    } else if (strcmp(frame.command, "STATUS") == 0) {
        char payload[48];
        snprintf(payload, sizeof(payload), "READY,%u,%u,%u,%u,%u",
                 static_cast<unsigned int>(aht21Ready),
                 static_cast<unsigned int>(ens160Ready),
                 static_cast<unsigned int>(lm75Ready),
                 static_cast<unsigned int>(aht10Ready),
                 static_cast<unsigned int>(mlxReady));
        digitalWrite(RS485_DE_RE_PIN, HIGH);
        RS485Protocol::sendFrame(Serial, frame.source, NODE_ID, "STATUS", frame.sequence, payload);
        Serial.flush();
        digitalWrite(RS485_DE_RE_PIN, LOW);
    }
}

void setup() {
    pinMode(RS485_DE_RE_PIN, OUTPUT);
    digitalWrite(RS485_DE_RE_PIN, LOW);
    Serial.begin(BUS_BAUD);
    initializeSensors();
}

void loop() {
    RS485Protocol::Frame frame;
    if (receiver.poll(Serial, frame)) handleFrame(frame);
}
