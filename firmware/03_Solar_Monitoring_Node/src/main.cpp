#include <Arduino.h>
#include <SoftwareSerial.h>
#include <RS485Protocol.h>

static const uint8_t NODE_ID = 2;
static const uint8_t MASTER_ID = 0;
static const uint32_t BUS_BAUD = 9600;
static const uint8_t MASTER_DE_RE_PIN = 12;

SoftwareSerial irradiancePort(2, 3);
SoftwareSerial illuminancePort(4, 5);
SoftwareSerial windPort(6, 7);

static const uint8_t IRRADIANCE_DE_PIN = 8;
static const uint8_t ILLUMINANCE_DE_PIN = 9;
static const uint8_t WIND_DE_PIN = 10;

static const uint8_t IRRADIANCE_ADDRESS = 0x01;
static const uint16_t IRRADIANCE_REGISTER = 0x0000;
static const uint8_t ILLUMINANCE_ADDRESS = 0x01;
static const uint16_t ILLUMINANCE_REGISTER = 0x0002;
static const uint8_t WIND_ADDRESS = 0x02;
static const uint16_t WIND_REGISTER = 0x0000;

RS485Protocol::FrameReceiver masterReceiver;

uint16_t modbusCrc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t position = 0; position < length; ++position) {
        crc ^= data[position];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1U) ^ 0xA001U)
                             : static_cast<uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

bool readModbusRegisters(SoftwareSerial &port, uint8_t directionPin,
                         uint8_t address, uint16_t startRegister,
                         uint16_t registerCount, uint8_t expectedBytes,
                         uint8_t *data, uint16_t timeoutMs = 350) {
    uint8_t request[8] = {
        address, 0x03,
        static_cast<uint8_t>(startRegister >> 8),
        static_cast<uint8_t>(startRegister & 0xFF),
        static_cast<uint8_t>(registerCount >> 8),
        static_cast<uint8_t>(registerCount & 0xFF), 0, 0
    };
    const uint16_t requestCrc = modbusCrc16(request, 6);
    request[6] = static_cast<uint8_t>(requestCrc & 0xFF);
    request[7] = static_cast<uint8_t>(requestCrc >> 8);

    port.listen();
    while (port.available()) port.read();
    digitalWrite(directionPin, HIGH);
    delayMicroseconds(250);
    port.write(request, sizeof(request));
    port.flush();
    delayMicroseconds(250);
    digitalWrite(directionPin, LOW);

    const uint8_t expectedLength = 5 + expectedBytes;
    uint8_t response[16] = {};
    uint8_t received = 0;
    const uint32_t start = millis();
    while (received < expectedLength && millis() - start < timeoutMs) {
        if (port.available()) response[received++] = static_cast<uint8_t>(port.read());
    }
    if (received != expectedLength) return false;
    if (response[0] != address || response[1] != 0x03 || response[2] != expectedBytes) return false;

    const uint16_t receivedCrc = static_cast<uint16_t>(response[expectedLength - 2])
                               | (static_cast<uint16_t>(response[expectedLength - 1]) << 8);
    if (modbusCrc16(response, expectedLength - 2) != receivedCrc) return false;

    memcpy(data, response + 3, expectedBytes);
    return true;
}

struct SolarData {
    uint16_t mask;
    int32_t irradianceRaw;
    int32_t illuminanceRaw;
    int32_t windRaw;
};

SolarData acquireSolarData() {
    SolarData data = {0, -1, -1, -1};
    uint8_t registers[4] = {};

    if (readModbusRegisters(irradiancePort, IRRADIANCE_DE_PIN,
                            IRRADIANCE_ADDRESS, IRRADIANCE_REGISTER,
                            1, 2, registers)) {
        data.irradianceRaw = (static_cast<uint16_t>(registers[0]) << 8)
                           | registers[1];
        data.mask |= (1U << 0);
    }

    if (readModbusRegisters(illuminancePort, ILLUMINANCE_DE_PIN,
                            ILLUMINANCE_ADDRESS, ILLUMINANCE_REGISTER,
                            2, 4, registers)) {
        data.illuminanceRaw = (static_cast<uint32_t>(registers[0]) << 24)
                            | (static_cast<uint32_t>(registers[1]) << 16)
                            | (static_cast<uint32_t>(registers[2]) << 8)
                            | static_cast<uint32_t>(registers[3]);
        data.mask |= (1U << 1);
    }

    if (readModbusRegisters(windPort, WIND_DE_PIN,
                            WIND_ADDRESS, WIND_REGISTER,
                            1, 2, registers)) {
        data.windRaw = (static_cast<uint16_t>(registers[0]) << 8)
                     | registers[1];
        data.mask |= (1U << 2);
    }

    return data;
}

void sendSolarData(uint16_t sequence) {
    const SolarData data = acquireSolarData();
    char payload[64];
    snprintf(payload, sizeof(payload), "%u,%ld,%ld,%ld",
             static_cast<unsigned int>(data.mask), static_cast<long>(data.irradianceRaw),
             static_cast<long>(data.illuminanceRaw),
             static_cast<long>(data.windRaw));
    digitalWrite(MASTER_DE_RE_PIN, HIGH);
    delayMicroseconds(200);
    RS485Protocol::sendFrame(Serial, MASTER_ID, NODE_ID, "DATA", sequence, payload);
    Serial.flush();
    delayMicroseconds(200);
    digitalWrite(MASTER_DE_RE_PIN, LOW);
}

void handleMasterFrame(const RS485Protocol::Frame &frame) {
    if (frame.destination != NODE_ID && frame.destination != RS485Protocol::BROADCAST_ID) return;

    if (strcmp(frame.command, "PING") == 0) {
        digitalWrite(MASTER_DE_RE_PIN, HIGH);
        RS485Protocol::sendFrame(Serial, frame.source, NODE_ID, "PONG", frame.sequence, "SOLAR");
        Serial.flush();
        digitalWrite(MASTER_DE_RE_PIN, LOW);
    } else if (strcmp(frame.command, "SAMPLE") == 0 || strcmp(frame.command, "GET_DATA") == 0) {
        sendSolarData(frame.sequence);
    } else if (strcmp(frame.command, "STATUS") == 0) {
        digitalWrite(MASTER_DE_RE_PIN, HIGH);
        RS485Protocol::sendFrame(Serial, frame.source, NODE_ID, "STATUS", frame.sequence, "READY,IRRADIANCE,LIGHT,WIND");
        Serial.flush();
        digitalWrite(MASTER_DE_RE_PIN, LOW);
    }
}

void setup() {
    pinMode(MASTER_DE_RE_PIN, OUTPUT);
    pinMode(IRRADIANCE_DE_PIN, OUTPUT);
    pinMode(ILLUMINANCE_DE_PIN, OUTPUT);
    pinMode(WIND_DE_PIN, OUTPUT);
    digitalWrite(MASTER_DE_RE_PIN, LOW);
    digitalWrite(IRRADIANCE_DE_PIN, LOW);
    digitalWrite(ILLUMINANCE_DE_PIN, LOW);
    digitalWrite(WIND_DE_PIN, LOW);

    Serial.begin(BUS_BAUD);
    irradiancePort.begin(4800);
    illuminancePort.begin(9600);
    windPort.begin(9600);
}

void loop() {
    RS485Protocol::Frame frame;
    if (masterReceiver.poll(Serial, frame)) handleMasterFrame(frame);
}
