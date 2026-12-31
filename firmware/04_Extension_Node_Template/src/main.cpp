#include <Arduino.h>
#include <RS485Protocol.h>

static const uint8_t NODE_ID = 3;
static const uint8_t MASTER_ID = 0;
static const uint32_t BUS_BAUD = 9600;
static const uint8_t RS485_DE_RE_PIN = 7;

RS485Protocol::FrameReceiver receiver;
bool acquireCustomMeasurements(char *payload, size_t capacity) {
    payload[0] = '\0';
    return false;
}

void sendResponse(uint8_t destination, const char *command,
                  uint16_t sequence, const char *payload) {
    digitalWrite(RS485_DE_RE_PIN, HIGH);
    delayMicroseconds(200);
    RS485Protocol::sendFrame(Serial, destination, NODE_ID, command, sequence, payload);
    Serial.flush();
    delayMicroseconds(200);
    digitalWrite(RS485_DE_RE_PIN, LOW);
}

void handleFrame(const RS485Protocol::Frame &frame) {
    if (frame.destination != NODE_ID && frame.destination != RS485Protocol::BROADCAST_ID) return;

    if (strcmp(frame.command, "PING") == 0) {
        sendResponse(frame.source, "PONG", frame.sequence, "EXTENSION");
    } else if (strcmp(frame.command, "STATUS") == 0) {
        sendResponse(frame.source, "STATUS", frame.sequence, "READY,CUSTOM_SENSOR_PROFILE_REQUIRED");
    } else if (strcmp(frame.command, "SAMPLE") == 0 || strcmp(frame.command, "GET_DATA") == 0) {
        char payload[RS485Protocol::MAX_PAYLOAD];
        if (acquireCustomMeasurements(payload, sizeof(payload))) {
            sendResponse(frame.source, "DATA", frame.sequence, payload);
        } else {
            sendResponse(frame.source, "DATA", frame.sequence, "NO_SENSOR_PROFILE");
        }
    }
}

void setup() {
    pinMode(RS485_DE_RE_PIN, OUTPUT);
    digitalWrite(RS485_DE_RE_PIN, LOW);
    Serial.begin(BUS_BAUD);
}

void loop() {
    RS485Protocol::Frame frame;
    if (receiver.poll(Serial, frame)) handleFrame(frame);
}
