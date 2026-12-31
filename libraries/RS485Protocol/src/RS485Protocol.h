#ifndef RS485_PROTOCOL_H
#define RS485_PROTOCOL_H

#include <Arduino.h>
#include <Stream.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

namespace RS485Protocol {

static const uint8_t BROADCAST_ID = 0xFF;
static const size_t MAX_PAYLOAD = 176;
static const size_t MAX_FRAME = 224;

struct Frame {
    uint8_t destination;
    uint8_t source;
    char command[12];
    uint16_t sequence;
    char payload[MAX_PAYLOAD];
};

inline uint16_t crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1U) ^ 0xA001U)
                             : static_cast<uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

inline bool parseHexByte(char *field, uint8_t &value) {
    if (!field || strlen(field) != 2) return false;
    char *end = nullptr;
    const unsigned long parsed = strtoul(field, &end, 16);
    if (end != field + 2 || parsed > 0xFFUL) return false;
    value = static_cast<uint8_t>(parsed);
    return true;
}

inline bool sendFrame(Stream &port, uint8_t destination, uint8_t source,
                      const char *command, uint16_t sequence,
                      const char *payload = "") {
    if (!command) return false;
    if (!payload) payload = "";

    const size_t commandLength = strlen(command);
    const size_t payloadLength = strlen(payload);
    if (commandLength == 0 || commandLength >= 12 || payloadLength >= MAX_PAYLOAD ||
        strchr(command, ',') != nullptr || strchr(command, '*') != nullptr ||
        strchr(command, '!') != nullptr || strchr(command, '\r') != nullptr ||
        strchr(command, '\n') != nullptr) return false;

    for (size_t index = 0; index < payloadLength; ++index) {
        if (payload[index] == '!' || payload[index] == '*' ||
            payload[index] == '\r' || payload[index] == '\n') return false;
    }

    char body[MAX_FRAME];
    const int bodyLength = snprintf(body, sizeof(body), "%02X,%02X,%s,%u,%s",
                                    static_cast<unsigned int>(destination),
                                    static_cast<unsigned int>(source), command,
                                    static_cast<unsigned int>(sequence), payload);
    if (bodyLength <= 0 || static_cast<size_t>(bodyLength) >= sizeof(body)) return false;

    const uint16_t crc = crc16(reinterpret_cast<const uint8_t *>(body),
                               static_cast<size_t>(bodyLength));
    char frame[MAX_FRAME + 8];
    const int frameLength = snprintf(frame, sizeof(frame), "!%s*%04X\n", body,
                                     static_cast<unsigned int>(crc));
    if (frameLength <= 0 || static_cast<size_t>(frameLength) >= sizeof(frame)) return false;

    port.write(reinterpret_cast<const uint8_t *>(frame), static_cast<size_t>(frameLength));
    return true;
}

inline bool parseFrame(char *line, Frame &frame) {
    if (!line || line[0] != '!') return false;

    char *star = strchr(line, '*');
    if (!star || strlen(star + 1) != 4) return false;

    char *crcEnd = nullptr;
    const unsigned long receivedCrc = strtoul(star + 1, &crcEnd, 16);
    if (crcEnd != star + 5 || receivedCrc > 0xFFFFUL) return false;

    const uint16_t calculatedCrc = crc16(
        reinterpret_cast<const uint8_t *>(line + 1),
        static_cast<size_t>(star - (line + 1)));
    if (calculatedCrc != static_cast<uint16_t>(receivedCrc)) return false;

    *star = '\0';
    char *cursor = line + 1;
    char *fieldEnd = strchr(cursor, ',');
    if (!fieldEnd) return false;
    *fieldEnd = '\0';
    if (!parseHexByte(cursor, frame.destination)) return false;

    cursor = fieldEnd + 1;
    fieldEnd = strchr(cursor, ',');
    if (!fieldEnd) return false;
    *fieldEnd = '\0';
    if (!parseHexByte(cursor, frame.source)) return false;

    cursor = fieldEnd + 1;
    fieldEnd = strchr(cursor, ',');
    if (!fieldEnd) return false;
    *fieldEnd = '\0';
    if (strlen(cursor) == 0 || strlen(cursor) >= sizeof(frame.command)) return false;
    strcpy(frame.command, cursor);

    cursor = fieldEnd + 1;
    fieldEnd = strchr(cursor, ',');
    if (!fieldEnd) return false;
    *fieldEnd = '\0';
    char *sequenceEnd = nullptr;
    const unsigned long sequence = strtoul(cursor, &sequenceEnd, 10);
    if (sequenceEnd == cursor || *sequenceEnd != '\0' || sequence > 0xFFFFUL) return false;
    frame.sequence = static_cast<uint16_t>(sequence);

    cursor = fieldEnd + 1;
    if (strlen(cursor) >= sizeof(frame.payload)) return false;
    if (strchr(cursor, '!') || strchr(cursor, '\r') || strchr(cursor, '\n')) return false;
    strcpy(frame.payload, cursor);
    return true;
}

class FrameReceiver {
public:
    FrameReceiver() : length_(0), collecting_(false) {}

    bool poll(Stream &port, Frame &frame) {
        while (port.available() > 0) {
            const char value = static_cast<char>(port.read());
            if (value == '!') {
                length_ = 0;
                line_[length_++] = value;
                collecting_ = true;
                continue;
            }
            if (!collecting_) continue;

            if (value == '\n') {
                line_[length_] = '\0';
                collecting_ = false;
                const bool valid = parseFrame(line_, frame);
                length_ = 0;
                if (valid) return true;
                continue;
            }
            if (value == '\r') continue;

            if (length_ < sizeof(line_) - 1) {
                line_[length_++] = value;
            } else {
                length_ = 0;
                collecting_ = false;
            }
        }
        return false;
    }

private:
    char line_[MAX_FRAME + 1];
    size_t length_;
    bool collecting_;
};

}  // namespace RS485Protocol

#endif
