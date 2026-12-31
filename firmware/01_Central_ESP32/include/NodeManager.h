#ifndef NODE_MANAGER_H
#define NODE_MANAGER_H

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "Config.h"
#include <RS485Protocol.h>

struct EnvironmentalSnapshot {
    bool available = false;
    bool online = false;
    uint16_t validityMask = 0;
    int32_t values[13] = {-32768, -32768, -1, -1, -1, -32768,
                          -32768, -32768, -32768, -32768,
                          -32768, -32768, -32768};
    uint32_t lastUpdateMs = 0;
};

struct SolarSnapshot {
    bool available = false;
    bool online = false;
    uint16_t validityMask = 0;
    int32_t irradianceRaw = -1;
    int32_t illuminanceRaw = -1;
    int32_t windRaw = -1;
    uint32_t lastUpdateMs = 0;
};

struct ExtensionSnapshot {
    bool online = false;
    char payload[RS485Protocol::MAX_PAYLOAD] = "";
    uint32_t lastUpdateMs = 0;
};

class NodeManager {
public:
    static const uint8_t MAX_NODES = 8;

    void begin(HardwareSerial &bus) {
        bus_ = &bus;
        receiver_ = RS485Protocol::FrameReceiver();
        nodeCount_ = 0;
        waiting_ = false;
        sequence_ = 0;
        registerNode(Config::ENVIRONMENTAL_NODE_ID,
                     Config::ENVIRONMENTAL_SAMPLE_PERIOD_MS, true);
        registerNode(Config::SOLAR_NODE_ID,
                     Config::SOLAR_SAMPLE_PERIOD_MS, true);
        registerNode(Config::EXTENSION_NODE_ID,
                     Config::EXTENSION_SAMPLE_PERIOD_MS,
                     Config::ENABLE_EXTENSION_NODE);
    }

    bool registerNode(uint8_t id, uint32_t samplePeriodMs, bool enabled) {
        if (nodeCount_ >= MAX_NODES || id == Config::MASTER_NODE_ID ||
            id == RS485Protocol::BROADCAST_ID || samplePeriodMs == 0) return false;
        if (findNodeIndex(id) >= 0) return false;
        NodeRuntime &node = nodes_[nodeCount_++];
        node.id = id;
        node.enabled = enabled;
        node.periodMs = samplePeriodMs;
        node.nextPoll = 0;
        node.online = false;
        node.lastPayload[0] = '\0';
        return true;
    }

    void service(uint32_t now) {
        if (!bus_) return;

        if (nodeCount_ == 0) return;

        if (waiting_) {
            RS485Protocol::Frame response;
            if (receiver_.poll(*bus_, response)) {
                NodeRuntime &active = nodes_[activeNode_];
                if (response.destination == Config::MASTER_NODE_ID &&
                    response.source == active.id &&
                    response.sequence == activeSequence_ &&
                    strcmp(response.command, "DATA") == 0) {
                    acceptData(response, now, active);
                    active.online = true;
                    active.nextPoll = now + active.periodMs;
                    waiting_ = false;
                    return;
                }
            }
            if (static_cast<int32_t>(now - responseDeadline_) >= 0) {
                nodes_[activeNode_].online = false;
                if (nodes_[activeNode_].id == Config::ENVIRONMENTAL_NODE_ID) environmental_.online = false;
                if (nodes_[activeNode_].id == Config::SOLAR_NODE_ID) solar_.online = false;
                if (nodes_[activeNode_].id == Config::EXTENSION_NODE_ID) extension_.online = false;
                nodes_[activeNode_].nextPoll = now + nodes_[activeNode_].periodMs;
                waiting_ = false;
            }
            return;
        }

        for (uint8_t offset = 0; offset < nodeCount_; ++offset) {
            const uint8_t index = (nextNode_ + offset) % nodeCount_;
            NodeRuntime &node = nodes_[index];
            if (node.enabled && static_cast<int32_t>(now - node.nextPoll) >= 0) {
                activeNode_ = index;
                activeSequence_ = ++sequence_;
                node.nextPoll = now + node.periodMs;
                digitalWrite(Config::RS485_DE_RE_PIN, HIGH);
                delayMicroseconds(200);
                RS485Protocol::sendFrame(*bus_, node.id, Config::MASTER_NODE_ID,
                                         "SAMPLE", activeSequence_);
                bus_->flush();
                delayMicroseconds(200);
                digitalWrite(Config::RS485_DE_RE_PIN, LOW);
                responseDeadline_ = now + Config::NODE_RESPONSE_TIMEOUT_MS;
                waiting_ = true;
                nextNode_ = (index + 1) % nodeCount_;
                return;
            }
        }
    }

    void requestImmediateSamples() {
        for (uint8_t index = 0; index < nodeCount_; ++index) {
            if (nodes_[index].enabled) nodes_[index].nextPoll = 0;
        }
    }

    bool consumeNewFrame(uint8_t &nodeId, char *payload, size_t capacity) {
        if (!newFrameAvailable_ || !payload || capacity == 0) return false;
        nodeId = lastFrameNodeId_;
        strncpy(payload, lastFramePayload_, capacity - 1);
        payload[capacity - 1] = '\0';
        newFrameAvailable_ = false;
        return true;
    }

    bool nodeOnline(uint8_t id) const {
        const int8_t index = findNodeIndex(id);
        return index >= 0 && nodes_[index].online;
    }

    const EnvironmentalSnapshot &environmental() const { return environmental_; }
    const SolarSnapshot &solar() const { return solar_; }
    const ExtensionSnapshot &extension() const { return extension_; }

private:
    struct NodeRuntime {
        uint8_t id = 0;
        bool enabled = false;
        uint32_t periodMs = 0;
        uint32_t nextPoll = 0;
        bool online = false;
        char lastPayload[RS485Protocol::MAX_PAYLOAD] = "";
    };

    int8_t findNodeIndex(uint8_t id) const {
        for (uint8_t i = 0; i < nodeCount_; ++i) {
            if (nodes_[i].id == id) return static_cast<int8_t>(i);
        }
        return -1;
    }

    static uint8_t parseIntegerFields(char *payload, int32_t *values, uint8_t capacity) {
        uint8_t count = 0;
        char *save = nullptr;
        for (char *token = strtok_r(payload, ",", &save);
             token;
             token = strtok_r(nullptr, ",", &save)) {
            if (count >= capacity) return static_cast<uint8_t>(capacity + 1);
            char *end = nullptr;
            const long value = strtol(token, &end, 10);
            if (end == token || *end != '\0') return 0;
            values[count++] = value;
        }
        return count;
    }

    void acceptData(const RS485Protocol::Frame &frame, uint32_t now,
                    NodeRuntime &node) {
        strncpy(node.lastPayload, frame.payload, sizeof(node.lastPayload) - 1);
        node.lastPayload[sizeof(node.lastPayload) - 1] = '\0';
        lastFrameNodeId_ = frame.source;
        strncpy(lastFramePayload_, frame.payload, sizeof(lastFramePayload_) - 1);
        lastFramePayload_[sizeof(lastFramePayload_) - 1] = '\0';
        newFrameAvailable_ = true;

        char payload[RS485Protocol::MAX_PAYLOAD];
        strncpy(payload, frame.payload, sizeof(payload) - 1);
        payload[sizeof(payload) - 1] = '\0';

        if (frame.source == Config::ENVIRONMENTAL_NODE_ID) {
            int32_t values[14] = {};
            if (parseIntegerFields(payload, values, 14) == 14) {
                environmental_.validityMask = static_cast<uint16_t>(values[0]);
                for (uint8_t i = 0; i < 13; ++i) environmental_.values[i] = values[i + 1];
                environmental_.available = true;
                environmental_.online = true;
                environmental_.lastUpdateMs = now;
            }
        } else if (frame.source == Config::SOLAR_NODE_ID) {
            int32_t values[4] = {};
            if (parseIntegerFields(payload, values, 4) == 4) {
                solar_.validityMask = static_cast<uint16_t>(values[0]);
                solar_.irradianceRaw = values[1];
                solar_.illuminanceRaw = values[2];
                solar_.windRaw = values[3];
                solar_.available = true;
                solar_.online = true;
                solar_.lastUpdateMs = now;
            }
        } else if (frame.source == Config::EXTENSION_NODE_ID) {
            extension_.online = true;
            strncpy(extension_.payload, frame.payload, sizeof(extension_.payload) - 1);
            extension_.payload[sizeof(extension_.payload) - 1] = '\0';
            extension_.lastUpdateMs = now;
        }
    }

    HardwareSerial *bus_ = nullptr;
    RS485Protocol::FrameReceiver receiver_;
    NodeRuntime nodes_[MAX_NODES];
    uint8_t nodeCount_ = 0;
    EnvironmentalSnapshot environmental_;
    SolarSnapshot solar_;
    ExtensionSnapshot extension_;
    uint8_t activeNode_ = 0;
    uint8_t nextNode_ = 0;
    uint16_t sequence_ = 0;
    uint16_t activeSequence_ = 0;
    uint32_t responseDeadline_ = 0;
    bool waiting_ = false;
    bool newFrameAvailable_ = false;
    uint8_t lastFrameNodeId_ = 0;
    char lastFramePayload_[RS485Protocol::MAX_PAYLOAD] = "";
};

#endif
