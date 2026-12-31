#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "Config.h"
#include "SolarPosition.h"
#include "Controller.h"
#include "MotorDriver.h"
#include "NodeManager.h"
#include "DataLogger.h"
#include <RS485Protocol.h>

HardwareSerial RS485Bus(2);
NodeManager nodeManager;
DataLogger dataLogger;
MotorDriver motorDriver;
TrackerController controller;

volatile int32_t azimuthEncoderCount = 0;
volatile int32_t elevationEncoderCount = 0;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

enum OperatingMode : uint8_t { MODE_STOPPED, MODE_AUTOMATIC, MODE_MANUAL };
OperatingMode operatingMode = MODE_STOPPED;
bool trackingEnabled = false;

float latitudeDeg = Config::DEFAULT_LATITUDE_DEG;
float longitudeDeg = Config::DEFAULT_LONGITUDE_DEG;
float timeZoneHours = Config::DEFAULT_TIME_ZONE_HOURS;
float manualAzimuthDeg = 0.0f;
float manualElevationDeg = 0.0f;

ControlReferences references = {};
ControlMeasurements measurements = {};
ControlTorques requestedTorques = {};

bool clockConfigured = false;
time_t clockBaseEpoch = 0;
uint32_t clockBaseMillis = 0;
bool sunAboveHorizon = false;
bool referenceInitialized = false;
float previousReferenceAzimuth = 0.0f;
float previousReferenceElevation = 0.0f;
float previousReferenceAzimuthRate = 0.0f;
float previousReferenceElevationRate = 0.0f;
uint32_t lastReferenceUpdate = 0;
uint32_t lastControlUpdate = 0;
uint32_t lastLogUpdate = 0;
float previousAzimuthPosition = 0.0f;
float previousElevationPosition = 0.0f;
char consoleBuffer[128];
size_t consoleLength = 0;

void IRAM_ATTR azimuthEncoderISR() {
    const int direction = digitalRead(Config::AZ_ENCODER_B_PIN) ? 1 : -1;
    portENTER_CRITICAL_ISR(&encoderMux);
    azimuthEncoderCount += direction * Config::AZ_ENCODER_DIRECTION;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR elevationEncoderISR() {
    const int direction = digitalRead(Config::EL_ENCODER_B_PIN) ? 1 : -1;
    portENTER_CRITICAL_ISR(&encoderMux);
    elevationEncoderCount += direction * Config::EL_ENCODER_DIRECTION;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void readEncoderCounts(int32_t &azimuthCount, int32_t &elevationCount) {
    portENTER_CRITICAL(&encoderMux);
    azimuthCount = azimuthEncoderCount;
    elevationCount = elevationEncoderCount;
    portEXIT_CRITICAL(&encoderMux);
}

float encoderCountToDegrees(int32_t count) {
    return (static_cast<float>(count) * 360.0f) / Config::ENCODER_COUNTS_PER_OUTPUT_REV;
}

float wrapDegrees(float value) {
    while (value > 180.0f) value -= 360.0f;
    while (value < -180.0f) value += 360.0f;
    return value;
}

const char *controllerName() {
    switch (controller.mode()) {
        case CONTROLLER_PID: return "PID";
        case CONTROLLER_GPI: return "GPI";
        default: return "PD";
    }
}

const char *operatingModeName() {
    switch (operatingMode) {
        case MODE_AUTOMATIC: return "AUTO";
        case MODE_MANUAL: return "MANUAL";
        default: return "STOPPED";
    }
}

bool getCurrentLocalTime(struct tm &value) {
    if (!clockConfigured) return false;
    const time_t currentEpoch = clockBaseEpoch
        + static_cast<time_t>((millis() - clockBaseMillis) / 1000UL);
    return gmtime_r(&currentEpoch, &value) != nullptr;
}

void formatTimestamp(char *buffer, size_t length) {
    struct tm current;
    if (getCurrentLocalTime(current)) {
        strftime(buffer, length, "%Y-%m-%d %H:%M:%S", &current);
    } else {
        snprintf(buffer, length, "UPTIME_%lu", static_cast<unsigned long>(millis()));
    }
}

bool configureClock(int year, int month, int day, int hour, int minute, int second) {
    if (year < 2020 || month < 1 || month > 12 || day < 1 || day > 31 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
        return false;
    }
    setenv("TZ", "UTC0", 1);
    tzset();
    struct tm value = {};
    value.tm_year = year - 1900;
    value.tm_mon = month - 1;
    value.tm_mday = day;
    value.tm_hour = hour;
    value.tm_min = minute;
    value.tm_sec = second;
    clockBaseEpoch = mktime(&value);
    clockBaseMillis = millis();
    clockConfigured = true;
    referenceInitialized = false;
    return true;
}

void updateSolarReference(uint32_t now) {
    if (operatingMode != MODE_AUTOMATIC || !clockConfigured) return;
    if (lastReferenceUpdate != 0 &&
        now - lastReferenceUpdate < Config::SUN_REFERENCE_PERIOD_MS) return;
    const uint32_t previousUpdate = lastReferenceUpdate;
    lastReferenceUpdate = now;

    struct tm currentTime;
    if (!getCurrentLocalTime(currentTime)) return;

    SolarAngles solar;
    if (!calculateSolarAngles(currentTime, latitudeDeg, longitudeDeg,
                              timeZoneHours, solar)) return;

    sunAboveHorizon = solar.elevationDeg > 0.0f;
    if (!sunAboveHorizon) return;

    const float azimuthDeg = solar.azimuthDeg + Config::AZ_REFERENCE_OFFSET_DEG;
    const float elevationDeg = constrain(solar.elevationDeg + Config::EL_REFERENCE_OFFSET_DEG,
                                         Config::EL_MIN_DEG, Config::EL_MAX_DEG);
    const float newAzimuth = radians(azimuthDeg);
    const float newElevation = radians(elevationDeg);

    if (referenceInitialized) {
        const float interval = (now - previousUpdate) / 1000.0f;
        if (interval > 0.0f) {
            const float azimuthRate = wrapDegrees(degrees(newAzimuth - previousReferenceAzimuth))
                                    * DEG_TO_RAD / interval;
            const float elevationRate = (newElevation - previousReferenceElevation) / interval;
            references.ddqAz = (azimuthRate - previousReferenceAzimuthRate) / interval;
            references.ddqEl = (elevationRate - previousReferenceElevationRate) / interval;
            references.dqAz = azimuthRate;
            references.dqEl = elevationRate;
            previousReferenceAzimuthRate = azimuthRate;
            previousReferenceElevationRate = elevationRate;
        }
    } else {
        references.dqAz = 0.0f;
        references.dqEl = 0.0f;
        references.ddqAz = 0.0f;
        references.ddqEl = 0.0f;
        referenceInitialized = true;
    }

    references.qAz = newAzimuth;
    references.qEl = newElevation;
    previousReferenceAzimuth = newAzimuth;
    previousReferenceElevation = newElevation;
}

void updateManualReferences() {
    references.qAz = radians(manualAzimuthDeg);
    references.qEl = radians(constrain(manualElevationDeg, Config::EL_MIN_DEG, Config::EL_MAX_DEG));
    references.dqAz = 0.0f;
    references.dqEl = 0.0f;
    references.ddqAz = 0.0f;
    references.ddqEl = 0.0f;
}

void updateTracking(uint32_t now) {
    if (now - lastControlUpdate < Config::CONTROL_PERIOD_MS) return;
    const float dt = (lastControlUpdate == 0)
        ? Config::CONTROL_PERIOD_MS / 1000.0f
        : (now - lastControlUpdate) / 1000.0f;
    lastControlUpdate = now;

    int32_t azimuthCount = 0;
    int32_t elevationCount = 0;
    readEncoderCounts(azimuthCount, elevationCount);

    const float azimuthDeg = encoderCountToDegrees(azimuthCount);
    const float elevationDeg = encoderCountToDegrees(elevationCount);
    measurements.qAz = radians(azimuthDeg);
    measurements.qEl = radians(elevationDeg);
    measurements.dqAz = wrapDegrees(azimuthDeg - previousAzimuthPosition) * DEG_TO_RAD / dt;
    measurements.dqEl = (elevationDeg - previousElevationPosition) * DEG_TO_RAD / dt;
    previousAzimuthPosition = azimuthDeg;
    previousElevationPosition = elevationDeg;

    if (operatingMode == MODE_MANUAL) updateManualReferences();
    if (operatingMode == MODE_AUTOMATIC) updateSolarReference(now);

    if (!trackingEnabled || operatingMode == MODE_STOPPED ||
        (operatingMode == MODE_AUTOMATIC && (!clockConfigured || !sunAboveHorizon))) {
        motorDriver.stop();
        return;
    }

    requestedTorques = controller.update(measurements, references, dt);
    motorDriver.drive(requestedTorques.azimuthNm, requestedTorques.elevationNm,
                      azimuthDeg, elevationDeg);
}

void printStatus() {
    int32_t azCount = 0;
    int32_t elCount = 0;
    readEncoderCounts(azCount, elCount);
    Serial.printf("MODE=%s TRACK=%s CTRL=%s TIME=%s SD=%s ENV=%s SOLAR=%s EXT=%s\n",
                  operatingModeName(), trackingEnabled ? "ON" : "OFF", controllerName(),
                  clockConfigured ? "SET" : "UNSET",
                  dataLogger.ready() ? "READY" : "ERROR",
                  nodeManager.environmental().online ? "ONLINE" : "OFFLINE",
                  nodeManager.solar().online ? "ONLINE" : "OFFLINE",
                  nodeManager.extension().online ? "ONLINE" : "OFFLINE");
    Serial.printf("AZ=%.3f deg EL=%.3f deg TORQUE_AZ=%.3f Nm TORQUE_EL=%.3f Nm\n",
                  encoderCountToDegrees(azCount), encoderCountToDegrees(elCount),
                  requestedTorques.azimuthNm, requestedTorques.elevationNm);
}

void printHelp() {
    Serial.println("TIME,YYYY,MM,DD,hh,mm,ss");
    Serial.println("SITE,latitude_deg,longitude_deg,timezone_hours");
    Serial.println("CTRL,PD|PID|GPI");
    Serial.println("MODE,AUTO|MANUAL|STOP");
    Serial.println("REF,AZ|EL,angle_deg");
    Serial.println("TRACK,START|STOP");
    Serial.println("ZERO,AZ|EL");
    Serial.println("POLL");
    Serial.println("STATUS");
}

void processConsoleCommand(char *line) {
    char *save = nullptr;
    char *command = strtok_r(line, ",", &save);
    if (!command) return;

    if (strcmp(command, "TIME") == 0) {
        int year, month, day, hour, minute, second;
        if (sscanf(save ? save : "", "%d,%d,%d,%d,%d,%d",
                   &year, &month, &day, &hour, &minute, &second) == 6 &&
            configureClock(year, month, day, hour, minute, second)) {
            Serial.println("TIME,OK");
        } else Serial.println("TIME,ERROR");
        return;
    }

    if (strcmp(command, "SITE") == 0) {
        char *lat = strtok_r(nullptr, ",", &save);
        char *lon = strtok_r(nullptr, ",", &save);
        char *zone = strtok_r(nullptr, ",", &save);
        if (lat && lon && zone) {
            latitudeDeg = atof(lat);
            longitudeDeg = atof(lon);
            timeZoneHours = atof(zone);
            referenceInitialized = false;
            Serial.println("SITE,OK");
        } else Serial.println("SITE,ERROR");
        return;
    }

    if (strcmp(command, "CTRL") == 0) {
        char *value = strtok_r(nullptr, ",", &save);
        if (!value) return;
        if (strcmp(value, "PD") == 0) controller.setMode(CONTROLLER_PD);
        else if (strcmp(value, "PID") == 0) controller.setMode(CONTROLLER_PID);
        else if (strcmp(value, "GPI") == 0) controller.setMode(CONTROLLER_GPI);
        else { Serial.println("CTRL,ERROR"); return; }
        Serial.printf("CTRL,%s\n", controllerName());
        return;
    }

    if (strcmp(command, "MODE") == 0) {
        char *value = strtok_r(nullptr, ",", &save);
        if (!value) return;
        if (strcmp(value, "AUTO") == 0) {
            motorDriver.stop();
            operatingMode = MODE_AUTOMATIC;
            trackingEnabled = false;
            referenceInitialized = false;
            sunAboveHorizon = false;
            lastReferenceUpdate = 0;
        } else if (strcmp(value, "MANUAL") == 0) {
            motorDriver.stop();
            operatingMode = MODE_MANUAL;
            trackingEnabled = false;
            controller.reset();
        } else if (strcmp(value, "STOP") == 0) {
            operatingMode = MODE_STOPPED;
            trackingEnabled = false;
            motorDriver.stop();
        }
        Serial.printf("MODE,%s\n", operatingModeName());
        return;
    }

    if (strcmp(command, "REF") == 0) {
        char *axis = strtok_r(nullptr, ",", &save);
        char *value = strtok_r(nullptr, ",", &save);
        if (!axis || !value) return;
        const float angle = atof(value);
        if (strcmp(axis, "AZ") == 0) manualAzimuthDeg = constrain(angle, Config::AZ_MIN_DEG, Config::AZ_MAX_DEG);
        else if (strcmp(axis, "EL") == 0) manualElevationDeg = constrain(angle, Config::EL_MIN_DEG, Config::EL_MAX_DEG);
        else { Serial.println("REF,ERROR"); return; }
        updateManualReferences();
        Serial.println("REF,OK");
        return;
    }

    if (strcmp(command, "TRACK") == 0) {
        char *value = strtok_r(nullptr, ",", &save);
        if (!value) return;
        if (strcmp(value, "START") == 0) {
            if (operatingMode == MODE_STOPPED) operatingMode = MODE_AUTOMATIC;
            if (operatingMode == MODE_AUTOMATIC && !clockConfigured) {
                Serial.println("TRACK,ERROR,TIME_REQUIRED");
                operatingMode = MODE_STOPPED;
                return;
            }
            if (!motorDriver.configured()) {
                Serial.println("TRACK,ERROR,MOTOR_TORQUE_CALIBRATION_REQUIRED");
                operatingMode = MODE_STOPPED;
                trackingEnabled = false;
                return;
            }
            trackingEnabled = true;
            controller.reset();
            referenceInitialized = false;
            sunAboveHorizon = true;
            lastReferenceUpdate = 0;
            Serial.println("TRACK,STARTED");
        } else if (strcmp(value, "STOP") == 0) {
            trackingEnabled = false;
            motorDriver.stop();
            Serial.println("TRACK,STOPPED");
        }
        return;
    }

    if (strcmp(command, "ZERO") == 0) {
        char *axis = strtok_r(nullptr, ",", &save);
        if (!axis) return;
        portENTER_CRITICAL(&encoderMux);
        if (strcmp(axis, "AZ") == 0) azimuthEncoderCount = 0;
        else if (strcmp(axis, "EL") == 0) elevationEncoderCount = 0;
        portEXIT_CRITICAL(&encoderMux);
        controller.reset();
        Serial.println("ZERO,OK");
        return;
    }

    if (strcmp(command, "POLL") == 0) {
        nodeManager.requestImmediateSamples();
        Serial.println("POLL,QUEUED");
        return;
    }

    if (strcmp(command, "STATUS") == 0) {
        printStatus();
        return;
    }

    if (strcmp(command, "HELP") == 0) {
        printHelp();
        return;
    }

    Serial.println("COMMAND,UNKNOWN");
}

void serviceConsole() {
    while (Serial.available() > 0) {
        const char value = static_cast<char>(Serial.read());
        if (value == '\r') continue;
        if (value == '\n') {
            consoleBuffer[consoleLength] = '\0';
            processConsoleCommand(consoleBuffer);
            consoleLength = 0;
        } else if (consoleLength < sizeof(consoleBuffer) - 1) {
            consoleBuffer[consoleLength++] = value;
        } else {
            consoleLength = 0;
        }
    }
}

void serviceNodeFrameLogger(uint32_t now) {
    uint8_t nodeId = 0;
    char payload[RS485Protocol::MAX_PAYLOAD];
    if (nodeManager.consumeNewFrame(nodeId, payload, sizeof(payload))) {
        char timestamp[32];
        formatTimestamp(timestamp, sizeof(timestamp));
        dataLogger.appendNodeFrame(timestamp, now, nodeId, payload);
    }
}

void serviceLogger(uint32_t now) {
    if (now - lastLogUpdate < Config::LOG_PERIOD_MS) return;
    lastLogUpdate = now;
    char timestamp[32];
    formatTimestamp(timestamp, sizeof(timestamp));
    int32_t azCount = 0;
    int32_t elCount = 0;
    readEncoderCounts(azCount, elCount);
    dataLogger.append(timestamp, now, operatingModeName(), controllerName(),
                      degrees(references.qAz), encoderCountToDegrees(azCount),
                      degrees(references.qEl), encoderCountToDegrees(elCount),
                      nodeManager);
}

void setup() {
    Serial.begin(115200);
    pinMode(Config::RS485_DE_RE_PIN, OUTPUT);
    digitalWrite(Config::RS485_DE_RE_PIN, LOW);
    RS485Bus.begin(Config::RS485_BAUD, SERIAL_8N1,
                   Config::RS485_RX_PIN, Config::RS485_TX_PIN);

    pinMode(Config::AZ_ENCODER_A_PIN, INPUT);
    pinMode(Config::AZ_ENCODER_B_PIN, INPUT);
    pinMode(Config::EL_ENCODER_A_PIN, INPUT);
    pinMode(Config::EL_ENCODER_B_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(Config::AZ_ENCODER_A_PIN),
                    azimuthEncoderISR, RISING);
    attachInterrupt(digitalPinToInterrupt(Config::EL_ENCODER_A_PIN),
                    elevationEncoderISR, RISING);

    motorDriver.begin();
    SPI.begin(18, 19, 23, Config::SD_CS_PIN);
    const bool storageReady = dataLogger.begin();
    nodeManager.begin(RS485Bus);

    Serial.println("Solar Tracker Open Architecture - Central Node");
    Serial.printf("SD=%s RS485=%lu baud\n", storageReady ? "READY" : "ERROR",
                  static_cast<unsigned long>(Config::RS485_BAUD));
    Serial.println("Use HELP to list commands.");
    Serial.println(motorDriver.configured()
        ? "Motor torque mapping configured."
        : "Motor outputs are disabled until torque-to-PWM calibration values are configured.");
}

void loop() {
    const uint32_t now = millis();
    serviceConsole();
    nodeManager.service(now);
    serviceNodeFrameLogger(now);
    updateTracking(now);
    serviceLogger(now);
}
