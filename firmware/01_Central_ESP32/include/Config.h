#ifndef CENTRAL_CONFIG_H
#define CENTRAL_CONFIG_H

#include <Arduino.h>

namespace Config {
constexpr uint8_t MASTER_NODE_ID = 0;
constexpr uint8_t ENVIRONMENTAL_NODE_ID = 1;
constexpr uint8_t SOLAR_NODE_ID = 2;
constexpr uint8_t EXTENSION_NODE_ID = 3;
constexpr bool ENABLE_EXTENSION_NODE = false;

constexpr uint32_t RS485_BAUD = 9600;
constexpr int RS485_RX_PIN = 16;
constexpr int RS485_TX_PIN = 17;
constexpr int RS485_DE_RE_PIN = 21;

constexpr int SD_CS_PIN = 22;

constexpr int AZ_ENCODER_A_PIN = 34;
constexpr int AZ_ENCODER_B_PIN = 35;
constexpr int EL_ENCODER_A_PIN = 36;
constexpr int EL_ENCODER_B_PIN = 39;

constexpr int AZ_IN1_PIN = 25;
constexpr int AZ_IN2_PIN = 26;
constexpr int AZ_ENABLE_PIN = 27;
constexpr int EL_IN1_PIN = 13;
constexpr int EL_IN2_PIN = 14;
constexpr int EL_ENABLE_PIN = 4;

constexpr int AZ_MIN_LIMIT_PIN = 32;
constexpr int AZ_MAX_LIMIT_PIN = -1;
constexpr int EL_MIN_LIMIT_PIN = 33;
constexpr int EL_MAX_LIMIT_PIN = -1;
constexpr bool USE_HARDWARE_LIMIT_SWITCHES = true;
constexpr bool LIMIT_SWITCH_ACTIVE_HIGH = true;

constexpr float ENCODER_PPR = 1024.0f;
constexpr float ENCODER_EDGE_FACTOR = 1.0f;
constexpr float GEAR_RATIO = 65.0f;
constexpr bool ENCODER_MOUNTED_BEFORE_GEARBOX = true;
constexpr float ENCODER_COUNTS_PER_OUTPUT_REV =
    ENCODER_PPR * ENCODER_EDGE_FACTOR * (ENCODER_MOUNTED_BEFORE_GEARBOX ? GEAR_RATIO : 1.0f);
constexpr int AZ_ENCODER_DIRECTION = 1;
constexpr int EL_ENCODER_DIRECTION = 1;
constexpr int AZ_MOTOR_DIRECTION = 1;
constexpr int EL_MOTOR_DIRECTION = 1;

constexpr float AZ_MIN_DEG = 0.0f;
constexpr float AZ_MAX_DEG = 360.0f;
constexpr float EL_MIN_DEG = 0.0f;
constexpr float EL_MAX_DEG = 90.0f;
constexpr float AZ_REFERENCE_OFFSET_DEG = 0.0f;
constexpr float EL_REFERENCE_OFFSET_DEG = 0.0f;

constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t SUN_REFERENCE_PERIOD_MS = 60000;
constexpr uint32_t ENVIRONMENTAL_SAMPLE_PERIOD_MS = 30000;
constexpr uint32_t SOLAR_SAMPLE_PERIOD_MS = 30000;
constexpr uint32_t EXTENSION_SAMPLE_PERIOD_MS = 30000;
constexpr uint32_t LOG_PERIOD_MS = 30000;
constexpr uint32_t NODE_RESPONSE_TIMEOUT_MS = 2500;

constexpr float DEFAULT_LATITUDE_DEG = 19.43f;
constexpr float DEFAULT_LONGITUDE_DEG = -99.13f;
constexpr float DEFAULT_TIME_ZONE_HOURS = -6.0f;

constexpr float MOTOR_TORQUE_AT_FULL_PWM_AZ_NM = 0.0f;
constexpr float MOTOR_TORQUE_AT_FULL_PWM_EL_NM = 0.0f;
constexpr float HARDWARE_TORQUE_LIMIT_AZ_NM = 0.0f;
constexpr float HARDWARE_TORQUE_LIMIT_EL_NM = 0.0f;
constexpr uint8_t PWM_MAX = 255;
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

constexpr const char *LOG_FILE = "/solar_tracker.csv";
}

#endif
