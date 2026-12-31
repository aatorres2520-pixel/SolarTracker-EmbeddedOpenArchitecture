#ifndef TRACKER_MOTOR_DRIVER_H
#define TRACKER_MOTOR_DRIVER_H

#include <Arduino.h>
#include "Config.h"

class MotorDriver {
public:
    void begin() {
        pinMode(Config::AZ_IN1_PIN, OUTPUT);
        pinMode(Config::AZ_IN2_PIN, OUTPUT);
        pinMode(Config::EL_IN1_PIN, OUTPUT);
        pinMode(Config::EL_IN2_PIN, OUTPUT);
        if (Config::AZ_MIN_LIMIT_PIN >= 0) pinMode(Config::AZ_MIN_LIMIT_PIN, INPUT_PULLUP);
        if (Config::AZ_MAX_LIMIT_PIN >= 0) pinMode(Config::AZ_MAX_LIMIT_PIN, INPUT_PULLUP);
        if (Config::EL_MIN_LIMIT_PIN >= 0) pinMode(Config::EL_MIN_LIMIT_PIN, INPUT_PULLUP);
        if (Config::EL_MAX_LIMIT_PIN >= 0) pinMode(Config::EL_MAX_LIMIT_PIN, INPUT_PULLUP);
        ledcSetup(AZ_PWM_CHANNEL, Config::PWM_FREQUENCY_HZ, Config::PWM_RESOLUTION_BITS);
        ledcSetup(EL_PWM_CHANNEL, Config::PWM_FREQUENCY_HZ, Config::PWM_RESOLUTION_BITS);
        ledcAttachPin(Config::AZ_ENABLE_PIN, AZ_PWM_CHANNEL);
        ledcAttachPin(Config::EL_ENABLE_PIN, EL_PWM_CHANNEL);
        stop();
    }

    bool configured() const {
        return Config::MOTOR_TORQUE_AT_FULL_PWM_AZ_NM > 0.0f
            && Config::MOTOR_TORQUE_AT_FULL_PWM_EL_NM > 0.0f
            && Config::HARDWARE_TORQUE_LIMIT_AZ_NM > 0.0f
            && Config::HARDWARE_TORQUE_LIMIT_EL_NM > 0.0f;
    }

    void drive(float azimuthTorqueNm, float elevationTorqueNm,
               float azimuthDeg, float elevationDeg) {
        if (!configured()) {
            stop();
            return;
        }
        driveAxis(azimuthTorqueNm, azimuthDeg, Config::AZ_MIN_DEG,
                  Config::AZ_MAX_DEG, Config::MOTOR_TORQUE_AT_FULL_PWM_AZ_NM,
                  Config::HARDWARE_TORQUE_LIMIT_AZ_NM, Config::AZ_MIN_LIMIT_PIN,
                  Config::AZ_MAX_LIMIT_PIN, Config::AZ_IN1_PIN,
                  Config::AZ_IN2_PIN, AZ_PWM_CHANNEL, Config::AZ_MOTOR_DIRECTION);
        driveAxis(elevationTorqueNm, elevationDeg, Config::EL_MIN_DEG,
                  Config::EL_MAX_DEG, Config::MOTOR_TORQUE_AT_FULL_PWM_EL_NM,
                  Config::HARDWARE_TORQUE_LIMIT_EL_NM, Config::EL_MIN_LIMIT_PIN,
                  Config::EL_MAX_LIMIT_PIN, Config::EL_IN1_PIN,
                  Config::EL_IN2_PIN, EL_PWM_CHANNEL, Config::EL_MOTOR_DIRECTION);
    }

    void stop() {
        digitalWrite(Config::AZ_IN1_PIN, LOW);
        digitalWrite(Config::AZ_IN2_PIN, LOW);
        digitalWrite(Config::EL_IN1_PIN, LOW);
        digitalWrite(Config::EL_IN2_PIN, LOW);
        ledcWrite(AZ_PWM_CHANNEL, 0);
        ledcWrite(EL_PWM_CHANNEL, 0);
    }

private:
    static constexpr uint8_t AZ_PWM_CHANNEL = 0;
    static constexpr uint8_t EL_PWM_CHANNEL = 1;

    bool limitActive(int pin) const {
        if (pin < 0) return false;
        const int level = digitalRead(pin);
        return Config::LIMIT_SWITCH_ACTIVE_HIGH ? (level == HIGH) : (level == LOW);
    }

    void driveAxis(float torqueNm, float positionDeg, float minimumDeg,
                   float maximumDeg, float torqueAtFullPwm,
                   float torqueLimit, int minimumSwitch, int maximumSwitch,
                   int in1, int in2, uint8_t channel, int motorDirection) {
        if (fabsf(torqueNm) < 0.0001f) {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            ledcWrite(channel, 0);
            return;
        }

        const bool positiveDirection = torqueNm > 0.0f;
        const bool softwareLimit = positiveDirection ? positionDeg >= maximumDeg
                                                     : positionDeg <= minimumDeg;
        const bool hardwareLimit = Config::USE_HARDWARE_LIMIT_SWITCHES
            && (positiveDirection ? limitActive(maximumSwitch) : limitActive(minimumSwitch));
        if (softwareLimit || hardwareLimit) {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            ledcWrite(channel, 0);
            return;
        }

        const float boundedTorque = constrain(torqueNm, -torqueLimit, torqueLimit);
        const uint32_t pwm = static_cast<uint32_t>(constrain(
            fabsf(boundedTorque) / torqueAtFullPwm * Config::PWM_MAX,
            0.0f, static_cast<float>(Config::PWM_MAX)));
        const bool electricalForward = positiveDirection == (motorDirection > 0);
        digitalWrite(in1, electricalForward ? HIGH : LOW);
        digitalWrite(in2, electricalForward ? LOW : HIGH);
        ledcWrite(channel, pwm);
    }
};

#endif
