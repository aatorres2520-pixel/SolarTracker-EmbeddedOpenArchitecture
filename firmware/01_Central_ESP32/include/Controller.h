#ifndef TRACKER_CONTROLLER_H
#define TRACKER_CONTROLLER_H

#include <Arduino.h>
#include <math.h>

enum ControllerMode : uint8_t {
    CONTROLLER_PD = 0,
    CONTROLLER_PID = 1,
    CONTROLLER_GPI = 2
};

struct ControllerState {
    float integralAz = 0.0f;
    float integralEl = 0.0f;
    float gpiIntegralAz = 0.0f;
    float gpiIntegralEl = 0.0f;
    float gpiDoubleAz = 0.0f;
    float gpiDoubleEl = 0.0f;
};

struct TrackerModel {
    float mass = 6.7941f;
    float centerOfMassLength = 0.18f;
    float gravity = 9.81f;
    float inertiaY1 = 0.3492f;
    float inertiaX2 = 0.1371f;
    float inertiaY2 = 0.2064f;
    float inertia2Z = 0.1017f;
    float effectiveMotorInertia = 0.45f;
    float effectiveMotorDamping = 0.78f;
    float gearRatio = 65.0f;
    float integratorLimit = 2.0f;
    float gpiTorqueLimit = 150.0f;
};

struct AxisControlGains {
    float kp;
    float kd;
    float ki;
    float k3;
    float k2;
    float k1;
    float k0;
};

struct ControlReferences {
    float qAz;
    float qEl;
    float dqAz;
    float dqEl;
    float ddqAz;
    float ddqEl;
};

struct ControlMeasurements {
    float qAz;
    float qEl;
    float dqAz;
    float dqEl;
};

struct ControlTorques {
    float azimuthNm;
    float elevationNm;
};

class TrackerController {
public:
    TrackerController() {
        model_ = TrackerModel();
        pdAz_ = {816.2449f, 3.11413f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        pdEl_ = {144.0f, 3.384f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        pidAz_ = {268.96f, 8.036f, 1.102736f, 0.0f, 0.0f, 0.0f, 0.0f};
        pidEl_ = {72.25f, 2.397f, 0.15353125f, 0.0f, 0.0f, 0.0f, 0.0f};
        gpiAz_ = {0.0f, 0.0f, 0.0f, 129.46f, 137.37f, 1.24f, 0.00143f};
        gpiEl_ = {0.0f, 0.0f, 0.0f, 117.67f, 247.46f, 1.79f, 0.025f};
        mode_ = CONTROLLER_PD;
    }

    void setMode(ControllerMode mode) {
        mode_ = mode;
        reset();
    }

    ControllerMode mode() const { return mode_; }

    void reset() { state_ = ControllerState(); }

    ControlTorques update(const ControlMeasurements &measured,
                          const ControlReferences &reference,
                          float dt) {
        if (dt <= 0.0f) return {0.0f, 0.0f};

        const float errorAz = wrapRadians(measured.qAz - reference.qAz);
        const float errorEl = measured.qEl - reference.qEl;
        const float derivativeAz = measured.dqAz - reference.dqAz;
        const float derivativeEl = measured.dqEl - reference.dqEl;

        const float c2 = cosf(measured.qEl);
        const float s2 = sinf(measured.qEl);
        const float term1 = model_.mass * model_.centerOfMassLength
                          * model_.centerOfMassLength;
        const float d11 = term1 * c2 * c2 + model_.inertiaY1
                        + model_.inertiaX2 * s2 * s2 + model_.inertiaY2 * c2 * c2;
        const float d22 = term1 + model_.inertia2Z;
        const float beta = (model_.inertiaX2 - model_.inertiaY2 - term1) * c2 * s2;

        const float velocityAz = (mode_ == CONTROLLER_GPI) ? measured.dqAz : reference.dqAz;
        const float velocityEl = (mode_ == CONTROLLER_GPI) ? measured.dqEl : reference.dqEl;
        const float coriolisAz = 2.0f * beta * velocityAz * velocityEl;
        const float coriolisEl = -beta * velocityAz * velocityAz;
        const float gravityEl = model_.mass * model_.gravity
                              * model_.centerOfMassLength * c2;
        const float feedforwardAz = d11 * reference.ddqAz + coriolisAz;
        const float feedforwardEl = d22 * reference.ddqEl + coriolisEl + gravityEl;

        const float gearSquared = model_.gearRatio * model_.gearRatio;
        const float effectiveJAz = model_.effectiveMotorInertia + model_.inertiaY1 / gearSquared;
        const float effectiveJEl = model_.effectiveMotorInertia + model_.inertia2Z / gearSquared;
        const float effectiveBAz = model_.effectiveMotorDamping + 0.25f / gearSquared;
        const float effectiveBEl = model_.effectiveMotorDamping + 0.20f / gearSquared;

        float torqueAz = 0.0f;
        float torqueEl = 0.0f;

        if (mode_ == CONTROLLER_PD) {
            torqueAz = feedforwardAz - effectiveJAz
                     * (pdAz_.kd * derivativeAz + pdAz_.kp * errorAz)
                     + effectiveBAz * measured.dqAz;
            torqueEl = feedforwardEl - effectiveJEl
                     * (pdEl_.kd * derivativeEl + pdEl_.kp * errorEl)
                     + effectiveBEl * measured.dqEl;
        } else if (mode_ == CONTROLLER_PID) {
            state_.integralAz = integrateWithAntiWindup(state_.integralAz, errorAz, dt,
                                                         model_.integratorLimit);
            state_.integralEl = integrateWithAntiWindup(state_.integralEl, errorEl, dt,
                                                         model_.integratorLimit);
            torqueAz = feedforwardAz - effectiveJAz
                     * (pidAz_.kd * derivativeAz + pidAz_.kp * errorAz
                        + pidAz_.ki * state_.integralAz)
                     + effectiveBAz * measured.dqAz;
            torqueEl = feedforwardEl - effectiveJEl
                     * (pidEl_.kd * derivativeEl + pidEl_.kp * errorEl
                        + pidEl_.ki * state_.integralEl)
                     + effectiveBEl * measured.dqEl;
        } else {
            state_.gpiIntegralAz = integrateWithAntiWindup(state_.gpiIntegralAz, errorAz,
                                                            dt, model_.integratorLimit);
            state_.gpiIntegralEl = integrateWithAntiWindup(state_.gpiIntegralEl, errorEl,
                                                            dt, model_.integratorLimit);
            state_.gpiDoubleAz = integrateWithAntiWindup(state_.gpiDoubleAz,
                                                         state_.gpiIntegralAz,
                                                         dt, model_.integratorLimit);
            state_.gpiDoubleEl = integrateWithAntiWindup(state_.gpiDoubleEl,
                                                         state_.gpiIntegralEl,
                                                         dt, model_.integratorLimit);

            const float gpiAz = gpiAz_.k3 * derivativeAz + gpiAz_.k2 * errorAz
                              + gpiAz_.k1 * state_.gpiIntegralAz
                              + gpiAz_.k0 * state_.gpiDoubleAz;
            const float gpiEl = gpiEl_.k3 * derivativeEl + gpiEl_.k2 * errorEl
                              + gpiEl_.k1 * state_.gpiIntegralEl
                              + gpiEl_.k0 * state_.gpiDoubleEl;
            torqueAz = feedforwardAz - 0.7f * effectiveJAz * gpiAz;
            torqueEl = feedforwardEl - 0.7f * effectiveJEl * gpiEl;
            torqueAz = constrain(torqueAz, -model_.gpiTorqueLimit, model_.gpiTorqueLimit);
            torqueEl = constrain(torqueEl, -model_.gpiTorqueLimit, model_.gpiTorqueLimit);
        }

        return {torqueAz, torqueEl};
    }

private:
    static float integrateWithAntiWindup(float state, float input,
                                         float dt, float limit) {
        if ((state >= limit && input > 0.0f) ||
            (state <= -limit && input < 0.0f)) return state;
        return constrain(state + input * dt, -limit, limit);
    }

    static float wrapRadians(float value) {
        while (value > PI) value -= 2.0f * PI;
        while (value < -PI) value += 2.0f * PI;
        return value;
    }

    TrackerModel model_;
    AxisControlGains pdAz_, pdEl_, pidAz_, pidEl_, gpiAz_, gpiEl_;
    ControllerMode mode_;
    ControllerState state_;
};

#endif
