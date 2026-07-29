#pragma once

#include <Arduino.h>

struct MotorRpmSinkConfig {
    float unitsPerRpm = 100.0f;
    float maxAbsRpm = 1600.0f;
    bool requireOperationEnabled = true;
    bool requireMode3 = true;
    bool requireHomed = false;
    uint32_t statusRefreshPeriodMs = 200;
};

struct MotorRpmStatus {
    bool statusValid = false;
    bool ready = false;
    bool operationEnabled = false;
    bool homed = false;
    bool fault = false;
    int8_t activeMode = 0;
    float appliedRpm = 0.0f;
    int32_t appliedDriveUnits = 0;
    uint32_t lastRefreshMs = 0;
    char reason[64] = "not_refreshed";
};

class IMotorRpmSink {
public:
    virtual ~IMotorRpmSink() = default;

    // Refreshes readiness/status without changing homing, mode, enable state,
    // or any motor configuration.
    virtual bool refreshStatus(MotorRpmStatus& status) = 0;

    // Applies a command only through the motor stack's existing velocity API.
    // Implementations must never perform homing, mode switching, enable, fault
    // reset, or profile configuration here.
    virtual bool applyRpm(float rpm, MotorRpmStatus& status) = 0;

    // Commands zero velocity through the same existing API. It does not disable
    // the drive; state ownership remains with Conor's screen/API stack.
    virtual bool stop(MotorRpmStatus& status) = 0;

    virtual bool setConfig(const MotorRpmSinkConfig& config) = 0;
    virtual MotorRpmSinkConfig config() const = 0;
};
