#pragma once

#include <Arduino.h>

struct MotorRpmSinkConfig {
    float unitsPerRpm = 100.0f;
    float maxAbsRpm = 1600.0f;
    bool requireOperationEnabled = true;
    bool requireMode3 = true;
    bool requireHomed = false;

    // Essential drive status is intentionally much lighter than the original
    // FestoDrive::updateStatus() call. Refresh only statusword 0x6041 and
    // mode display 0x6061 at this period.
    uint32_t statusRefreshPeriodMs = 250;

    // A single lost SDO response must not immediately tear down a valid
    // command stream. Cached readiness may be used only for this bounded age.
    uint32_t statusMaxAgeMs = 750;
};

struct MotorRpmStatus {
    bool statusValid = false;
    bool ready = false;
    bool operationEnabled = false;
    bool homed = false;
    bool fault = false;
    int8_t activeMode = 0;
    uint16_t statusword = 0;

    float appliedRpm = 0.0f;
    int32_t appliedDriveUnits = 0;

    uint32_t lastRefreshAttemptMs = 0;
    uint32_t lastSuccessfulRefreshMs = 0;
    uint32_t statusAgeMs = 0;
    bool statusFromCache = false;
    uint16_t consecutiveRefreshFailures = 0;

    char reason[64] = "not_refreshed";
};

class IMotorRpmSink {
public:
    virtual ~IMotorRpmSink() = default;

    virtual bool refreshStatus(MotorRpmStatus& status) = 0;
    virtual bool applyRpm(float rpm, MotorRpmStatus& status) = 0;
    virtual bool stop(MotorRpmStatus& status) = 0;

    virtual bool setConfig(const MotorRpmSinkConfig& config) = 0;
    virtual MotorRpmSinkConfig config() const = 0;
};
