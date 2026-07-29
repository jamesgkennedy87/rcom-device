#pragma once

#include <Arduino.h>
#include <CANOpenSDO.h>
#include <FestoDrive.h>
#include <structs.h>

#include "IMotorRpmSink.h"

class CurrentRcomMotorRpmSink final : public IMotorRpmSink {
public:
    CurrentRcomMotorRpmSink(FestoDrive& drive,
                            CANOpenSDO& sdo,
                            DriveStatus* state,
                            uint8_t nodeId);

    bool setConfig(const MotorRpmSinkConfig& config) override;
    MotorRpmSinkConfig config() const override { return config_; }

    bool refreshStatus(MotorRpmStatus& status) override;
    bool applyRpm(float rpm, MotorRpmStatus& status) override;
    bool stop(MotorRpmStatus& status) override;

private:
    bool refreshIfNeeded(MotorRpmStatus& status, bool force);
    bool refreshEssentialStatus();
    bool readStatuswordWithRetry(uint16_t& value);
    bool readModeWithRetry(int8_t& value);
    void evaluateReadiness(MotorRpmStatus& status);
    bool commandDriveUnits(int32_t driveUnits,
                           float rpm,
                           MotorRpmStatus& status);
    static void setReason(MotorRpmStatus& status, const char* reason);

    FestoDrive& drive_;
    CANOpenSDO& sdo_;
    DriveStatus* state_ = nullptr;
    uint8_t nodeId_ = 1;

    MotorRpmSinkConfig config_{};
    MotorRpmStatus cached_{};
};
