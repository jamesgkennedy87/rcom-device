#pragma once

#include <Arduino.h>
#include <FestoDrive.h>
#include <structs.h>

#include "IMotorRpmSink.h"

class CurrentRcomMotorRpmSink final : public IMotorRpmSink {
public:
    CurrentRcomMotorRpmSink(FestoDrive& drive, DriveStatus* state);

    bool setConfig(const MotorRpmSinkConfig& config) override;
    MotorRpmSinkConfig config() const override { return config_; }

    bool refreshStatus(MotorRpmStatus& status) override;
    bool applyRpm(float rpm, MotorRpmStatus& status) override;
    bool stop(MotorRpmStatus& status) override;

private:
    bool refreshIfNeeded(MotorRpmStatus& status, bool force);
    void fillStatus(MotorRpmStatus& status, bool refreshOkay);
    bool commandDriveUnits(int32_t driveUnits, float rpm,
                           MotorRpmStatus& status);

    FestoDrive& drive_;
    DriveStatus* state_ = nullptr;
    MotorRpmSinkConfig config_{};
    MotorRpmStatus cached_{};
};
