#include "CurrentRcomMotorRpmSink.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace {
void setReason(MotorRpmStatus& status, const char* reason) {
    std::strncpy(
        status.reason,
        reason == nullptr ? "" : reason,
        sizeof(status.reason) - 1
    );
    status.reason[sizeof(status.reason) - 1] = '\0';
}
}

CurrentRcomMotorRpmSink::CurrentRcomMotorRpmSink(
    FestoDrive& drive,
    DriveStatus* state
) : drive_(drive), state_(state) {}

bool CurrentRcomMotorRpmSink::setConfig(
    const MotorRpmSinkConfig& config
) {
    config_ = config;

    if (!std::isfinite(config_.unitsPerRpm)
        || config_.unitsPerRpm <= 0.0f) {
        config_.unitsPerRpm = 100.0f;
    }

    if (!std::isfinite(config_.maxAbsRpm)
        || config_.maxAbsRpm <= 0.0f) {
        config_.maxAbsRpm = 1600.0f;
    }

    config_.statusRefreshPeriodMs =
        constrain(config_.statusRefreshPeriodMs, 50U, 2000U);
    return true;
}

void CurrentRcomMotorRpmSink::fillStatus(
    MotorRpmStatus& status,
    bool refreshOkay
) {
    status.statusValid = refreshOkay && state_ != nullptr;
    status.lastRefreshMs = millis();

    if (state_ == nullptr) {
        status.ready = false;
        setReason(status, "drive_status_unavailable");
        return;
    }

    status.operationEnabled = state_->operationEnabled;
    status.homed = state_->homingAttained;
    status.fault = state_->fault;
    status.activeMode = state_->modeDisplay;

    if (!refreshOkay) {
        status.ready = false;
        setReason(status, "drive_status_refresh_failed");
    } else if (status.fault) {
        status.ready = false;
        setReason(status, "drive_faulted");
    } else if (config_.requireOperationEnabled
               && !status.operationEnabled) {
        status.ready = false;
        setReason(status, "drive_not_operation_enabled");
    } else if (config_.requireMode3
               && status.activeMode != MODE_PROFILE_VELOCITY) {
        status.ready = false;
        setReason(status, "drive_not_profile_velocity");
    } else if (config_.requireHomed && !status.homed) {
        status.ready = false;
        setReason(status, "drive_not_homed");
    } else {
        status.ready = true;
        setReason(status, "ready");
    }
}

bool CurrentRcomMotorRpmSink::refreshIfNeeded(
    MotorRpmStatus& status,
    bool force
) {
    const uint32_t now = millis();
    const bool stale =
        !cached_.statusValid
        || (now - cached_.lastRefreshMs) >= config_.statusRefreshPeriodMs;

    if (force || stale) {
        // Conor's public repository exposes updateStatus(), not the
        // refreshEssentialStatus() method added by later experimental forks.
        const bool ok = drive_.updateStatus();
        fillStatus(cached_, ok);
    }

    status = cached_;
    return status.statusValid;
}

bool CurrentRcomMotorRpmSink::refreshStatus(
    MotorRpmStatus& status
) {
    return refreshIfNeeded(status, true);
}

bool CurrentRcomMotorRpmSink::commandDriveUnits(
    int32_t driveUnits,
    float rpm,
    MotorRpmStatus& status
) {
    if (!drive_.setTargetVelocity(driveUnits)) {
        refreshIfNeeded(status, true);
        status.ready = false;
        setReason(status, "motor_api_set_velocity_failed");
        cached_ = status;
        return false;
    }

    cached_.appliedRpm = rpm;
    cached_.appliedDriveUnits = driveUnits;
    status = cached_;
    return true;
}

bool CurrentRcomMotorRpmSink::applyRpm(
    float rpm,
    MotorRpmStatus& status
) {
    if (!std::isfinite(rpm)) {
        refreshIfNeeded(status, false);
        setReason(status, "invalid_rpm");
        return false;
    }

    if (std::fabs(rpm) > config_.maxAbsRpm) {
        refreshIfNeeded(status, false);
        setReason(status, "rpm_out_of_range");
        return false;
    }

    // A zero command is always allowed as a best-effort safe action.
    if (std::fabs(rpm) < 0.0001f) {
        return commandDriveUnits(0, 0.0f, status);
    }

    refreshIfNeeded(status, false);
    if (!status.ready) {
        return false;
    }

    const double scaled =
        static_cast<double>(rpm)
        * static_cast<double>(config_.unitsPerRpm);

    if (scaled > static_cast<double>(std::numeric_limits<int32_t>::max())
        || scaled < static_cast<double>(std::numeric_limits<int32_t>::min())) {
        setReason(status, "drive_units_overflow");
        return false;
    }

    const int32_t driveUnits =
        static_cast<int32_t>(std::lround(scaled));
    return commandDriveUnits(driveUnits, rpm, status);
}

bool CurrentRcomMotorRpmSink::stop(
    MotorRpmStatus& status
) {
    return commandDriveUnits(0, 0.0f, status);
}
