#include "CurrentRcomMotorRpmSink.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace {
constexpr uint16_t STATUSWORD_INDEX = 0x6041;
constexpr uint16_t MODE_DISPLAY_INDEX = 0x6061;
constexpr int8_t PROFILE_VELOCITY_MODE = 3;
constexpr uint8_t READ_ATTEMPTS = 3;
constexpr uint32_t RETRY_DELAY_MS = 2;
}

CurrentRcomMotorRpmSink::CurrentRcomMotorRpmSink(
    FestoDrive& drive,
    CANOpenSDO& sdo,
    DriveStatus* state,
    uint8_t nodeId
) : drive_(drive), sdo_(sdo), state_(state), nodeId_(nodeId) {}

void CurrentRcomMotorRpmSink::setReason(
    MotorRpmStatus& status,
    const char* reason
) {
    std::strncpy(
        status.reason,
        reason == nullptr ? "" : reason,
        sizeof(status.reason) - 1
    );
    status.reason[sizeof(status.reason) - 1] = '\0';
}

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
        constrain(config_.statusRefreshPeriodMs, 100U, 2000U);
    config_.statusMaxAgeMs =
        constrain(config_.statusMaxAgeMs,
                  config_.statusRefreshPeriodMs,
                  5000U);
    return true;
}

bool CurrentRcomMotorRpmSink::readStatuswordWithRetry(
    uint16_t& value
) {
    for (uint8_t attempt = 0; attempt < READ_ATTEMPTS; ++attempt) {
        if (sdo_.readU16(nodeId_, STATUSWORD_INDEX, 0x00, value)) {
            return true;
        }
        if (attempt + 1 < READ_ATTEMPTS) delay(RETRY_DELAY_MS);
    }
    return false;
}

bool CurrentRcomMotorRpmSink::readModeWithRetry(
    int8_t& value
) {
    for (uint8_t attempt = 0; attempt < READ_ATTEMPTS; ++attempt) {
        if (sdo_.readI8(nodeId_, MODE_DISPLAY_INDEX, 0x00, value)) {
            return true;
        }
        if (attempt + 1 < READ_ATTEMPTS) delay(RETRY_DELAY_MS);
    }
    return false;
}

void CurrentRcomMotorRpmSink::evaluateReadiness(
    MotorRpmStatus& status
) {
    if (!status.statusValid) {
        status.ready = false;
        setReason(status, "essential_status_unavailable");
    } else if (status.fault) {
        status.ready = false;
        setReason(status, "drive_faulted");
    } else if (config_.requireOperationEnabled
               && !status.operationEnabled) {
        status.ready = false;
        setReason(status, "drive_not_operation_enabled");
    } else if (config_.requireMode3
               && status.activeMode != PROFILE_VELOCITY_MODE) {
        status.ready = false;
        setReason(status, "drive_not_profile_velocity");
    } else if (config_.requireHomed && !status.homed) {
        status.ready = false;
        setReason(status, "drive_not_homed");
    } else {
        status.ready = true;
        setReason(
            status,
            status.statusFromCache ? "ready_cached_status" : "ready"
        );
    }
}

bool CurrentRcomMotorRpmSink::refreshEssentialStatus() {
    cached_.lastRefreshAttemptMs = millis();

    uint16_t statusword = cached_.statusword;
    int8_t activeMode = cached_.activeMode;

    const bool statuswordOkay = readStatuswordWithRetry(statusword);
    const bool modeOkay = readModeWithRetry(activeMode);

    if (statuswordOkay && modeOkay) {
        cached_.statusword = statusword;
        cached_.activeMode = activeMode;
        cached_.fault = (statusword & 0x0008U) != 0U;
        cached_.operationEnabled =
            (statusword & 0x006FU) == 0x0027U;
        cached_.homed = (statusword & 0x1000U) != 0U;
        cached_.statusValid = true;
        cached_.statusFromCache = false;
        cached_.lastSuccessfulRefreshMs = millis();
        cached_.statusAgeMs = 0;
        cached_.consecutiveRefreshFailures = 0;

        // Keep Conor's shared state coherent without invoking the brittle
        // all-diagnostics updateStatus() function.
        if (state_ != nullptr) {
            state_->statusword = statusword;
            state_->modeDisplay = activeMode;
            state_->fault = cached_.fault;
            state_->operationEnabled = cached_.operationEnabled;
            state_->homingAttained = cached_.homed;
        }

        evaluateReadiness(cached_);
        return true;
    }

    if (cached_.consecutiveRefreshFailures
        < std::numeric_limits<uint16_t>::max()) {
        ++cached_.consecutiveRefreshFailures;
    }

    const uint32_t now = millis();
    const bool haveRecentStatus =
        cached_.lastSuccessfulRefreshMs != 0
        && (now - cached_.lastSuccessfulRefreshMs) <= config_.statusMaxAgeMs;

    if (haveRecentStatus) {
        cached_.statusValid = true;
        cached_.statusFromCache = true;
        cached_.statusAgeMs = now - cached_.lastSuccessfulRefreshMs;
        evaluateReadiness(cached_);
        return true;
    }

    cached_.statusValid = false;
    cached_.statusFromCache = false;
    cached_.statusAgeMs = cached_.lastSuccessfulRefreshMs == 0
        ? 0
        : now - cached_.lastSuccessfulRefreshMs;
    cached_.ready = false;
    setReason(
        cached_,
        !statuswordOkay
            ? "statusword_read_failed"
            : "mode_display_read_failed"
    );
    return false;
}

bool CurrentRcomMotorRpmSink::refreshIfNeeded(
    MotorRpmStatus& status,
    bool force
) {
    const uint32_t now = millis();
    const bool due =
        cached_.lastRefreshAttemptMs == 0
        || (now - cached_.lastRefreshAttemptMs)
            >= config_.statusRefreshPeriodMs;

    if (force || due) {
        refreshEssentialStatus();
    } else if (cached_.lastSuccessfulRefreshMs != 0) {
        cached_.statusAgeMs = now - cached_.lastSuccessfulRefreshMs;
        if (cached_.statusAgeMs > config_.statusMaxAgeMs) {
            cached_.statusValid = false;
            cached_.ready = false;
            cached_.statusFromCache = false;
            setReason(cached_, "essential_status_stale");
        }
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
        status = cached_;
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

    // Zero remains a best-effort safe command, independent of readiness.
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

    if (scaled > static_cast<double>(
                     std::numeric_limits<int32_t>::max())
        || scaled < static_cast<double>(
                        std::numeric_limits<int32_t>::min())) {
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
