#include "ExternalRpmCommandAdapter.h"

#include <cmath>

ExternalRpmCommandAdapter::ExternalRpmCommandAdapter(SerialManager& serial,
                                                     IMotorRpmSink& sink)
    : serial_(serial), sink_(sink) {}

bool ExternalRpmCommandAdapter::sequenceIsNewer(uint32_t candidate,
                                                uint32_t previous) {
    return static_cast<int32_t>(candidate - previous) > 0;
}

bool ExternalRpmCommandAdapter::acceptSequence(uint32_t session,
                                               uint32_t sequence) {
    if (!haveSession_ || session != session_) {
        haveSession_ = true;
        session_ = session;
        lastSequence_ = sequence;
        return true;
    }
    if (!sequenceIsNewer(sequence, lastSequence_)) {
        return false;
    }
    lastSequence_ = sequence;
    return true;
}

void ExternalRpmCommandAdapter::poll() {
    while (serial_.readLine(line_, sizeof(line_))) {
        handleLine(line_);
    }
}

void ExternalRpmCommandAdapter::handleLine(const char* line) {
    StaticJsonDocument<768> request;
    const DeserializationError error = deserializeJson(request, line);
    if (error) {
        StaticJsonDocument<192> response;
        response["v"] = 1;
        response["id"] = -1;
        response["ok"] = false;
        response["error"] = "json_parse_error";
        serial_.sendJson(response);
        return;
    }
    dispatch(request);
}

void ExternalRpmCommandAdapter::dispatch(JsonDocument& request) {
    const int32_t id = request["id"] | -1;
    const int version = request["v"] | 0;
    const char* command = request["cmd"] | "";

    if (version != 1) {
        sendStatusResponse(id, "external_error", false,
                           "unsupported_protocol_version");
    } else if (strcmp(command, "external_rpm") == 0) {
        handleRpm(request, id);
    } else if (strcmp(command, "external_stop") == 0) {
        handleStop(request, id);
    } else if (strcmp(command, "external_status") == 0) {
        handleStatus(id);
    } else if (strcmp(command, "external_config") == 0) {
        handleConfig(request, id);
    } else if (strcmp(command, "ping") == 0) {
        sendStatusResponse(id, "pong", true);
    } else {
        sendStatusResponse(id, "external_error", false, "unknown_command");
    }
}

void ExternalRpmCommandAdapter::handleRpm(JsonDocument& request, int32_t id) {
    if (!request["session"].is<uint32_t>()
        || !request["seq"].is<uint32_t>()) {
        sendStatusResponse(id, "external_rpm_ack", false,
                           "missing_session_or_sequence");
        return;
    }

    const uint32_t session = request["session"].as<uint32_t>();
    const uint32_t sequence = request["seq"].as<uint32_t>();
    if (!acceptSequence(session, sequence)) {
        sendStatusResponse(id, "external_rpm_ack", false, "stale_sequence");
        return;
    }

    const float rpm = request["rpm"] | NAN;
    if (!std::isfinite(rpm)) {
        sendStatusResponse(id, "external_rpm_ack", false, "invalid_rpm");
        return;
    }

    const uint32_t leaseMs = constrain(
        static_cast<uint32_t>(request["leaseMs"] | 250U),
        MIN_LEASE_MS, MAX_LEASE_MS);

    const bool ok = sink_.applyRpm(rpm, status_);
    if (ok) {
        requestedRpm_ = rpm;
        lastAcceptedId_ = static_cast<uint32_t>(id);
        leaseDeadlineMs_ = millis() + leaseMs;
        leaseActive_ = true;
        timeoutStopAttempted_ = false;
        sendStatusResponse(id, "external_rpm_ack", true);
    } else {
        sendStatusResponse(id, "external_rpm_ack", false, status_.reason);
    }
}

void ExternalRpmCommandAdapter::handleStop(JsonDocument& request, int32_t id) {
    if (request["session"].is<uint32_t>() && request["seq"].is<uint32_t>()) {
        const uint32_t session = request["session"].as<uint32_t>();
        const uint32_t sequence = request["seq"].as<uint32_t>();
        if (!acceptSequence(session, sequence)) {
            sendStatusResponse(id, "external_stop_ack", false,
                               "stale_sequence");
            return;
        }
    }

    const bool ok = sink_.stop(status_);
    requestedRpm_ = 0.0f;
    leaseActive_ = false;
    timeoutStopAttempted_ = false;
    sendStatusResponse(id, "external_stop_ack", ok,
                       ok ? nullptr : status_.reason);
}

void ExternalRpmCommandAdapter::handleStatus(int32_t id) {
    const bool ok = sink_.refreshStatus(status_);
    sendStatusResponse(id, "external_status", ok,
                       ok ? nullptr : status_.reason);
}

void ExternalRpmCommandAdapter::handleConfig(JsonDocument& request,
                                             int32_t id) {
    MotorRpmSinkConfig config = sink_.config();
    if (!request["unitsPerRpm"].isNull()) {
        config.unitsPerRpm = request["unitsPerRpm"].as<float>();
    }
    if (!request["maxAbsRpm"].isNull()) {
        config.maxAbsRpm = request["maxAbsRpm"].as<float>();
    }
    if (!request["requireOperationEnabled"].isNull()) {
        config.requireOperationEnabled =
            request["requireOperationEnabled"].as<bool>();
    }
    if (!request["requireMode3"].isNull()) {
        config.requireMode3 = request["requireMode3"].as<bool>();
    }
    if (!request["requireHomed"].isNull()) {
        config.requireHomed = request["requireHomed"].as<bool>();
    }
    if (!request["statusRefreshPeriodMs"].isNull()) {
        config.statusRefreshPeriodMs =
            request["statusRefreshPeriodMs"].as<uint32_t>();
    }
    if (!sink_.setConfig(config)) {
        sendStatusResponse(id, "external_config_ack", false,
                           "configuration_rejected_by_sink");
        return;
    }
    sink_.refreshStatus(status_);
    sendStatusResponse(id, "external_config_ack", true);
}

void ExternalRpmCommandAdapter::sendStatusResponse(int32_t id,
                                                   const char* type,
                                                   bool ok,
                                                   const char* error) {
    StaticJsonDocument<768> response;
    response["v"] = 1;
    response["id"] = id;
    response["ok"] = ok;
    response["type"] = type;
    if (!ok && error != nullptr && error[0] != '\0') {
        response["error"] = error;
    }
    response["session"] = session_;
    response["seq"] = lastSequence_;
    response["requestedRpm"] = requestedRpm_;
    response["appliedRpm"] = status_.appliedRpm;
    response["driveUnits"] = status_.appliedDriveUnits;
    response["leaseActive"] = leaseActive_;
    const int32_t remaining = leaseActive_
        ? static_cast<int32_t>(leaseDeadlineMs_ - millis()) : 0;
    response["leaseRemainingMs"] = remaining > 0 ? remaining : 0;
    response["statusValid"] = status_.statusValid;
    response["statusword"] = status_.statusword;
    response["statusFromCache"] = status_.statusFromCache;
    response["statusAgeMs"] = status_.statusAgeMs;
    response["refreshFailures"] = status_.consecutiveRefreshFailures;
    response["ready"] = status_.ready;
    response["reason"] = status_.reason;
    response["operationEnabled"] = status_.operationEnabled;
    response["activeMode"] = status_.activeMode;
    response["homed"] = status_.homed;
    response["fault"] = status_.fault;
    response["adapter"] = "external_rpm_api_v1";
    serial_.sendJson(response);
}

void ExternalRpmCommandAdapter::tick() {
    if (!leaseActive_) return;

    const int32_t remaining = static_cast<int32_t>(leaseDeadlineMs_ - millis());
    if (remaining > 0) return;

    leaseActive_ = false;
    requestedRpm_ = 0.0f;
    if (!timeoutStopAttempted_) {
        timeoutStopAttempted_ = true;
        const bool ok = sink_.stop(status_);
        sendStatusResponse(-1, "external_lease_expired", ok,
                           ok ? nullptr : status_.reason);
    }
}
