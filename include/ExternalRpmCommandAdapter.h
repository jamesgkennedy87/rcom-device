#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

#include <SerialManager.h>
#include "IMotorRpmSink.h"
#include "CurrentRcomMotorRpmSink.h"

class ExternalRpmCommandAdapter {
public:
    ExternalRpmCommandAdapter(SerialManager& serial, IMotorRpmSink& sink);

    void poll();
    void tick();

private:
    static constexpr size_t LINE_BUFFER_SIZE = 768;
    static constexpr uint32_t MIN_LEASE_MS = 50;
    static constexpr uint32_t MAX_LEASE_MS = 1000;

    SerialManager& serial_;
    IMotorRpmSink& sink_;
    char line_[LINE_BUFFER_SIZE]{};

    bool haveSession_ = false;
    uint32_t session_ = 0;
    uint32_t lastSequence_ = 0;
    uint32_t leaseDeadlineMs_ = 0;
    bool leaseActive_ = false;
    bool timeoutStopAttempted_ = false;
    uint32_t lastAcceptedId_ = 0;
    float requestedRpm_ = 0.0f;
    MotorRpmStatus status_{};

    void handleLine(const char* line);
    void dispatch(JsonDocument& request);
    void handleRpm(JsonDocument& request, int32_t id);
    void handleStop(JsonDocument& request, int32_t id);
    void handleStatus(int32_t id);
    void handleConfig(JsonDocument& request, int32_t id);
    void sendStatusResponse(int32_t id, const char* type, bool ok,
                            const char* error = nullptr);
    bool acceptSequence(uint32_t session, uint32_t sequence);
    static bool sequenceIsNewer(uint32_t candidate, uint32_t previous);
};
