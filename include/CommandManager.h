#ifndef COMMAND_MANAGER_H
#define COMMAND_MANAGER_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <FestoDrive.h>
#include <CANOpenSDO.h>
#include <structs.h>
#include "SerialManager.h"

class CommandManager {
public:
    CommandManager(SerialManager& serial, FestoDrive& drive, CANOpenSDO& sdo, DriveStatus* state, uint8_t nodeId);

    void poll();
    void handleLine(const char* line);

private:
    SerialManager& _serial;
    FestoDrive& _drive;
    CANOpenSDO& _sdo;
    DriveStatus* _state;
    uint8_t _nodeId;

    static constexpr size_t LINE_BUFFER_SIZE = 1024;
    char _line[LINE_BUFFER_SIZE];

    void dispatch(JsonDocument& req);

    void sendBoolResult(int32_t id, bool ok, const char* errorIfFalse);
    void sendStatus(int32_t id);
    void sendFaultMemory(int32_t id);

    void handleSdoRead(int32_t id, JsonDocument& req);
    void handleSdoWrite(int32_t id, JsonDocument& req);

    static uint16_t parseIndex(JsonVariantConst v);
    static int8_t modeFromString(const char* mode);
};

#endif
