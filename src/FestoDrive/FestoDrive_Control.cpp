#include <FestoDrive.h>

bool FestoDrive::connect() {
    Serial.println("Attempting connect");
    sdo.writeU16(nodeId, 0x1017, 0x00, 1000);

    if (!nmt.startNode(nodeId)) return false;
    Serial.println("Node started");
    if (!heartbeat.wait_for_heartbeat(10000)) return false;
    Serial.println("Heartbeat got");
    

    return true;
};
bool FestoDrive::initialise() {
    if (!connect()) return false;
    Serial.println("Connected");
    if (!drive.readStatusword()) return false;
    Serial.println("Statusword read");
    
    bool hasFault = isFaulted();

    if (hasFault) {
        Serial.println("Faulted");
        return false;
    }

    Serial.println("Clear");

    return true;
};

bool FestoDrive::faultReset() {
    if (!drive.faultReset()) return false;
    if (!heartbeat.wait_for_heartbeat()) return false;

    return true;
};
bool FestoDrive::enable() {
    if (!drive.shutdown()) return false;
    if (!drive.disableOperation()) return false;
    if (!drive.enableOperation()) return false;
    return true;
};
bool FestoDrive::disable() {
    return drive.disableOperation();
};
bool FestoDrive::quickStop() {
    return drive.quickStop();
};
bool FestoDrive::stop() {
    if (!drive.readMode()) return false;

    if (_state->modeDisplay == 3) { // Velocity mode
        return stopVelocity();
    } else { // Position mode
        return stopPosition();
    }
};
bool FestoDrive::halt() {
    uint16_t cw;
    if (!sdo.readU16(nodeId, 0x6040, 0x00, cw)) return false;

    cw |= CW_HALT;
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;
    _state->controlword = cw;

    return true;
}

bool FestoDrive::setMode(int8_t mode) {
    return sdo.writeI8(nodeId, 0x6060, 0x00, mode);
};
bool FestoDrive::requireMode(int8_t mode, uint32_t timeoutMs) {
    int8_t currentMode = 0;
    uint32_t start = millis();

    Serial.println("Setting mode");
    if (!setMode(mode)) return false;
    Serial.println("Mode set");

    while ((millis() - start) < timeoutMs) {
        Serial.println("Checking 6060 requested mode");

        if (!sdo.readI8(nodeId, 0x6061, 0x00, currentMode)) {
            Serial.println("SDO read failed");
            delay(100);
            continue;   // important
        }

        Serial.print("6060 = ");
        Serial.println((int)currentMode);

        if (currentMode == mode) {
            Serial.println("Requested mode correct");

            // Optional: now check actual active mode
            int8_t actualMode = 0;
            if (sdo.readI8(nodeId, 0x6061, 0x00, actualMode)) {
                Serial.print("6061 = ");
                Serial.println((int)actualMode);
            }

            return true;
        }

        delay(100);
    }

    Serial.println("Mode timeout");
    Serial.print("Last 6060 = ");
    Serial.println((int)currentMode);
    Serial.print("Expected = ");
    Serial.println((int)mode);

    return false;
}

bool FestoDrive::updateStatus() {
    if (!drive.readStatusword()) return false;
    if (!sdo.readU16(nodeId, OBJ_CONTROLWORD, 0x00, _state->controlword)) return false;

    if (!drive.readMode()) return false;

    if (!readPositionSetpoint(_state->targetPosition)) return false;
    if (!readActualPosition(_state -> positionActual)) return false;

    if (!readActualVelocity(_state->velocityActual)) return false;
    if (!readVelocitySetpoint(_state->targetVelocity)) return false;

    _state->fault = isFaulted();
    _state->operationEnabled = isEnabled();
    _state->homingAttained = isHomed();
    _state->targetReached = isTargetReached();
    _state->isMoving = isMoving();

    if (!readFaultMemory()) return false;
    return true;
}

bool FestoDrive::isFaulted() {
    uint16_t sw = _state->statusword;

    return (sw & 0x0008) == 0x0008;
};
bool FestoDrive::isEnabled() {
    uint16_t sw = _state->statusword;

    return (sw & 0x006F) == 0x0027;
};;
bool FestoDrive::isHomed(){
    uint16_t sw = _state->statusword;
    return (sw & 0x1000);
};
bool FestoDrive::isMoving() {
    uint16_t sw = _state->statusword;
    return (sw & 0x0100);
};
