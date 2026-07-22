#include <FestoDrive.h>

bool FestoDrive::setHomingMethod(int8_t method) {
    return sdo.writeI8(nodeId, OBJ_HOMING_METHOD, 0x00, method);
};
bool FestoDrive::setHomingOffset(int32_t offset) {
    return sdo.writeI32(nodeId, OBJ_HOME_OFFSET, 0x00, offset);
};
bool FestoDrive::setHomingSpeeds(uint32_t speedSwitch, uint32_t speedZero) {
    if (!sdo.writeU32(nodeId, OBJ_HOMING_SPEEDS, 0x01, speedSwitch)) return false;
    if (!sdo.writeU32(nodeId, OBJ_HOMING_SPEEDS, 0x02, speedZero)) return false;
    return true;
};
bool FestoDrive::setHomingAcceleration(uint32_t accel) {
    return sdo.writeU32(nodeId, OBJ_HOMING_ACCEL, 0x00, accel);
};
bool FestoDrive::setHomingTimeout(uint16_t timeoutMs) {
    return sdo.writeU16(nodeId, OBJ_HOME_TIMEOUT, 0x00, timeoutMs);
};

bool FestoDrive::configureHoming(HomingConfig& cfg) {
    if (!setHomingMethod(cfg.method)) return false;
    if (!setHomingOffset(cfg.offset)) return false;
    if (!setHomingSpeeds(cfg.speedSearchSwitch, cfg.speedSearchZero)) return false;
    if (!setHomingAcceleration(cfg.acceleration)) return false;
    if (!setHomingTimeout(cfg.timeoutMs)) return false;
    return true;
}   

bool FestoDrive::waitForHomingComplete(uint32_t timeoutMs) {
    bool homingComplete = false;
    uint32_t start = millis();

    while (!homingComplete && (millis() - start) < timeoutMs) {
        if (!sdo.readU16(nodeId, OBJ_STATUSWORD, 0x00, _state->statusword)) return false;
        
        homingComplete = isHomed();
    }

    return homingComplete;
}
bool FestoDrive::startHoming(uint32_t timeoutMs) {
    Serial.println("{msg: 'Homing Started'}");

    // Set homing mode
    if (!setMode(6)) return false;
    delay(50);

    // Confirm requested/actual mode if you want
    if (!requireMode(6, 2000)) return false;
    Serial.println("Homing mode set");

    // Set homing method/type
    if (!sdo.writeI8(nodeId, 0x6098, 0x00, 0x23)) return false;
    Serial.println("Homing method set");

    // Set homing speed, switch-search speed
    if (!sdo.writeU32(nodeId, 0x6099, 0x01, 100)) return false;
    Serial.println("Homing speed set");

    // Optional but recommended: set second homing speed too
    // if (!sdo.writeU32(nodeId, 0x6099, 0x02, 100)) return false;

    // CiA 402 enable sequence
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, 0x0006)) return false;
    delay(50);
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, 0x0007)) return false;
    delay(50);
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, 0x000F)) return false;
    delay(50);

    // Start homing: rising edge on bit 4
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, 0x001F)) return false;
    Serial.println("Homing start triggered");

    if (!waitForHomingComplete(timeoutMs)) return false;

    // Drop homing start bit afterwards
    sdo.writeU16(nodeId, 0x6040, 0x00, 0x000F);

    Serial.println("Homing completed");
    return true;
}
