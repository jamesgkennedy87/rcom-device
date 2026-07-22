#include <FestoDrive.h>

bool FestoDrive::setTargetPosition(int32_t position) {
    return sdo.writeI32(nodeId, 0x607A, 0x00, position);
}

bool FestoDrive::setProfileVelocity(uint32_t velocity) {
    return sdo.writeU32(nodeId, 0x6081, 0x00, velocity);
}

bool FestoDrive::setProfileAcceleration(uint32_t accel) {
    return sdo.writeU32(nodeId, 0x6083, 0x00, accel);
}

bool FestoDrive::setProfileDeceleration(uint32_t decel) {
    return sdo.writeU32(nodeId, 0x6084, 0x00, decel);
}

bool FestoDrive::setMotionProfileType(int16_t type) {
    return sdo.writeI16(nodeId, 0x6086, 0x00, type);
}

bool FestoDrive::configureProfilePosition(const PositionConfig& cfg) {
    if (!requireMode(1, 2000)) return false;
    Serial.println("1");
    if(!setProfileVelocity(cfg.profileVelocity)) return false;
    Serial.println("2");
    if(!setProfileAcceleration(cfg.profileAcceleration)) return false;
    Serial.println("3");
    if(!setProfileDeceleration(cfg.profileDeceleration)) return false;
    Serial.println("4");
    // if(!setMotionProfileType(cfg.motionProfileType)) return false;
    Serial.println("5");
    return true;
}

bool FestoDrive::moveAbsolute(int32_t position) {
    if(!setTargetPosition(position)) return false;
    return true;
}

bool FestoDrive::moveRelative(int32_t delta) {
    int32_t currentPosition;
    if(!readActualPosition(currentPosition)) return false;
    return moveAbsolute(currentPosition + delta);
}

bool FestoDrive::waitSetpointAck(bool expected, uint32_t timeoutMs)
{
    uint32_t start = millis();

    while (millis() - start < timeoutMs)
    {
        uint16_t sw;
        if (!sdo.readU16(nodeId, 0x6041, 0x00, sw)) return false;

        bool ack = sw & (1 << 12);
        if (ack == expected) return true;

        delay(2);
    }

    return false;
}

bool FestoDrive::triggerNewSetpoint()
{
    if (!requireMode(1, 2000)) return false;

    uint16_t cw;
    if (!sdo.readU16(nodeId, 0x6040, 0x00, cw)) return false;

    cw &= ~(1 << 4);   // new setpoint low
    cw |=  (1 << 5);   // change immediately
    cw &= ~(1 << 6);   // absolute
    cw &= ~(1 << 8);   // no halt

    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;
    if (!waitSetpointAck(false, 200)) return false;

    cw |= (1 << 4);
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;
    if (!waitSetpointAck(true, 500)) return false;

    cw &= ~(1 << 4);
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;
    if (!waitSetpointAck(false, 500)) return false;

    _state->controlword = cw;
    return true;
}

bool FestoDrive::forceNewSetpoint() {
    if (!requireMode(1, 2000)) return false;

    uint16_t cw;
    if (!sdo.readU16(nodeId, 0x6040, 0x00, cw)) return false;

    // Set "change set immediately" (bit 5)
    cw |= CW_CHANGE_SETPOINT_IMMEDIATELY;

    // Ensure bit 4 starts low
    cw &= ~CW_NEWSET_STARTHOME_IPMODE;
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;

    // Pulse bit 4 high = request new set-point
    cw |= CW_NEWSET_STARTHOME_IPMODE;
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;

    // Clear bit 4 after latching; keep bit 5 if desired
    cw &= ~CW_CHANGE_SETPOINT_IMMEDIATELY;
    cw &= ~CW_NEWSET_STARTHOME_IPMODE;
    if (!sdo.writeU16(nodeId, 0x6040, 0x00, cw)) return false;

    _state->controlword = cw;
    return true;
}

bool FestoDrive::isTargetReached() {
    uint16_t statusword;
    if (!sdo.readU16(nodeId, 0x6041, 0x00, statusword)) return false;

    return (statusword & 0x0400) == 0x0400;
}

bool FestoDrive::waitForTargetReached(uint32_t timeoutMs) {
    uint32_t startTime = millis();
    while(millis() - startTime < timeoutMs) {
        if(isTargetReached()) {
            return true;
        }
        delay(10);
    }
    return false;
}

bool FestoDrive::readActualPosition(int32_t& position) {
    return sdo.readI32(nodeId, 0x6064, 0x00, position);
}

bool FestoDrive::readPositionSetpoint(int32_t& position) {
    return sdo.readI32(nodeId, 0x607A, 0x00, position);
}

bool FestoDrive::stopPosition() {
    if (!halt()) return false;
    int32_t currentPosition;
    if (!readActualPosition(currentPosition)) return false;
    if(!setTargetPosition(currentPosition)) return false;
    if (!halt()) return false;
    return true;
}