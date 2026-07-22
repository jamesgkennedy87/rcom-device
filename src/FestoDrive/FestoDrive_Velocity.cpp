#include <FestoDrive.h>

bool FestoDrive::setTargetVelocity(int32_t velocity) {
    return sdo.writeI32(nodeId, 0x60FF, 0x00, velocity);
};
bool FestoDrive::enableVelocityRamp(int32_t acceleration_pos, int32_t decceleration_pos, int32_t acceleration_neg, int32_t decceleration_neg) {
    if(!sdo.writeU8(nodeId, 0x2090, 0x01, 1)) return false;
    if(!sdo.writeI32(nodeId, 0x2090, 0x02, acceleration_pos)) return false;
    if(!sdo.writeI32(nodeId, 0x2090, 0x03, decceleration_pos)) return false;
    if(!sdo.writeI32(nodeId, 0x2090, 0x04, acceleration_neg)) return false;
    if(!sdo.writeI32(nodeId, 0x2090, 0x05, decceleration_neg)) return false;
    return true;
};
bool FestoDrive::disableVelocityRamp() {
    return sdo.writeU8(nodeId, 0x2090, 0x01, 0);
};
bool FestoDrive::setMaxVelocity(uint32_t maxVelocity) {
    if (!sdo.writeU16(nodeId, 0x6080, 0x00, maxVelocity)) return false;
    return true;
};
bool FestoDrive::setAcceleration(uint32_t acceleration) {
    return sdo.writeU32(nodeId, 0x6083, 0x00, acceleration);
};
bool FestoDrive::setDecceleration(uint32_t decceleration) {
    return sdo.writeU32(nodeId, 0x6084, 0x00, decceleration);
};
bool FestoDrive::setQuickstopDecceleration(uint32_t decceleration) {
    return sdo.writeU32(nodeId, 0x6085, 0x00, decceleration);
};
bool FestoDrive::configureProfileVelocity(VelocityConfig& cfg) {
    if (!requireMode(3, 2000)) return false;
    if(!setTargetVelocity(cfg.setpoint)) return false;
    if(!setMaxVelocity(cfg.maxVelocity)) return false;
    if(!setAcceleration(cfg.acceleration)) return false;
    if(!setDecceleration(cfg.deceleration)) return false;
    if(!setQuickstopDecceleration(cfg.quickStopDeceleration)) return false;
    return true;
};

bool FestoDrive::stopVelocity() {
    return setTargetVelocity(0);
};

bool FestoDrive::readActualVelocity(int32_t& velocity) {
    return sdo.readI32(nodeId, 0x606C, 0x00, velocity);
};

bool FestoDrive::readVelocitySetpoint(int32_t& velocity) {
    return sdo.readI32(nodeId, 0x606B, 0x00, velocity);
};
