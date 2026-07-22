#include <CiA402Drive.h>

bool CiA402Drive::faultReset() {
    bool resp = sdo.writeU16(nodeId, 0x6040, 0x00, 0x80);

    if (resp) { _state->controlword = 0x80; }

    return resp;
}

bool CiA402Drive::shutdown() {
    bool resp = sdo.writeU16(nodeId, 0x6040, 0x00, 0x0006);

    if (resp) { _state->controlword = 0x0006; }

    return resp;
}

bool CiA402Drive::enableOperation() {
    bool resp = sdo.writeU16(nodeId, 0x6040, 0x00, 0x000F);

    if (resp) { _state->controlword = 0x000F; }

    return resp;
}

bool CiA402Drive::disableOperation() {
    bool resp = sdo.writeU16(nodeId, 0x6040, 0x00, 0x0007);

    if (resp) { _state->controlword = 0x0007; }

    return resp;
}

bool CiA402Drive::quickStop() {
    bool resp = sdo.writeU16(nodeId, 0x6040, 0x00, 0x0002);

    if (resp) { _state->controlword = 0x0002; }

    return resp;
}

// bool CiA402Drive::setMode(int8_t mode) {
//     return sdo.writeI8(nodeId, 0x6060, 0x00, mode);
// }

bool CiA402Drive::readMode() {
    int8_t mode;

    if (!sdo.readI8(nodeId, 0x6061, 0x00, mode)){
        return false;
    }

    _state->modeDisplay = mode;
    return true;
}

bool CiA402Drive::readStatusword() {
    uint16_t sw;

    if (!sdo.readU16(nodeId, 0x6041, 0x00, sw)) {
        return false;
    }

    _state->statusword = sw;
    return true;
}
