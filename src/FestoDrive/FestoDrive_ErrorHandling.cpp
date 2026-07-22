#include <FestoDrive.h>

bool FestoDrive::readFaultMemory() {
    for (uint8_t i = 0; i < 4; i++) {
        if (!sdo.readU32(nodeId, 0x1003, i, _state->faultMemory[i])) {
            return false;
        }
    }
    return true;
}