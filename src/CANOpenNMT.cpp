#include <CANOpenNMT.h>

bool CANOpenNMT::startNode(uint8_t nodeId) {
    uint8_t data[2] = {0x01, nodeId};
    return can.send(0x000, data, 2, 100);
}

bool CANOpenNMT::enterPreOperational(uint8_t nodeId) {
    uint8_t data[2] = {0x80, nodeId};
    return can.send(0x000, data, 2, 100);
}

bool CANOpenNMT::resetNode(uint8_t nodeId) {
    uint8_t data[2] = {0x81, nodeId};
    return can.send(0x000, data, 2, 100);
}

bool CANOpenNMT::resetCommunication(uint8_t nodeId) {
    uint8_t data[2] = {0x82, nodeId};
    return can.send(0x000, data, 2, 100);
}