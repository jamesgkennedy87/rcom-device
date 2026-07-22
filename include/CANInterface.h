#include <Arduino.h>

#include <driver/twai.h>

#ifndef CANInterface_H
#define CANInterface_H

static const uint8_t NODE_ID = 1;

// CANopen COB-IDs for node 2
static const uint32_t COB_SDO_TX = 0x600 + NODE_ID; // master->drive
static const uint32_t _RX = 0x580 + NODE_ID; // drive->master
static const uint32_t COB_HB = 0x700 + NODE_ID;     // heartbeat
static const uint32_t COB_RPDO1 = 0x200 + NODE_ID;  // controlword
static const uint32_t COB_TPDO1 = 0x180 + NODE_ID;  // statusword (usually)

class CANInterface {
    public:
        bool begin();
        bool send(uint32_t id, const uint8_t* data, uint8_t dlc, uint32_t timeoutMs = 50);
        bool receive(twai_message_t& out, uint32_t timeoutMs);
};

#endif