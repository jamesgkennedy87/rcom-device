#include <Arduino.h>

#include <CANInterface.h>

#ifndef CANOpenSDO_H
#define CANOpenSDO_H

class CANOpenSDO {
    public:
        explicit CANOpenSDO(CANInterface& can) : can(can) {}

        bool readU8(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t& value);
        bool readI8(uint8_t nodeId, uint16_t index, uint8_t sub, int8_t& value);
        bool readU16(uint8_t nodeId, uint16_t index, uint8_t sub, uint16_t& value);
        bool readI16(uint8_t nodeId, uint16_t index, uint8_t sub, int16_t& value);
        bool readU32(uint8_t nodeId, uint16_t index, uint8_t sub, uint32_t& value);
        bool readI32(uint8_t nodeId, uint16_t index, uint8_t sub, int32_t& value);

        bool writeI8(uint8_t nodeId, uint16_t index, uint8_t sub, int8_t value);
        bool writeU8(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t value);
        bool writeU16(uint8_t nodeId, uint16_t index, uint8_t sub, uint16_t value);
        bool writeI16(uint8_t nodeId, uint16_t index, uint8_t sub, int16_t value);
        bool writeU32(uint8_t nodeId, uint16_t index, uint8_t sub, uint32_t value);
        bool writeI32(uint8_t nodeId, uint16_t index, uint8_t sub, int32_t value);

    private:
        CANInterface& can;
        bool waitForSdoResponse(uint8_t nodeId, twai_message_t& out, uint32_t timeoutMs = 100);
        bool downloadExpedited(uint8_t nodeId, uint16_t index, uint8_t sub, const uint8_t* data, uint8_t size);
        bool uploadExpedited(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t* outData, uint8_t& outSize);
};

#endif