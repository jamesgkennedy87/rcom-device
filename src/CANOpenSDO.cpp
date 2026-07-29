#include <CANOpenSDO.h>

// PRIVATE

bool CANOpenSDO::waitForSdoResponse(uint8_t nodeId, twai_message_t& out, uint32_t timeoutMs) {
    const uint32_t expectedId = 0x580 + nodeId;
    const uint32_t start = millis();
    
    while ((millis() - start) < timeoutMs) {
        twai_message_t msg;

        if (!can.receive(msg, 5)) {
            continue;
        }

        if (msg.extd || msg.rtr) {
            continue;
        }

        if (msg.identifier == expectedId) {
            out = msg;
            return true;
        }
    }

    return false;
}

bool CANOpenSDO::downloadExpedited(uint8_t nodeId, uint16_t index, uint8_t sub, const uint8_t* data, uint8_t size) {
    if (size != 1 && size != 2 && size != 4) return false;

    uint8_t frame[8] = {0};

    switch (size) {
        case 1:
            frame[0] = 0x2F; break;
        case 2:
            frame[0] = 0x2B; break;
        case 4:
            frame[0] = 0x23; break;
    }

    frame[1] = index & 0xFF;
    frame[2] = (index >> 8) & 0xFF;
    frame[3] = sub;

    for (uint8_t i = 0; i < size; i++) {
        frame[4+i] = data[i];
    }

    if (!can.send(0x600 + nodeId, frame, 8)) return false;

    twai_message_t resp;
    if (!waitForSdoResponse(nodeId, resp)) return false;

    if (resp.data_length_code != 8) return false;

    if (resp.data[0] == 0x60 &&
        resp.data[1] == frame[1] &&
        resp.data[2] == frame[2] &&
        resp.data[3] == frame[3]) {
        return true;
    }

    return false;
}

bool CANOpenSDO::uploadExpedited(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t* outData, uint8_t& outSize) {
    uint8_t frame[8] = {0};

    frame[0] = 0x40; // Initiate upload request
    frame[1] = index & 0xFF;
    frame[2] = (index >> 8) & 0xFF;
    frame[3] = sub;

    if (!can.send(0x600 + nodeId, frame, 8)) return false;

    twai_message_t resp;
    if (!waitForSdoResponse(nodeId, resp)) return false;

    if (resp.data_length_code != 8) return false;

    if (resp.data[0] == 0x80) {
        return false;
    }

    if ((resp.data[0] & 0x43) != 0x43) {
        return false;
    }

    uint8_t n = (resp.data[0] >> 2) & 0x03; // number of unused bytes
    outSize = 4 - n;

    if (outSize != 1 && outSize != 2 && outSize != 4) return false;

    for (uint8_t i = 0; i < outSize; i++) {
        outData[i] = resp.data[4 + i];
    }

    return true;
}
// //
// // PUBLIC
// //

// READS - UNSIGNED

bool CANOpenSDO::readU8(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t& value) {
    uint8_t data[4] = {0};
    uint8_t size = 0;

    if (!uploadExpedited(nodeId, index, sub, data, size)) return false;
    if (size != 1) return false;

    value = data[0];
    return true;
}

bool CANOpenSDO::readU16(uint8_t nodeId, uint16_t index, uint8_t sub, uint16_t& value) {
    uint8_t data[4] = {0};
    uint8_t size = 0;

    if (!uploadExpedited(nodeId, index, sub, data, size)) return false;
    if (size != 2) return false;

    value = static_cast<uint16_t>(data[0]) |
        (static_cast<uint16_t>(data[1]) << 8);
    return true;
}

bool CANOpenSDO::readU32(uint8_t nodeId, uint16_t index, uint8_t sub, uint32_t& value) {
    uint8_t data[4] = {0};
    uint8_t size = 0;

    if (!uploadExpedited(nodeId, index, sub, data, size)) return false;
    if (size != 4) return false;

    value = static_cast<uint32_t>(data[0]) |
        (static_cast<uint32_t>(data[1]) << 8) |
        (static_cast<uint32_t>(data[2]) << 16) |
        (static_cast<uint32_t>(data[3]) << 24);
    return true;
}

// READS - SIGNED

bool CANOpenSDO::readI8(uint8_t nodeId, uint16_t index, uint8_t sub, int8_t& value) {
    uint8_t raw;
    if (!readU8(nodeId, index, sub, raw)) return false;
    value = static_cast<int8_t>(raw);
    return true;
}

bool CANOpenSDO::readI16(uint8_t nodeId, uint16_t index, uint8_t sub, int16_t& value) {
    uint16_t raw;
    if (!readU16(nodeId, index, sub, raw)) return false;
    value = static_cast<int16_t>(raw);
    return true;
}

bool CANOpenSDO::readI32(uint8_t nodeId, uint16_t index, uint8_t sub, int32_t& value) {
    uint32_t raw;
    if (!readU32(nodeId, index, sub, raw)) return false;
    value = static_cast<int32_t>(raw);
    return true;
}

// WRITES - UNSIGNED

bool CANOpenSDO::writeU8(uint8_t nodeId, uint16_t index, uint8_t sub, uint8_t value) {
    uint8_t data[1] = {value};
    return downloadExpedited(nodeId, index, sub, data, 1);
}

bool CANOpenSDO::writeU16(uint8_t nodeId, uint16_t index, uint8_t sub, uint16_t value) {
    uint8_t data[2] = {value & 0xFF, (value >> 8) & 0xFF};
    return downloadExpedited(nodeId, index, sub, data, 2);
}

bool CANOpenSDO::writeU32(uint8_t nodeId, uint16_t index, uint8_t sub, uint32_t value) {
    uint8_t data[4] = {
        value & 0xFF,
        (value >> 8) & 0xFF,
        (value >> 16) & 0xFF,
        (value >> 24) & 0xFF
    };
    return downloadExpedited(nodeId, index, sub, data, 4);
}

// WRITES - SIGNED

bool CANOpenSDO::writeI8(uint8_t nodeId, uint16_t index, uint8_t sub, int8_t value) {
    return writeU8(nodeId, index, sub, static_cast<uint8_t>(value));
}

bool CANOpenSDO::writeI16(uint8_t nodeId, uint16_t index, uint8_t sub, int16_t value) {
    return writeU16(nodeId, index, sub, static_cast<uint16_t>(value));
}

bool CANOpenSDO::writeI32(uint8_t nodeId, uint16_t index, uint8_t sub, int32_t value) {
    return writeU32(nodeId, index, sub, static_cast<uint32_t>(value));
}