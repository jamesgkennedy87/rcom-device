#include "SerialManager.h"

SerialManager::SerialManager(HardwareSerial& serial, uint32_t baud)
    : _serial(serial), _baud(baud) {}

void SerialManager::begin() {
    _serial.begin(_baud);
}

bool SerialManager::readLine(char* out, size_t outSize) {
    while (_serial.available() > 0) {
        char c = static_cast<char>(_serial.read());

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            _rxBuffer[_rxIndex] = '\0';

            if (_rxIndex == 0) {
                return false;
            }

            strncpy(out, _rxBuffer, outSize - 1);
            out[outSize - 1] = '\0';
            _rxIndex = 0;
            return true;
        }

        if (_rxIndex < RX_BUFFER_SIZE - 1) {
            _rxBuffer[_rxIndex++] = c;
        } else {
            // Incoming command too long. Drop it and resync on next line.
            _rxIndex = 0;
        }
    }

    return false;
}

void SerialManager::sendError(int32_t id, const char* error) {
    StaticJsonDocument<192> doc;
    doc["id"] = id;
    doc["ok"] = false;
    doc["error"] = error;
    sendJson(doc);
}

void SerialManager::sendOk(int32_t id) {
    StaticJsonDocument<128> doc;
    doc["id"] = id;
    doc["ok"] = true;
    sendJson(doc);
}
