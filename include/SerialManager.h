#ifndef SERIAL_MANAGER_H
#define SERIAL_MANAGER_H

#include <Arduino.h>
#include <ArduinoJson.h>

class SerialManager {
public:
    explicit SerialManager(HardwareSerial& serial, uint32_t baud = 115200);

    void begin();

    // Returns true when a complete newline-terminated JSON line is available.
    bool readLine(char* out, size_t outSize);

    template <typename TJsonDocument>
    void sendJson(const TJsonDocument& doc) {
        serializeJson(doc, _serial);
        _serial.println();
    }

    void sendError(int32_t id, const char* error);
    void sendOk(int32_t id);

private:
    HardwareSerial& _serial;
    uint32_t _baud;

    static constexpr size_t RX_BUFFER_SIZE = 1024;
    char _rxBuffer[RX_BUFFER_SIZE];
    size_t _rxIndex = 0;
};

#endif
