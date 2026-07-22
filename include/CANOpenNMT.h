#include <Arduino.h>

#include <CANInterface.h>

#ifndef CANOpenNMT_H
#define CANOpenNMT_H

class CANOpenNMT {
    public:
        explicit CANOpenNMT(CANInterface& can) : can(can) {}

        bool startNode(uint8_t nodeId);
        bool enterPreOperational(uint8_t nodeId);
        bool resetNode(uint8_t nodeId);
        bool resetCommunication(uint8_t nodeId);

    private:
        CANInterface& can;
};

#endif