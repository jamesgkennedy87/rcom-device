#include <Arduino.h>

#include <CANInterface.h>

#ifndef CANOpenHeartbeat_H
#define CANOpenHeartbeat_H

class CANOpenHeartbeat {
    public:
        static int last_hb_state;
        static uint32_t last_hb_ms;

        explicit CANOpenHeartbeat(CANInterface& can) : can(can) {}

        bool wait_for_heartbeat(uint32_t timeout_ms = 1000);
        void handle_heartbeat(const twai_message_t& msg);

    private:
        CANInterface& can;
};

#endif