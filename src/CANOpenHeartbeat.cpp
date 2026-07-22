#include <CANOpenHeartbeat.h>

int CANOpenHeartbeat::last_hb_state = -1;
uint32_t CANOpenHeartbeat::last_hb_ms = 0;

bool CANOpenHeartbeat::wait_for_heartbeat(uint32_t timeout_ms) {
    uint32_t start = millis();
    twai_message_t rx;
    while (millis() - start < timeout_ms) {
        if (can.receive(rx, 50)) {
            if (rx.identifier == COB_HB) {
                handle_heartbeat(rx);
                return true;
            }
        }
    }
    return false;
}

void CANOpenHeartbeat::handle_heartbeat(const twai_message_t& msg) {
    if (msg.data_length_code < 1) return;

    last_hb_state = msg.data[0];
    last_hb_ms = millis();
}
