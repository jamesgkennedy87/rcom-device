#include <CANInterface.h>

bool CANInterface::begin() {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_4, GPIO_NUM_5, TWAI_MODE_NORMAL);
    twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t e = twai_driver_install(&g, &t, &f);
    if (e != ESP_OK)
        return false;

    e = twai_start();
    if (e != ESP_OK)
        return false;

    // Alerts: bus-off etc.
    e = twai_reconfigure_alerts(
        TWAI_ALERT_BUS_OFF |
            TWAI_ALERT_BUS_RECOVERED |
            TWAI_ALERT_ERR_PASS |
        TWAI_ALERT_ERR_ACTIVE,
        NULL);

    return true;
}

bool CANInterface::send(uint32_t id, const uint8_t* data, uint8_t dlc, uint32_t timeoutMs) {
    twai_message_t msg = {};
    msg.identifier = id;
    msg.flags = TWAI_MSG_FLAG_NONE; // standard frame
    msg.data_length_code = dlc;
    for (int i = 0; i < dlc; i++)
        msg.data[i] = data[i];

    return twai_transmit(&msg, pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}

bool CANInterface::receive(twai_message_t& out, uint32_t timeoutMs) {
    return twai_receive(&out, pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}
