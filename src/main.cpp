#include <Arduino.h>
#include <ArduinoJson.h>

#include <structs.h>
#include <CANInterface.h>
#include <CANOpenNMT.h>
#include <CANOpenHeartbeat.h>
#include <CANOpenSDO.h>
#include <CiA402Drive.h>
#include <FestoDrive.h>
#include <SerialManager.h>
#include <CommandManager.h>

#include "IMotorRpmSink.h"
#include "CurrentRcomMotorRpmSink.h"
#include "ExternalRpmCommandAdapter.h"

static constexpr uint32_t USB_SERIAL_BAUD = 115200;
static constexpr uint32_t BRIDGE_UART_BAUD = 921600;
static constexpr int BRIDGE_UART_RX_PIN = 18;
static constexpr int BRIDGE_UART_TX_PIN = 17;

DriveStatus driveStatus = {};

CANInterface can;
CANOpenNMT nmt(can);
CANOpenHeartbeat heartbeat(can);
CANOpenSDO sdo(can);
CiA402Drive drive(sdo, &driveStatus);
FestoDrive festoDrive(drive, sdo, nmt, heartbeat, &driveStatus);

// Preserve Conor's original USB serial command surface.
SerialManager serialManager(Serial, USB_SERIAL_BAUD);
CommandManager commandManager(
    serialManager,
    festoDrive,
    sdo,
    &driveStatus,
    NODE_ID
);

// Add a second, narrow UART command surface for external RPM only.
HardwareSerial bridgeUart(1);
SerialManager bridgeSerial(bridgeUart, BRIDGE_UART_BAUD);
CurrentRcomMotorRpmSink motorRpmSink(festoDrive, sdo, &driveStatus, NODE_ID);
ExternalRpmCommandAdapter externalRpmAdapter(
    bridgeSerial,
    motorRpmSink
);

static void sendBootEvent(bool canReady) {
    StaticJsonDocument<384> event;
    event["id"] = -1;
    event["ok"] = true;
    event["type"] = "boot";
    event["state"] = "ready";
    event["canReady"] = canReady;
    event["nodeId"] = NODE_ID;
    event["architecture"] =
        "clean_conor_baseline_plus_external_rpm_uart_v21_1";
    event["motorApiOwner"] = "conor_usb_stack";
    event["opticalRole"] = "external_rpm_only";
    event["bridgeUartBaud"] = BRIDGE_UART_BAUD;
    event["bridgeRxPin"] = BRIDGE_UART_RX_PIN;
    event["bridgeTxPin"] = BRIDGE_UART_TX_PIN;
    serialManager.sendJson(event);
}

void setup() {
    // Do not block waiting for a USB host. The gateway UART must operate
    // headlessly after power-up.
    serialManager.begin();

    bridgeUart.setRxBufferSize(4096);
    bridgeUart.begin(
        BRIDGE_UART_BAUD,
        SERIAL_8N1,
        BRIDGE_UART_RX_PIN,
        BRIDGE_UART_TX_PIN
    );

    MotorRpmSinkConfig config = motorRpmSink.config();
    config.unitsPerRpm = 100.0f;
    config.maxAbsRpm = 1600.0f;
    config.requireOperationEnabled = true;
    config.requireMode3 = true;
    config.requireHomed = false;
    config.statusRefreshPeriodMs = 250;
    config.statusMaxAgeMs = 750;
    motorRpmSink.setConfig(config);

    const bool canReady = can.begin();
    sendBootEvent(canReady);
}

void loop() {
    // Both surfaces run in one Arduino task, keeping all CAN/SDO access
    // serialized. The UART adapter can only set a velocity target or zero.
    commandManager.poll();
    externalRpmAdapter.poll();
    externalRpmAdapter.tick();
    delay(1);
}
