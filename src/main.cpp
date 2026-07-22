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

static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t SERIAL_WAIT_TIMEOUT_MS = 0; // 0 = wait forever for the web app/host.

DriveStatus driveStatus = {};
HomingConfig homingConfig = {23, 0, 100, 10, 1000, 10000};
VelocityConfig velocityConfig = {0, 32768, 10000, 10000, 14100};
PositionConfig positionConfig = {1000, 0, 10000, 10000, 0};


CANInterface can;
CANOpenNMT nmt(can);
CANOpenHeartbeat heartbeat(can);
CANOpenSDO sdo(can);
CiA402Drive drive(sdo, &driveStatus);
FestoDrive festoDrive(drive, sdo, nmt, heartbeat, &driveStatus);
SerialManager serialManager(Serial, SERIAL_BAUD);
CommandManager commandManager(serialManager, festoDrive, sdo, &driveStatus, NODE_ID);

static void waitForSerialConnection() {
  const uint32_t start = millis();

  while (!Serial) {
    delay(10);

    if (SERIAL_WAIT_TIMEOUT_MS > 0 && millis() - start >= SERIAL_WAIT_TIMEOUT_MS) {
      break;
    }
  }
}

static void sendBootEvent(const char* state, bool canReady) {
  StaticJsonDocument<192> event;
  event["id"] = -1;
  event["ok"] = true;
  event["type"] = "boot";
  event["state"] = state;
  event["canReady"] = canReady;
  event["nodeId"] = NODE_ID;
  serialManager.sendJson(event);
}

void setup() {
  serialManager.begin();
  waitForSerialConnection();

  const bool canReady = can.begin();
  sendBootEvent("ready", canReady);
}

void loop() {
  commandManager.poll();
  delay(1);
}
