#include <Arduino.h>

#include <structs.h>
#include <CANOpenHeartbeat.h>
#include <CANOpenNMT.h>
#include <CANOpenSDO.h>
#include <CiA402Drive.h>

#ifndef FestoDrive_H
#define FestoDrive_H

constexpr int8_t MODE_PROFILE_POSITION = 1;
constexpr int8_t MODE_PROFILE_VELOCITY = 3;
constexpr int8_t MODE_HOMING           = 6;

constexpr uint16_t OBJ_CONTROLWORD     = 0x6040;
constexpr uint16_t OBJ_STATUSWORD      = 0x6041;
constexpr uint16_t OBJ_MODE            = 0x6060;
constexpr uint16_t OBJ_MODE_DISPLAY    = 0x6061;

constexpr uint16_t OBJ_TARGET_POSITION = 0x607A;
constexpr uint16_t OBJ_POSITION_ACTUAL = 0x6064;
constexpr uint16_t OBJ_POSITION_DEMAND = 0x6062;

constexpr uint16_t OBJ_TARGET_VELOCITY = 0x60FF;
constexpr uint16_t OBJ_VELOCITY_ACTUAL = 0x606C;

constexpr uint16_t OBJ_PROFILE_VELOCITY = 0x6081;
constexpr uint16_t OBJ_PROFILE_ACCEL    = 0x6083;
constexpr uint16_t OBJ_PROFILE_DECEL    = 0x6084;
constexpr uint16_t OBJ_QUICKSTOP_DECEL  = 0x6085;

constexpr uint16_t OBJ_HOMING_METHOD    = 0x6098;
constexpr uint16_t OBJ_HOMING_SPEEDS    = 0x6099;
constexpr uint16_t OBJ_HOMING_ACCEL     = 0x609A;
constexpr uint16_t OBJ_HOME_OFFSET      = 0x607C;
constexpr uint16_t OBJ_HOME_TIMEOUT     = 0x609A;

constexpr uint16_t CW_NEWSET_STARTHOME_IPMODE = 0x0010;
constexpr uint16_t CW_CHANGE_SETPOINT_IMMEDIATELY = 0x0020;
constexpr uint16_t CW_ABSOLUTE_RELATIVE_TOGGLE = 0x0040;
constexpr uint16_t CW_HALT = 0x0100;

class FestoDrive {
    public:
        explicit FestoDrive(CiA402Drive& drive, CANOpenSDO& sdo, CANOpenNMT& nmt, CANOpenHeartbeat& heartbeat, DriveStatus* state) 
            : drive(drive), sdo(sdo), nmt(nmt), heartbeat(heartbeat), _state(state) {}

        // CONTROL
        bool connect();
        bool initialise();

        bool faultReset();
        bool enable();
        bool disable();
        bool quickStop();
        bool stop();
        bool halt();

        bool setMode(int8_t mode);
        bool requireMode(int8_t mode, uint32_t timeoutMs = 10000);

        bool updateStatus();

        bool isFaulted();
        bool isEnabled();
        bool isHomed();
        bool isMoving();

        // Error Handling
        bool readFaultMemory();

        // Homing
        bool setHomingMethod(int8_t method);
        bool setHomingOffset(int32_t offset);
        bool setHomingSpeeds(uint32_t speedSwitch, uint32_t speedZero);
        bool setHomingAcceleration(uint32_t accel);
        bool setHomingTimeout(uint16_t timeoutMs);

        bool configureHoming(HomingConfig& cfg);

        bool startHoming(uint32_t timeoutMs = 10000);
        bool waitForHomingComplete(uint32_t timeoutMs = 10000);

        // Velocity
        bool setTargetVelocity(int32_t velocity);
        bool enableVelocityRamp(int32_t acceleration_pos, int32_t decceleration_pos, int32_t acceleration_neg, int32_t decceleration_neg);
        bool disableVelocityRamp();
        bool setMaxVelocity(uint32_t maxVelocity);
        bool setAcceleration(uint32_t acceleration);
        bool setDecceleration(uint32_t decceleration);
        bool setQuickstopDecceleration(uint32_t decceleration);

        bool configureProfileVelocity(VelocityConfig& cfg);

        bool stopVelocity();

        bool readActualVelocity(int32_t& velocity);
        bool readVelocitySetpoint(int32_t& velocity);

        // Position
        bool setTargetPosition(int32_t position);
        bool setProfileVelocity(uint32_t velocity);
        bool setProfileAcceleration(uint32_t accel);
        bool setProfileDeceleration(uint32_t decel);
        bool setMotionProfileType(int16_t type);
        bool waitSetpointAck(bool expected, uint32_t timeoutMs);

        bool configureProfilePosition(const PositionConfig& cfg);

        bool moveAbsolute(int32_t position);
        bool moveRelative(int32_t delta);

        bool triggerNewSetpoint();
        bool forceNewSetpoint();
        
        bool isTargetReached();
        bool waitForTargetReached(uint32_t timeoutMs);

        bool readActualPosition(int32_t& position);
        bool readPositionSetpoint(int32_t& position);
        bool stopPosition();

    private:
        uint8_t nodeId = NODE_ID;
        CiA402Drive& drive;
        CANOpenSDO& sdo;
        CANOpenNMT& nmt;
        CANOpenHeartbeat& heartbeat;
        DriveStatus* _state;
};

#endif
