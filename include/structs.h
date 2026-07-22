#include <stdint.h>

#ifndef MOTOR_DATA_H
#define MOTOR_DATA_H

struct DriveStatus {
    uint16_t statusword;
    uint16_t controlword;

    int8_t modeDisplay;

    int32_t targetPosition;
    int32_t positionActual;

    int32_t targetVelocity;
    int32_t velocityActual;

    bool fault;
    bool operationEnabled;
    bool targetReached;
    bool homingAttained;
    bool isMoving;
    bool isRelative;

    uint32_t faultMemory[4];
};

struct PositionConfig {
    uint32_t profileVelocity;
    uint32_t endVelocity;
    uint32_t profileAcceleration;
    uint32_t profileDeceleration;
    int16_t motionProfileType;
};

struct HomingConfig {
    int8_t method;
    int32_t offset;
    uint32_t speedSearchSwitch;
    uint32_t speedSearchZero;
    uint32_t acceleration;
    uint32_t timeoutMs;
};

struct VelocityConfig {
    int32_t setpoint;
    int32_t maxVelocity;
    uint32_t acceleration;
    uint32_t deceleration;
    uint32_t quickStopDeceleration;
};

#endif
