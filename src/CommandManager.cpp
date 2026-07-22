#include "CommandManager.h"

CommandManager::CommandManager(SerialManager& serial, FestoDrive& drive, CANOpenSDO& sdo, DriveStatus* state, uint8_t nodeId)
    : _serial(serial), _drive(drive), _sdo(sdo), _state(state), _nodeId(nodeId) {}

void CommandManager::poll() {
    if (_serial.readLine(_line, LINE_BUFFER_SIZE)) {
        handleLine(_line);
    }
}

void CommandManager::handleLine(const char* line) {
    StaticJsonDocument<512> req;
    DeserializationError err = deserializeJson(req, line);

    if (err) {
        _serial.sendError(-1, "json_parse_error");
        return;
    }

    dispatch(req);
}

void CommandManager::dispatch(JsonDocument& req) {
    int32_t id = req["id"] | -1;
    const char* cmd = req["cmd"] | "";

    if (strcmp(cmd, "ping") == 0) {
        StaticJsonDocument<128> res;
        res["id"] = id;
        res["ok"] = true;
        res["type"] = "pong";
        _serial.sendJson(res);
    }
    else if (strcmp(cmd, "connect") == 0) {
        sendBoolResult(id, _drive.connect(), "connect_failed");
    }
    else if (strcmp(cmd, "initialise") == 0 || strcmp(cmd, "init") == 0) {
        sendBoolResult(id, _drive.initialise(), "initialise_failed");
    }
    else if (strcmp(cmd, "fault_reset") == 0) {
        sendBoolResult(id, _drive.faultReset(), "fault_reset_failed");
    }
    else if (strcmp(cmd, "enable") == 0) {
        sendBoolResult(id, _drive.enable(), "enable_failed");
    }
    else if (strcmp(cmd, "disable") == 0) {
        sendBoolResult(id, _drive.disable(), "disable_failed");
    }
    else if (strcmp(cmd, "quick_stop") == 0) {
        sendBoolResult(id, _drive.quickStop(), "quick_stop_failed");
    }
    else if (strcmp(cmd, "stop") == 0) {
        sendBoolResult(id, _drive.stop(), "stop_failed");
    }
    else if (strcmp(cmd, "halt") == 0) {
        sendBoolResult(id, _drive.halt(), "halt_failed");
    }
    else if (strcmp(cmd, "set_mode") == 0) {
        int8_t mode;
        if (req["mode"].is<const char*>()) {
            mode = modeFromString(req["mode"] | "");
        } else {
            mode = req["mode"] | 0;
        }
        if (mode == 0) {
            _serial.sendError(id, "invalid_mode");
            return;
        }
        sendBoolResult(id, _drive.requireMode(mode), "set_mode_failed");
    }
    else if (strcmp(cmd, "update_status") == 0) {
        sendBoolResult(id, _drive.updateStatus(), "update_status_failed");
    }
    else if (strcmp(cmd, "get_status") == 0) {
        sendStatus(id);
    }
    else if (strcmp(cmd, "read_fault_memory") == 0 || strcmp(cmd, "get_errors") == 0) {
        if (!_drive.readFaultMemory()) {
            _serial.sendError(id, "read_fault_memory_failed");
            return;
        }
        sendFaultMemory(id);
    }
    else if (strcmp(cmd, "configure_homing") == 0) {
        HomingConfig cfg;
        cfg.method = req["method"] | 0;
        cfg.offset = req["offset"] | 0;
        cfg.speedSearchSwitch = req["speedSearchSwitch"] | 0;
        cfg.speedSearchZero = req["speedSearchZero"] | 0;
        cfg.acceleration = req["acceleration"] | 0;
        cfg.timeoutMs = req["timeoutMs"] | 10000;
        sendBoolResult(id, _drive.configureHoming(cfg), "configure_homing_failed");
    }
    else if (strcmp(cmd, "home") == 0 || strcmp(cmd, "start_homing") == 0) {
        uint32_t timeoutMs = req["timeoutMs"] | 10000;
        sendBoolResult(id, _drive.startHoming(10000), "homing_failed");
    }
    else if (strcmp(cmd, "configure_velocity") == 0) {
        VelocityConfig cfg;
        cfg.setpoint = req["setpoint"] | 0;
        cfg.maxVelocity = req["maxVelocity"] | 0;
        cfg.acceleration = req["acceleration"] | 0;
        cfg.deceleration = req["deceleration"] | 0;
        cfg.quickStopDeceleration = req["quickStopDeceleration"] | 0;
        sendBoolResult(id, _drive.configureProfileVelocity(cfg), "configure_velocity_failed");
    }
    else if (strcmp(cmd, "set_velocity") == 0 || strcmp(cmd, "start_velocity") == 0) {
        int32_t velocity = req["value"] | req["velocity"] | 0;
        sendBoolResult(id, _drive.setTargetVelocity(velocity), "set_velocity_failed");
    }
    else if (strcmp(cmd, "stop_velocity") == 0) {
        sendBoolResult(id, _drive.stopVelocity(), "stop_velocity_failed");
    }
    else if (strcmp(cmd, "configure_position") == 0) {
        PositionConfig cfg;
        cfg.profileVelocity = req["profileVelocity"] | 0;
        cfg.profileAcceleration = req["profileAcceleration"] | 0;
        cfg.profileDeceleration = req["profileDeceleration"] | 0;
        cfg.motionProfileType = req["motionProfileType"] | 0;
        sendBoolResult(id, _drive.configureProfilePosition(cfg), "configure_position_failed");
    }
    else if (strcmp(cmd, "move_abs") == 0) {
        int32_t position = req["position"] | 0;
        bool ok = _drive.moveAbsolute(position) && _drive.triggerNewSetpoint();
        sendBoolResult(id, ok, "move_abs_failed");
    }
    else if (strcmp(cmd, "move_rel") == 0) {
        int32_t delta = req["delta"] | 0;
        bool ok = _drive.moveRelative(delta) && _drive.triggerNewSetpoint();
        sendBoolResult(id, ok, "move_rel_failed");
    }
    else if (strcmp(cmd, "trigger_new_setpoint") == 0) {
        sendBoolResult(id, _drive.triggerNewSetpoint(), "trigger_new_setpoint_failed");
    }
    else if (strcmp(cmd, "force_new_setpoint") == 0) {
        sendBoolResult(id, _drive.forceNewSetpoint(), "force_new_setpoint_failed");
    }
    else if (strcmp(cmd, "wait_target") == 0) {
        uint32_t timeoutMs = req["timeoutMs"] | 10000;
        sendBoolResult(id, _drive.waitForTargetReached(timeoutMs), "target_timeout");
    }
    else if (strcmp(cmd, "sdo_read") == 0) {
        handleSdoRead(id, req);
    }
    else if (strcmp(cmd, "sdo_write") == 0) {
        handleSdoWrite(id, req);
    }
    else {
        _serial.sendError(id, "unknown_command");
    }
}

void CommandManager::sendBoolResult(int32_t id, bool ok, const char* errorIfFalse) {
    if (ok) {
        _serial.sendOk(id);
    } else {
        _serial.sendError(id, errorIfFalse);
    }
}

void CommandManager::sendStatus(int32_t id) {
    _drive.updateStatus();

    StaticJsonDocument<512> res;
    res["id"] = id;
    res["ok"] = true;
    res["type"] = "status";

    if (_state != nullptr) {
        res["statusword"] = _state->statusword;
        res["controlword"] = _state->controlword;
        res["modeDisplay"] = _state->modeDisplay;
        res["fault"] = _drive.isFaulted();
        res["enabled"] = _drive.isEnabled();
        res["homed"] = _drive.isHomed();
        res["moving"] = _drive.isMoving();
        res["targetReached"] = _state->targetReached;
        res["positionActual"] = _state->positionActual;
        res["targetPosition"] = _state->targetPosition;
        res["velocityActual"] = _state->velocityActual;
        res["targetVelocity"] = _state->targetVelocity;
    }

    _serial.sendJson(res);
}

void CommandManager::sendFaultMemory(int32_t id) {
    StaticJsonDocument<512> res;
    res["id"] = id;
    res["ok"] = true;
    res["type"] = "fault_memory";

    JsonArray faults = res.createNestedArray("faults");
    if (_state != nullptr) {
        // Your current readFaultMemory() reads four entries.
        for (uint8_t i = 0; i < 4; i++) {
            faults.add(_state->faultMemory[i]);
        }
    }

    _serial.sendJson(res);
}

void CommandManager::handleSdoRead(int32_t id, JsonDocument& req) {
    uint16_t index = parseIndex(req["index"]);
    uint8_t sub = req["sub"] | 0;
    const char* type = req["type"] | "u32";

    StaticJsonDocument<256> res;
    res["id"] = id;
    res["ok"] = true;
    res["index"] = index;
    res["sub"] = sub;
    res["type"] = type;

    bool ok = false;

    if (strcmp(type, "u8") == 0) {
        uint8_t value;
        ok = _sdo.readU8(_nodeId, index, sub, value);
        res["value"] = value;
    } else if (strcmp(type, "i8") == 0) {
        int8_t value;
        ok = _sdo.readI8(_nodeId, index, sub, value);
        res["value"] = value;
    } else if (strcmp(type, "u16") == 0) {
        uint16_t value;
        ok = _sdo.readU16(_nodeId, index, sub, value);
        res["value"] = value;
    } else if (strcmp(type, "i16") == 0) {
        int16_t value;
        ok = _sdo.readI16(_nodeId, index, sub, value);
        res["value"] = value;
    } else if (strcmp(type, "u32") == 0) {
        uint32_t value;
        ok = _sdo.readU32(_nodeId, index, sub, value);
        res["value"] = value;
    } else if (strcmp(type, "i32") == 0) {
        int32_t value;
        ok = _sdo.readI32(_nodeId, index, sub, value);
        res["value"] = value;
    } else {
        _serial.sendError(id, "invalid_sdo_type");
        return;
    }

    if (!ok) {
        _serial.sendError(id, "sdo_read_failed");
        return;
    }

    _serial.sendJson(res);
}

void CommandManager::handleSdoWrite(int32_t id, JsonDocument& req) {
    uint16_t index = parseIndex(req["index"]);
    uint8_t sub = req["sub"] | 0;
    const char* type = req["type"] | "u32";

    bool ok = false;

    if (strcmp(type, "u8") == 0) {
        ok = _sdo.writeU8(_nodeId, index, sub, static_cast<uint8_t>(req["value"] | 0));
    } else if (strcmp(type, "i8") == 0) {
        ok = _sdo.writeI8(_nodeId, index, sub, static_cast<int8_t>(req["value"] | 0));
    } else if (strcmp(type, "u16") == 0) {
        ok = _sdo.writeU16(_nodeId, index, sub, static_cast<uint16_t>(req["value"] | 0));
    } else if (strcmp(type, "i16") == 0) {
        ok = _sdo.writeI16(_nodeId, index, sub, static_cast<int16_t>(req["value"] | 0));
    } else if (strcmp(type, "u32") == 0) {
        ok = _sdo.writeU32(_nodeId, index, sub, static_cast<uint32_t>(req["value"] | 0));
    } else if (strcmp(type, "i32") == 0) {
        ok = _sdo.writeI32(_nodeId, index, sub, static_cast<int32_t>(req["value"] | 0));
    } else {
        _serial.sendError(id, "invalid_sdo_type");
        return;
    }

    sendBoolResult(id, ok, "sdo_write_failed");
}

uint16_t CommandManager::parseIndex(JsonVariantConst v) {
    if (v.is<const char*>()) {
        return static_cast<uint16_t>(strtoul(v.as<const char*>(), nullptr, 16));
    }
    return static_cast<uint16_t>(v.as<uint16_t>());
}

int8_t CommandManager::modeFromString(const char* mode) {
    if (strcmp(mode, "profile_position") == 0 || strcmp(mode, "position") == 0) return MODE_PROFILE_POSITION;
    if (strcmp(mode, "profile_velocity") == 0 || strcmp(mode, "velocity") == 0) return MODE_PROFILE_VELOCITY;
    if (strcmp(mode, "homing") == 0) return MODE_HOMING;
    return 0;
}
