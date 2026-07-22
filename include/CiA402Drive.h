#include <Arduino.h>

#include <structs.h>
#include <CANOpenSDO.h>

#ifndef CiA402Drive_H
#define CiA402Drive_H

class CiA402Drive {
    public:
        explicit CiA402Drive(CANOpenSDO& sdo, DriveStatus* state) : sdo(sdo), _state(state) {}

        bool faultReset();
        bool enableOperation();
        bool disableOperation();
        bool quickStop();
        bool shutdown();
        // bool setMode(int8_t mode);
        bool readMode();
        bool readStatusword();

    private:
        uint8_t nodeId = NODE_ID;
        CANOpenSDO& sdo;
        DriveStatus* _state;
};

#endif
