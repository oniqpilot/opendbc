#!/usr/bin/env python3

# Ioniq 9 body, lamp and tire frames on E-CAN that the stock CAN-FD DBC does not describe (display only).
# Mapped on the oniqpilot fork (one Ioniq 9, 2026-12) and checked against its recorded drives. Read by
# opendbc/car/hyundai/ioniq9_body.py with a parser of its own, so these frames never affect CarState.canValid.
# No counter or checksum signal is defined: frames are checked for length and age only.


def generate():
  return {"hyundai_canfd_ioniq9_body.dbc": """
VERSION ""


NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    CAT_DEF_
    CAT_
    FILTER
    BA_DEF_DEF_
    EV_DATA_
    ENVVAR_DATA_
    SGTYPE_
    SGTYPE_VAL_
    BA_DEF_SGTYPE_
    BA_SGTYPE_
    SIG_TYPE_REF_
    VAL_TABLE_
    SIG_GROUP_
    SIG_VALTYPE_
    SIGTYPE_VALTYPE_
    BO_TX_BU_
    BA_DEF_REL_
    BA_REL_
    BA_DEF_DEF_REL_
    BU_SG_REL_
    BU_EV_REL_
    BU_BO_REL_
    SG_MUL_VAL_

BS_:

BU_: XXX

BO_ 373 TCS_BRAKE_LIGHT: 24 XXX
 SG_ BrakeLight : 74|2@1+ (1,0) [0|3] "" XXX

BO_ 928 TPMS: 16 XXX
 SG_ PRESSURE_FL : 39|8@0+ (1,0) [0|255] "" XXX
 SG_ PRESSURE_FR : 47|8@0+ (1,0) [0|255] "" XXX
 SG_ PRESSURE_RL : 55|8@0+ (1,0) [0|255] "" XXX
 SG_ PRESSURE_RR : 63|8@0+ (1,0) [0|255] "" XXX
 SG_ STATUS_TPMS : 66|3@0+ (1,0) [0|3] "" XXX
 SG_ UNIT : 68|2@0+ (1,0) [0|3] "" XXX

BO_ 934 TAILGATE_3A6: 8 XXX
 SG_ TAILGATE_STATE : 44|4@1+ (1,0) [0|15] "" XXX

BO_ 1041 DOORS_LOCKS: 8 XXX
 SG_ UNLOCKED_1 : 22|1@1+ (1,0) [0|1] "" XXX
 SG_ DRIVER_DOOR : 24|1@1+ (1,0) [0|1] "" XXX
 SG_ UNLOCKED_2 : 28|1@1+ (1,0) [0|1] "" XXX
 SG_ UNLOCKED_3 : 30|1@1+ (1,0) [0|1] "" XXX
 SG_ PASSENGER_DOOR : 34|1@0+ (1,0) [0|1] "" XXX
 SG_ DRIVER_REAR_DOOR : 52|1@0+ (1,0) [0|1] "" XXX
 SG_ PASSENGER_REAR_DOOR : 56|1@0+ (1,0) [0|1] "" XXX

BO_ 1042 BRAKE_LIGHT_412: 8 XXX
 SG_ STOP_LAMP : 50|1@1+ (1,0) [0|1] "" XXX

BO_ 1050 HEADLAMP_41A: 8 XXX
 SG_ HEADLAMP_STATE : 40|8@1+ (1,0) [0|255] "" XXX
"""}
