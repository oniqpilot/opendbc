#!/usr/bin/env python3

# CAN-FD front radar object list ("group 2"): 32 slots at 0x3A5-0x3C4, 24 bytes, ~20 Hz, on A-CAN (panda bus 1).
# Layout from the oniqpilot fork (Ioniq 9, MEev 99110-GO000), checked against its recorded drives.
# No counter or checksum signal is defined, so the parser checks timing only.


def generate():
  parts = []
  parts.append("""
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
    """)

  for a in range(0x3a5, 0x3a5 + 32):
    parts.append(f"""
BO_ {a} RADAR_TRACK_{a:x}: 24 RADAR
 SG_ VALID : 25|2@0+ (1,0) [0|3] "" XXX
 SG_ VALID2 : 28|2@0+ (1,0) [0|3] "" XXX
 SG_ PROB : 30|10@1+ (1,0) [0|1023] "" XXX
 SG_ VALID_CNT : 47|8@0+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 63|13@1+ (0.05,0) [0|409.55] "m" XXX
 SG_ LAT_DIST : 76|12@1- (0.05,0) [-102.4|102.35] "m" XXX
 SG_ REL_SPEED : 88|14@1- (0.01,0) [-81.92|81.91] "m/s" XXX
 SG_ IN_MYLANE : 103|2@0+ (1,0) [0|3] "" XXX
 SG_ LAT_SPEED : 104|13@1- (0.01,0) [-40.96|40.95] "m/s" XXX
 SG_ REL_ACCEL : 118|10@1- (0.05,0) [-25.6|25.55] "m/s^2" XXX
    """)

  return {"hyundai_canfd_front_radar.dbc": "".join(parts)}
