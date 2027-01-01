from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hands_chime import DoubleChime, HandsChime
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_CARS_VIBRATE, CLUSTER_SOUNDS_4, CanBus, _field, cluster_cars_fault, cluster_warning, double_chime_warns
from opendbc.car.hyundai.lead_smooth import LeadSmooth
from opendbc.car.hyundai.standstill_engage import StandstillEngage
from opendbc.car.hyundai.steer_release import SteerRelease
from opendbc.car.hyundai.steer_yield import SteerYield
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


DISPLAY_ONLY_CAM_ADDRS = (0x161, 0x162, 0x1E0)  # raw bytes for the cluster copies only
# the panda returns openpilot's own frames: + 128 sent to the car, + 192 refused by its safety
ECHO_SENT_BUS, ECHO_REFUSED_BUS = 128, 192
MAX_ECHOES = 64

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0
    self.lead_smooth = LeadSmooth()  # off unless card turns it on with the panda's opt-in
    self.standstill_engage = StandstillEngage()  # off unless card turns it on with the panda's opt-in

    # angle control: the last real MDPS frame and the camera's own LFA_ALT request, for the MDPS copy to the camera, and
    # mdps_pending: a new real MDPS frame (its rx time moved) not yet taken by the controller. CarState only ever sets it, so
    # an update without an apply, or a later update without MDPS, keeps the copy pending; the controller clears it.
    self.mdps_dat = b""
    self.camera_lfa_alt_dat = b""
    self.mdps_ts = 0
    self.mdps_pending = False
    # drive_ts: rx time of the oldest of the newest wheel speed, gear and MDPS frames, ns; 0 until all three came (track_return.py)
    self.drive_ts = 0
    # what the panda did with openpilot's own LFA_ALT commands: (counter, refused), not yet taken by the controller
    self.lfa_alt_echoes: list[tuple[int, bool]] = []
    # angle control: the camera's latest CCNC_0x161, for openpilot's display copy to the cluster, and
    # cluster_pending: a new camera frame not yet copied (set here, cleared by the controller, like mdps_pending)
    self.cluster_dat = b""
    self.cluster_ts = 0
    self.cluster_pending = False
    # the driver's brake made the panda exit controls: a press, or braking while moving, in any frame since the last apply, not
    # only the newest one. Set here, cleared by the controller, like cluster_pending
    self.brake_exit = False
    self.brake_last = False
    self.cluster_cars_dat = b""
    self.cluster_cars_ts = 0
    self.double_chime = DoubleChime()
    self.mdps_steers = False  # angle control: the MDPS says that it follows the request to steer
    self.hands_chime = HandsChime()  # Ioniq 9: when the display copy may silence the camera's bare hands-off chime
    self.lfahda_dat = b""  # openpilot longitudinal: the camera's latest LFAHDA_CLUSTER (0x1E0), which the panda keeps from the car
    self.lfahda_ts = 0

    self.cruise_info = {}
    self.camera_main = False  # the camera's own MAIN, also while cruise is available on a SET / RES press
    self.camera_main_ts = 0  # its last frame

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)
    self.steer_release = SteerRelease()  # angle control: the MDPS let go by itself
    self.steer_yield = SteerYield()  # angle control: openpilot lets go first

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1
    if self.CP.carFingerprint == CAR.HYUNDAI_IONIQ_9:
      # electric parking brake: 1 applied (seen on the Ioniq 9 only; other CAN-FD cars leave parkingBrake unset)
      ret.parkingBrake = cp.vl["TCS"]["ESC_PrkBrkActvSta"] == 1

    ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    braking = [self.brake_last, *(b == 1 for b in cp.vl_all["TCS"]["DriverBraking"])]
    moving = not ret.standstill or any(v > STANDSTILL_THRESHOLD for w in ("FL", "FR", "RL", "RR")
                                       for v in cp.vl_all["WHEEL_SPEEDS"][f"WHL_Spd{w}Val"])
    pressed = any(now and not before for before, now in zip(braking, braking[1:], strict=False))
    self.brake_exit = self.brake_exit or pressed or (any(braking) and moving)
    self.brake_last = braking[-1]

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      # angle-control EPS: the MDPS estimate is what its angle loop tracks (STEERING_SENSORS lags it by ~0.4 deg)
      ret.steeringAngleDeg = cp.vl["MDPS"]["MDPS_EstStrAnglVal"]
    else:
      ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      mdps = cp.vl_all["MDPS"]
      released = self.steer_release.update(mdps["MDPS_ADAS_AciFltSig_Lv2"], mdps["MDPS_StrTqSnsrVal"],
                                           2 in can_parsers[Bus.loopback].vl_all["LFA_ALT"]["ADAS_ActvACILvl2Sta"])
      self.mdps_steers = cp.vl["MDPS"]["MDPS_ADASAciActvSta_Lv2"] == 2
      ret.steerFaultTemporary = ret.steerFaultTemporary or released
      ret.steerFaultPermanent = self.steer_release.stuck
      # the steering only: openpilot stays on (car_events.py)
      ret.steeringDisengage = self.steer_yield.update(mdps["MDPS_StrTqSnsrVal"], can_parsers[Bus.loopback].vl_all["LFA_ALT"]["ADAS_ActvACILvl2Sta"],
                                                      self.steer_release.enabled)
      # raw frames for the MDPS copy to the camera (and whether a new MDPS frame awaits it); LFA_ALT is
      # registered at nan frequency (see get_can_parsers_canfd) so a missing/stale camera request never invalidates
      # CarState.canValid — the panda refuses a copy on a stale request.
      mdps_state = cp.message_states[0xEA]
      camera_lfa_alt_state = cp_cam.message_states[0xCB]
      self.mdps_dat = mdps_state.dat
      self.camera_lfa_alt_dat = camera_lfa_alt_state.dat
      mdps_ts = mdps_state.timestamps[-1] if mdps_state.timestamps else 0
      if mdps_ts != self.mdps_ts:
        self.mdps_pending = True  # a camera-only update leaves the cached frame, and the pending flag, as they are
      self.mdps_ts = mdps_ts
      self.drive_ts = min(mdps_ts, cp.ts_nanos["WHEEL_SPEEDS"]["WHL_SpdFLVal"], cp.ts_nanos[self.gear_msg_canfd]["GEAR"])

      for bus, refused in ((Bus.loopback, False), (Bus.alt, True)):
        self.lfa_alt_echoes += [(int(counter), refused) for counter in can_parsers[bus].vl_all["LFA_ALT"]["COUNTER"]]
      self.lfa_alt_echoes = self.lfa_alt_echoes[-MAX_ECHOES:]  # nobody takes them before the controller runs

    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      cluster_state = cp_cam.message_states[0x161]
      self.cluster_dat = cluster_state.dat
      cluster_ts = cluster_state.timestamps[-1] if cluster_state.timestamps else 0
      new_cluster = cluster_ts != self.cluster_ts
      if new_cluster:
        self.cluster_pending = True
      self.cluster_ts = cluster_ts
      if self.CP.carFingerprint == CAR.HYUNDAI_IONIQ_9:
        cars_state = cp_cam.message_states[0x162]
        self.cluster_cars_dat = cars_state.dat
        self.cluster_cars_ts = cars_state.timestamps[-1] if cars_state.timestamps else 0
        touch_state = cp.message_states[0x2AF]
        self.hands_chime.touch.update(touch_state.dat, len(cp.vl_all["HOD_FD_01_100ms"]["HOD_Dir_Status"]),
                                      touch_state.timestamps[-1] if touch_state.timestamps else 0)
        cam = cp_cam.vl_all["CCNC_0x161"]
        new = len(cam["COUNTER"])
        self.hands_chime.update(cam, list(cluster_state.timestamps)[-new:] if new else [], cluster_cars_fault(self.cluster_cars_dat),
                                self.cluster_cars_ts)
      if new_cluster:
        self.double_chime.update(_field(self.cluster_dat, CLUSTER_SOUNDS_4) != 0,
                                 double_chime_warns(self.cluster_dat) or _field(self.cluster_cars_dat, CLUSTER_CARS_VIBRATE) != 0, cluster_ts)
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL and self.CP.openpilotLongitudinalControl:
      lfahda_state = cp_cam.message_states[0x1E0]
      self.lfahda_dat = lfahda_state.dat
      self.lfahda_ts = lfahda_state.timestamps[-1] if lfahda_state.timestamps else 0

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.carFingerprint in (CAR.HYUNDAI_KONA_EV_2ND_GEN, CAR.HYUNDAI_IONIQ_9):
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS"][left_blinker_sig],
                                                                      cp.vl["BLINKERS"][right_blinker_sig])
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & HyundaiFlags.ANGLE_CONTROL else cp
      ret.leftBlindspot = bool(cp_bsm.vl["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
      ret.rightBlindspot = bool(cp_bsm.vl["ADAS_CMD_50_50ms"]["BCW_RtIndSta"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl and self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      # the camera keeps its own SCC and MAIN: it boots with MAIN off and turns it on at the driver's MAIN press. The panda
      # allows controls only while the camera's MAIN is on (hyundai_canfd.h), so cruise is available only then (registered
      # at its rate: a missing or stale camera SCC_CONTROL invalidates canValid)
      self.camera_main = cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
      main_times = cp_cam.message_states[0x1A0].timestamps
      self.camera_main_ts = main_times[-1] if main_times else 0
      ret.cruiseState.available = ret.cruiseState.available and self.camera_main
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    if self.lead_smooth.enabled:
      cars = cp_cam.vl_all["CCNC_0x162"]
      codes = cars["LEAD"]
      self.lead_smooth.update(codes, cars["LEAD_DISTANCE"], list(cp_cam.message_states[0x162].timestamps)[-len(codes):] if codes else [],
                              ret.vEgoRaw, len(cp_cam.vl_all["CCNC_0x161"]["COUNTER"]) > 1 or
                              cluster_warning(self.cluster_dat, self.cluster_cars_dat), self.cluster_ts)
    if self.standstill_engage.enabled:
      # SET / RES: the panda enters controls with the camera's MAIN off, so cruise is available with it
      blocked = ret.doorOpen or ret.seatbeltUnlatched or ret.gearShifter != structs.CarState.GearShifter.drive
      if self.standstill_engage.update_can(cp, cp_cam, blocked):
        ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
      elif self.standstill_engage.refused:
        ret.cruiseState.available = False
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    button_events = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                     *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                     *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]
    ret.buttonEvents = self.standstill_engage.button_events(button_events) if self.standstill_engage.enabled else button_events

    ret.blockPcmEnable = not self.recent_button_interaction()

    return ret

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    if CP.flags & HyundaiFlags.ANGLE_CONTROL and CP.carFingerprint == CAR.HYUNDAI_IONIQ_9:
      # the wheel's touch sensor, for hands_chime.py only; nan frequency: missing or stale it never invalidates canValid
      msgs += [("HOD_FD_01_100ms", float("nan"))]
    cam_msgs = []
    if CP.flags & HyundaiFlags.ANGLE_CONTROL:
      # the camera's own angle-control request, mirrored into the MDPS copy. Parsed for its raw bytes only
      # (message_states[0xCB].dat); nan frequency marks it ignore_alive so a missing/stale camera request never
      # invalidates CarState.canValid.
      cam_msgs += [("LFA_ALT", float("nan"))]
      # the camera's cluster frame, copied with openpilot's LFA state (and set speed with openpilot longitudinal); raw bytes
      # only; nan frequency: a missing or stale frame never invalidates canValid, the panda then forwards the camera's own
      cam_msgs += [("CCNC_0x161", float("nan"))]
      if CP.carFingerprint == CAR.HYUNDAI_IONIQ_9:
        cam_msgs += [("CCNC_0x162", float("nan"))]
      if CP.openpilotLongitudinalControl:
        cam_msgs += [("SCC_CONTROL", 50)]  # the camera's own SCC: its MAIN gates openpilot longitudinal
        cam_msgs += [("LFAHDA_CLUSTER", float("nan"))]
    cp_cam = CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CanBus(CP).CAM)
    # display only: their rolling counter is not checked either, so a camera that repeats or skips one never makes CarState
    # CAN-invalid (canValid counts every parsed message's counter). The checksum still is, and the panda compares every copy
    # with the camera frame it follows, counter included
    for addr in DISPLAY_ONLY_CAM_ADDRS:
      if addr in cp_cam.message_states:
        cp_cam.message_states[addr].ignore_counter = True
    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: cp_cam,
    }
    if CP.flags & HyundaiFlags.ANGLE_CONTROL:
      # the panda's echo of openpilot's own LFA_ALT, sent (loopback) and refused (alt). Neither ever makes CarState invalid:
      # nan frequency, and the counter skips the commands of the other list
      for bus, offset in ((Bus.loopback, ECHO_SENT_BUS), (Bus.alt, ECHO_REFUSED_BUS)):
        parsers[bus] = CANParser(DBC[CP.carFingerprint][Bus.pt], [("LFA_ALT", float("nan"))], CanBus(CP).ECAN + offset)
        parsers[bus].message_states[0xCB].ignore_counter = True
    return parsers

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
