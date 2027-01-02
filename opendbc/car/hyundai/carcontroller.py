import math

import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.angle_echo import AngleEcho
from opendbc.car.hyundai.cruise_icon import CruiseIcon
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.hda_main import HdaMain
from opendbc.car.hyundai.lfa_cancel import STOPPED_SPEED, LfaCancel
from opendbc.car.hyundai.smooth_stop import SmoothStop
from opendbc.car.hyundai.standstill_steer_test import StandstillSteerTest
from opendbc.car.hyundai.steady_hand import SteadyHand
from opendbc.car.hyundai.steer_watch import SteerWatch
from opendbc.car.hyundai.track_return import AHEAD, HOLD_FRAMES, JERK, SPEED, TrackReturn
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags, Buttons, CarControllerParams, CAR
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel


def packed_angle(angle):
  """The angle as the CAN packer sends it (opendbc/can/packer.py: floor(value / factor + 0.5), factor 0.1: halves toward +inf,
  not Python round()'s ties-to-even), in degrees."""
  return math.floor(angle / 0.1 + 0.5) * 0.1


VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# On some HKG CAN and CAN FD non-CANFD_ALT_BUTTONS, the cancel button (CF_Clu_CruiseSwState / CRUISE_BUTTONS = 4) is
# a pause/resume toggle, not a dedicated cancel. Firing it mid-brake inadvertently can cause a re-enable attempt
# and triggers the "SCC Conditions Not Met" alert. Delaying the button send lets factory SCC disengage
# naturally on brake press. We send ~100 ms later if it fails to do so, or if we want to cancel for another reason.
CANCEL_BUTTON_DELAY_FRAMES = 10

# angle steering with openpilot longitudinal: LFAHDA_CLUSTER is the camera's own frame when one arrived this recently (20 Hz),
# else the zero frame
LFAHDA_FRESH_FRAMES = 20
BRAKE_EXIT_FRAMES = 20  # CC, a few loops old, shows the disengagement well before this after a brake press
V_CRUISE_UNSET_KPH = 255  # openpilot's vCruiseCluster when no set speed is chosen


def get_safety_CP():
  # the panda checks every angle car with the HYUNDAI_IONIQ_9 vehicle model (steer_angle_cmd_checks_vm)
  from opendbc.car.hyundai.interface import CarInterface
  return CarInterface.get_non_essential_params(CAR.HYUNDAI_IONIQ_9)


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0
    self.accel_recovering = True  # angle cars: aReqValue climbs back from 0 (start, re-engage, after gas)
    self.smooth_stop = SmoothStop()  # oniq: CAN FD openpilot long only; card sets .enabled from OniqSmoothStop (default on)
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.cancel_counter = 0
    self.spas_blink_last = 0
    self.lat_active_sent = False  # angle cars: LFA_ALT requested steering (level 2) this frame
    self.cluster_cars_ts = 0
    self.driver_watched = True  # openpilot's own driver monitoring runs: card clears it while it does not, and the car's own prompts show
    self.driver_attentive = False  # openpilot's driver monitoring is on and sees the driver look ahead: card, only with the panda's opt-in
    self.hands_chime_sounds = False  # the camera's bare hands-off chime sounds while engaged, no hand on the wheel read: for card's message
    self.lca_icon = False  # the lane change icons in the CCNC_0x161 copy: card turns them on with the panda's opt-in
    self.lca_gray = (True, True)  # left, right: card says where no lane change would start now
    self.hide_hda_off = self.hide_press_ok = False  # the camera's HDA off message and its text asking for OK: card, with the panda's opt-ins
    self.hda_main = HdaMain()  # asks the panda to press the camera's MAIN on: card turns it on with the panda's opt-in
    self.brake_exit_frame = -BRAKE_EXIT_FRAMES - 1  # the last frame with CarState's brake_exit
    self.cruise_icon = CruiseIcon()  # the cruise icon in the CCNC_0x161 copy while the camera's MAIN is off
    self.cluster_copy_armed = False  # the last CCNC_0x161 copy went while the panda may allow controls: it may block the next
    self.lfahda_ts = 0     # the camera's last LFAHDA_CLUSTER seen, and the frame it was new on
    self.lfahda_frame = -LFAHDA_FRESH_FRAMES

    self.angle_control = bool(CP.flags & HyundaiFlags.ANGLE_CONTROL)
    if self.angle_control:
      self.VM = VehicleModel(get_safety_CP())
      self.apply_angle_last = 0.
      self.angle_gain = 0  # raw counts of ANGLE_GAIN_SCALE
      # agree before steering (CarControllerParams.START_*): held until the request agrees with the wheel
      self.start_held = True
      self.start_frames = 0  # frames of this start, while everything else allows steering
      self.start_agree_frames = 0  # frames in a row with the request within START_AGREE_EXIT of the measured angle
      self.start_window = 0  # frames left in which a request off by START_AGREE_ENTER holds it again
      self.start_slow = False  # past START_HOLD_MAX_FRAMES: the command moves at START_SLOW_RATE (window, then catching up)
      self.soft_start = False  # the next start is the one after a hard hand or an MDPS fault (CarControllerParams.SOFT_START_FRAMES)
      self.soft_frames = 0  # frames left of it with the gain at its least
      self.track_frames = 0  # steering frames in a row with the previous command more than TRACK_HOLD_ERROR from the wheel
      self.track_return = TrackReturn()  # steering again once the hand that caused a tracking hold is light
      self.restart_newest = False  # which of the last two measured angles a restart begins at
      self.restarted = False  # since the last command the panda took
      self.echo = AngleEcho()  # which commands the panda took
      self.standstill_steer = StandstillSteerTest(self.params)  # off unless card arms it from the driver's setting
      self.steady_hand = SteadyHand(self.params.STEER_THRESHOLD)  # oniq: a hand told from the wheel's shaking
      self.lfa_cancel = LfaCancel()  # whether the cluster copy hides the camera's LFA cancel message
      self.steer_watch = SteerWatch()  # whether to tell the driver to steer; read by card, never here
      self.measured_last = 0.  # the previous frame's measured angle
      self.unbroken_angle = 0.  # the last command; since a restart, what it would be without one

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl

    # steering torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    if not CC.latActive:
      apply_torque = 0

    self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC, now_nanos))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.angle_control:
      new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = self.smooth_stop.output(accel)  # oniq: what SCC_CONTROL carries while smooth stop shapes it

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC, now_nanos):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl

    # steering control
    if self.angle_control:
      can_sends.extend(self.create_angle_steering_msgs(CC, CS, now_nanos))
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, apply_steer_req, apply_torque))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))

    # the ccNC cluster's set speed, its color and the LFA icon (angle steering: the panda allows the copy only then; with stock
    # longitudinal only the LFA icon, the camera's SCC display is real). One copy of each new camera CCNC_0x161, as the MDPS
    # copy: CarState sets cluster_pending, cleared here. Engaged and steering as the panda sees them this frame (brake, the
    # camera's MAIN), so the panda never refuses the color.
    # While openpilot is engaged (steering or not: standstill, low speed) and its own driver monitoring asks nothing (no
    # steerRequired alert, and it runs: driver_watched), the copy hides the camera's hands-off prompt and chime about the LFA it believes it runs; while
    # openpilot longitudinal holds, also the camera's stalled SCC prompt. Disengaged, the camera's prompts pass unchanged.
    # The red prompt's chime sounds on after its text: hidden too, but only while a hand is on the wheel or our monitoring vouches (hands_chime.py)
    # The camera's SCC refuses a press openpilot takes ("conditions not met", ALERTS_5 4). At a stop the brake may be held
    # since before the press: openpilot and the panda stay engaged then, so that prompt follows their brake rule, not `engaged`
    cluster_copy = self.CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    op_long = self.CP.openpilotLongitudinalControl
    main_on = CS.out.cruiseState.available
    # the stock cruise too, as the steering path checks it (CC is a loop old: a cancel seen first on this frame's CAN)
    cruise_on = CS.out.cruiseState.enabled or not self.CP.pcmCruise
    engaged = CC.enabled and main_on and cruise_on and not CS.out.brakePressed
    steering = self.lat_active_sent and engaged
    if CS.brake_exit:
      CS.brake_exit = False
      self.brake_exit_frame = self.frame
    hide_scc_refused = (op_long and CC.enabled and main_on and cruise_on and
                        self.frame - self.brake_exit_frame > BRAKE_EXIT_FRAMES)
    # engaged on a SET / RES press, the camera's MAIN still off: it hides the cruise icon (car, gap, car ahead), openpilot shows it
    cruise_icon = self.cruise_icon.update(hide_scc_refused and CS.standstill_engage.active and
                                          self.CP.carFingerprint == CAR.HYUNDAI_IONIQ_9, engaged,
                                          CC.cruiseControl.override or CS.out.gasPressed, hud_control.leadVisible)
    # nor while the MDPS has let go, until it steers again: then the camera's prompts are true
    hide_hands_off = engaged and self.driver_watched and hud_control.visualAlert != VisualAlert.steerRequired and \
                     not CS.out.steerFaultTemporary and not (self.angle_control and self.steer_watch.returning)
    self.hands_chime_sounds = engaged and CS.hands_chime.sounds(now_nanos) and not CS.hands_chime.vouched(self.driver_attentive)
    if (self.CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_CLUSTER_CARS and
        CS.cluster_cars_ts != self.cluster_cars_ts and len(CS.cluster_cars_dat) == hyundaicanfd.CLUSTER_LEN):
      can_sends.append(hyundaicanfd.create_cluster_cars(self.CAN, CS.cluster_cars_dat))
      self.cluster_cars_ts = CS.cluster_cars_ts

    if self.angle_control and cluster_copy and CS.cluster_pending:
      CS.cluster_pending = False
      # Every accepted copy keeps the camera's next frame from the cluster, so a copy goes for every camera frame while the
      # panda may allow controls, changed or not: while engaged no camera frame reaches the cluster before its copy (the
      # first hands-off prompt included). With stock longitudinal the panda allows controls only while the stock cruise
      # is on (SCC_CONTROL ACCMode 1/2, the panda's exit) and accepts a copy only then; it reads each frame before openpilot
      # does. So once this frame's CAN shows the cruise off the panda's controls are already off: the copy of this frame
      # (blocked by the last one) gets the panda's one-frame grace and blocks nothing, and no copy goes after it.
      # openpilot longitudinal: the panda allows controls whatever the stock cruise, a copy for every frame.
      may_block = not self.CP.pcmCruise or CS.out.cruiseState.enabled
      send = may_block or self.cluster_copy_armed
      hide_scc_hold = op_long and engaged and CC.longActive
      # the driver's CANCEL exits the panda's controls at once, CC a few loops later
      hide_lfa_cancel = self.lfa_cancel.hide(hyundaicanfd.lfa_cancelled(CS.cluster_dat),
                                             send and hide_hands_off and Buttons.CANCEL not in CS.cruise_buttons and
                                             hyundaicanfd.lfa_cancel_alone(CS.cluster_dat, CS.cluster_cars_dat, hide_scc_hold,
                                                                           CS.double_chime.warns))
      hide_text = self.hide_hda_text(CS, send and hide_hands_off and Buttons.CANCEL not in CS.cruise_buttons, hide_scc_hold)
      hide_chime = send and hide_hands_off and Buttons.CANCEL not in CS.cruise_buttons and CS.hands_chime.hidden(self.driver_attentive)
      self.cluster_copy_armed = False
      if send and len(CS.cluster_dat) == hyundaicanfd.CLUSTER_LEN:
        # unset (vCruiseCluster 255 km/h) is decided in km/h: in mph the sentinel would read as a 158 set speed
        set_speed = None if round(hud_control.setSpeed * CV.MS_TO_KPH) >= V_CRUISE_UNSET_KPH else set_speed_in_units
        # lane change icons: on and off with the green LFA icon beside them, so off through a stop and while the driver has the
        # wheel (the user's choice, 2026-12-24; carrotpilot keeps them on through a stop). A steering fault takes them off at once:
        # LFA_ALT still asks to steer then, CC being a loop old
        steer_fault = CS.out.steerFaultTemporary or CS.out.steerFaultPermanent
        lca_icon = self.lca_icon and steering and not steer_fault
        # green only beside engaged: the steering this frame's LFA_ALT asked for under the state this frame's CAN shows
        copy = hyundaicanfd.create_ccnc_copy(self.CAN, CS.cluster_dat, engaged, main_on, set_speed, steering,
                                             scc_display=op_long, hide_hands_off=hide_hands_off,
                                             hide_scc_hold=hide_scc_hold,
                                             hide_scc_refused=hide_scc_refused, hide_lfa_cancel=hide_lfa_cancel or hide_text,
                                             hide_chime=hide_chime, keep_double_chime=CS.double_chime.warns,
                                             # never bars without the car: with its MAIN off the camera shows neither
                                             gap_bars=hud_control.leadDistanceBars if op_long and (CS.camera_main or cruise_icon) and
                                             self.CP.carFingerprint == CAR.HYUNDAI_IONIQ_9 else None,
                                             lead_code=CS.lead_smooth.code, cruise_icon=cruise_icon,
                                             # the blind-spot bit of this carState: sooner than the answer card passes on
                                             lca_gray=(self.lca_gray[0] or CS.out.leftBlindspot,
                                                       self.lca_gray[1] or CS.out.rightBlindspot) if lca_icon else None)
        can_sends.append(copy)
        self.cluster_copy_armed = may_block

    # LFA and HDA icons: with openpilot longitudinal the camera's 0x1E0 copy; with stock longitudinal the zero frame (the
    # camera's own carries its SCC pop-ups, HDA_InfoPUDis 3, which the cluster never showed here)
    lfahda_copy = self.angle_control and cluster_copy and op_long
    if lfahda_copy and CS.lfahda_ts != self.lfahda_ts:
      self.lfahda_ts, self.lfahda_frame = CS.lfahda_ts, self.frame
    if self.CP.safetyConfigs[-1].safetyParam in (0x8C0D, 0xAC0D, 0xCC0D, 0xEC0D):
      can_sends.extend(hyundaicanfd.create_corner_radar_activation(
        self.CAN, self.frame, CS.lfahda_dat,
        lfahda_copy and CS.lfahda_ts > 0 and self.frame - self.lfahda_frame <= LFAHDA_FRESH_FRAMES))
    can_sends.extend(self.hda_main.update(CC, CS, self.CAN))
    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long):
      if lfahda_copy and self.frame - self.lfahda_frame <= LFAHDA_FRESH_FRAMES and \
         len(CS.lfahda_dat) == hyundaicanfd.LFAHDA_CLUSTER_LEN:
        can_sends.append(hyundaicanfd.create_lfahda_cluster_copy(self.packer, self.CAN, CS.lfahda_dat, CC.enabled,
                                                                 self.lat_active_sent, hide_hands_off,
                                                                 keep_sound=CS.double_chime.twin_warns(now_nanos)))
      else:
        can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    # SPAS2 blinker piggyback (HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK, which the oniq layer sets at start for an opt-in):
    # the panda holds each request and sends the parking ECU's next SPAS2 with BLINKER_CONTROL set. Every frame while a lamp
    # is requested (100 Hz, the panda drops a request after 50 ms), then one cancel frame
    if self.CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK:
      blink = 3 if CC.leftBlinker else 4 if CC.rightBlinker else 0
      if blink or self.spas_blink_last:
        can_sends.append(hyundaicanfd.create_spas2_blinker(self.packer, self.CAN, blink))
      self.spas_blink_last = blink

    if self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not self.CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING:
        # the panda's angle mode refuses ADRV_0x160 and forwards the camera's own: its FCA (AEB) stays live (hyundai_canfd.h)
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        long_enabled, gas_override = CC.enabled, CC.cruiseControl.override
        if self.angle_control:
          # this frame's CAN, as for steering: exactly 0 on the frame the panda stops allowing accel (brake, gas)
          # never while the standstill steering test is armed: the car must not set off when its brake is released
          long_enabled = long_enabled and not CS.out.brakePressed and not self.standstill_steer.armed
          gas_override = gas_override or CS.out.gasPressed
        # Pass the calibrated vehicle pitch on the Ioniq 9, where the uphill handoff has recorded evidence.
        slope_known = self.CP.carFingerprint == CAR.HYUNDAI_IONIQ_9 and len(CC.orientationNED) == 3
        pitch = CC.orientationNED[1] if slope_known else 0.0
        stopping, accel = self.smooth_stop.update(long_enabled and not gas_override, stopping, accel, self.accel_last,
                                                  CS.out.vEgo, CS.out.vEgoRaw, CS.out.aEgo, CS.out.standstill,
                                                  hud_control.visualAlert == VisualAlert.fcw, pitch=pitch, slope_known=slope_known)
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, long_enabled, self.accel_last, accel, stopping, gas_override,
                                                         set_speed_in_units, hud_control))
        if self.angle_control:
          self.update_accel_last(long_enabled, gas_override, accel)
        else:
          self.accel_last = accel
    else:
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          elif self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends

  def hide_hda_text(self, CS, allowed, hide_scc_hold):
    """the camera's HDA off message, and its text asking for OK: whether the cluster copy hides it"""
    texts = ((hyundaicanfd.CLUSTER_HDA_OFF, self.hide_hda_off), (hyundaicanfd.CLUSTER_PRESS_OK, self.hide_press_ok))
    text = next((t for t, hide in texts if hide and hyundaicanfd.cluster_says(CS.cluster_dat, t)), None)
    return self.lfa_cancel.hide_text(text is not None, allowed and text is not None and
                                     hyundaicanfd.lfa_cancel_alone(CS.cluster_dat, CS.cluster_cars_dat, hide_scc_hold, text=text))

  def update_accel_last(self, long_enabled, gas_override, accel):
    """After a frame that sent 0 (disengaged, brake, gas override from either CarControl or this frame's pedal), aReqValue
    climbs back from 0 by the jerk step until it reaches the request. Otherwise it follows the request as stock does, so
    braking, also during that climb, is never held back by the ramp."""
    sent = hyundaicanfd.acc_accel_value(long_enabled, gas_override, self.accel_last, accel)
    if not long_enabled or gas_override:
      self.accel_last, self.accel_recovering = 0., True
    elif self.accel_recovering and sent < accel:
      self.accel_last = sent
    else:
      self.accel_last, self.accel_recovering = accel, False

  def begin_start(self):
    self.start_held, self.start_frames, self.start_agree_frames, self.start_window, self.start_slow = True, 0, 0, 0, False

  def update_start(self, allowed, request, measured):
    """One frame of the start check. allowed: everything else lets it steer this frame; any frame it does not ends the start."""
    if not allowed:
      self.begin_start()
      return
    self.start_frames += 1
    if self.start_frames >= self.params.START_HOLD_MAX_FRAMES:
      # the start's deadline, before agreement and the window on every frame: never held again. A held start steers from
      # here with a full window; inside a window (also a late agreement's) the command moves at START_SLOW_RATE instead
      # of being held.
      if self.start_held:
        self.start_held, self.start_window, self.start_slow = False, self.params.START_WINDOW_FRAMES, True
      elif self.start_window > 0:
        self.start_window, self.start_slow = self.start_window - 1, True
      return
    error = abs(request - measured)
    self.start_agree_frames = self.start_agree_frames + 1 if error < self.params.START_AGREE_EXIT else 0
    if self.start_held:
      if self.start_agree_frames >= self.params.START_AGREE_FRAMES:
        self.start_held, self.start_window = False, self.params.START_WINDOW_FRAMES
    elif self.start_window > 0:
      self.start_window -= 1
      if error > self.params.START_AGREE_ENTER:
        self.start_held = True

  def update_track(self, steering, measured):
    """One frame of the tracking hold (CarControllerParams.TRACK_HOLD_*), before the start check. steering: level 2 is being
    sent and not held by the start check. The command sent on the previous frame far from the measured angle for
    TRACK_HOLD_FRAMES frames in a row: the wheel is held, so this frame begins a new start (held, its clock from 0)."""
    # the angle on the bus is the command in whole 0.1 deg (the packer rounds it, halves toward +inf), so the error is that
    # one, not the unrounded command: one that rounds to exactly TRACK_HOLD_ERROR away was never sent further out
    if not steering or abs(packed_angle(self.unbroken_angle) - measured) <= self.params.TRACK_HOLD_ERROR:
      self.track_frames = 0
      return
    self.track_frames += 1
    if self.track_frames >= self.params.TRACK_HOLD_FRAMES:
      self.track_frames = 0
      self.begin_start()
      self.track_return.held = self.track_return.agreed

  def update_track_return(self, allowed, now_nanos, behind, v_ego, measured, in_reach):
    """One frame of the early end of a tracking hold (track_return.py), between the tracking hold and the start check. allowed: it may steer this frame, the
    MDPS has no fault and TrackReturn.may(). behind: the request less the wheel. in_reach: the panda would take a command at the wheel's own angle"""
    back = self.track_return
    if not allowed:
      if back.active:
        self.begin_start()
      back.reset()
    elif not back.active:
      # not in the creep: a request that comes by the wheel there has the command still elsewhere
      back.agree(abs(behind) < self.params.START_AGREE_EXIT and not self.start_slow, self.params.START_AGREE_FRAMES)
    if self.start_held:
      back.active = False
      self.end_own_soft_start()
      if back.held and self.start_frames >= HOLD_FRAMES and v_ego < SPEED and in_reach and back.light(behind):
        # past the start's deadline, so that its window does not hold it again
        self.start_held, self.start_frames = False, self.params.START_HOLD_MAX_FRAMES
        back.begin(now_nanos)
        back.soft, self.soft_start = not self.soft_start, True
      return
    back.held = False
    if back.active:
      back.come(now_nanos, behind, measured, packed_angle(self.apply_angle_last), self.soft_start)
      if back.over(behind) or not in_reach:
        self.begin_start()
        back.reset()
        self.end_own_soft_start()
      elif back.finished():
        back.active = False

  def end_own_soft_start(self):
    if self.track_return.soft:
      self.track_return.soft = self.soft_start = False

  def create_angle_steering_msgs(self, CC, CS, now_nanos):
    # steer only while the panda allows it: openpilot engaged and, this frame, no brake (the panda exits on it) and the
    # stock cruise on (the panda exits when it goes off); and moving: never at standstill, on this frame's wheel speeds
    # (controlsd stops lateral at 0.3 m/s, a loop late). CC comes from the previous loop, CS is this frame's CAN.
    # These exits are immediate (level 1, gain 0 on this frame): the panda exits controls on the first two, and a stop is
    # where every pull-away begins as a start.
    cruise_on = CS.out.cruiseState.enabled or not self.CP.pcmCruise
    # A hard hand ends the request at once too (steer_yield.py), and CC.latActive follows.
    lat_active = CC.latActive and CC.enabled and cruise_on and not CS.out.brakePressed and not CS.out.standstill and \
                 not CS.out.steeringDisengage and not self.standstill_steer.armed
    way_back = self.track_return.may(now_nanos, CS.drive_ts, CS.out.vEgoRaw, CS.out.gearShifter == structs.CarState.GearShifter.drive, CS.brake_exit)
    if CS.brake_exit and self.track_return.active:  # pressed and let go since the last frame: the panda has exited
      lat_active = False
    panda_limit = min(get_max_angle_vm(max(CS.out.vEgoRaw - 1, 1), self.VM, self.params), self.params.ANGLE_LIMITS.STEER_ANGLE_MAX)
    self.steer_watch.update(CS.lfa_alt_echoes, lat_active, abs(CS.out.steeringAngleDeg) > panda_limit, CS.out.steeringPressed,
                            CC.actuators.steeringAngleDeg - CS.out.steeringAngleDeg, CS.out.steeringTorque,
                            CC.enabled and CS.out.steerFaultTemporary, CC.enabled and not CS.out.standstill and not CS.mdps_steers)
    CS.steer_release.enabled = CC.enabled
    if CS.out.steeringDisengage or CS.out.steerFaultTemporary:
      self.soft_start, self.track_return.soft = True, False
    steady_hand = self.steady_hand.update(CS.out.steeringTorque)
    driver = steady_hand if self.steady_hand.enabled else CS.out.steeringPressed
    self.lfa_cancel.update(CS.lfa_alt_echoes, CC.enabled and (CS.out.standstill or abs(CS.out.vEgoRaw) <= STOPPED_SPEED))
    restart = self.echo.update(CS.lfa_alt_echoes)
    CS.lfa_alt_echoes = []
    # a wheel held against the command hands it back (CarControllerParams.TRACK_HOLD_*), then the start check below
    self.update_track(lat_active and not self.start_held and self.angle_gain > 0, CS.out.steeringAngleDeg)
    behind = CC.actuators.steeringAngleDeg - CS.out.steeringAngleDeg
    self.track_return.see(CS.mdps_pending, CS.out.steeringTorque)
    self.update_track_return(lat_active and way_back and not (CS.out.steerFaultTemporary or CS.out.steerFaultPermanent), now_nanos, behind,
                             CS.out.vEgoRaw, CS.out.steeringAngleDeg, abs(CS.out.steeringAngleDeg) <= panda_limit)
    # agree before steering: every start is held until openpilot's request agrees with the wheel (CarControllerParams.START_*)
    self.update_start(lat_active, CC.actuators.steeringAngleDeg, CS.out.steeringAngleDeg)
    # held: hand the wheel back when steering (the command to the measured angle, the gain down ANGLE_GAIN_STEP_DOWN a frame
    # to ANGLE_GAIN_MIN, then level 1 with gain 0), else level 1 at once
    releasing = lat_active and self.start_held
    if releasing:
      if self.angle_gain <= self.params.ANGLE_GAIN_MIN:
        self.angle_gain = 0
      else:
        self.angle_gain = max(self.angle_gain - self.params.ANGLE_GAIN_STEP_DOWN, self.params.ANGLE_GAIN_MIN)
      lat_active = self.angle_gain > 0
    target_angle = CS.out.steeringAngleDeg if releasing else CC.actuators.steeringAngleDeg
    # the rate falls with speed below 15 km/h (CarControllerParams.ANGLE_RATE_*), and to START_SLOW_RATE on a capped start
    rate = self.params.START_SLOW_RATE if lat_active and self.start_slow else \
      float(np.interp(CS.out.vEgoRaw, self.params.ANGLE_RATE_BP, self.params.ANGLE_RATE_V))
    if self.track_return.active:
      target_angle = CS.out.steeringAngleDeg + float(np.clip(behind, -AHEAD, AHEAD))
      if abs(self.apply_angle_last - CS.out.steeringAngleDeg) <= AHEAD:  # farther only when the wheel was pulled away: back to it at the usual rate
        by_jerk = get_max_angle_delta_vm(max(CS.out.vEgoRaw, 1), self.VM, self.params) * JERK / self.params.ANGLE_LIMITS.MAX_LATERAL_JERK
        rate = min(rate, by_jerk)
    # the speed the panda uses is the wheel speed mean (vEgoRaw), filtered down by 1 m/s: this stays inside its limits

    def limited(target, last):
      return apply_steer_angle_limits_vm(float(np.clip(target, last - rate, last + rate)), last, CS.out.vEgoRaw,
                                         CS.out.steeringAngleDeg, lat_active, self.params, self.VM)

    # after a refusal the panda's baseline is the wheel angle of the previous frame or of this one (angle_echo.py)
    wheel = (self.measured_last, CS.out.steeringAngleDeg)
    step = get_max_angle_delta_vm(max(CS.out.vEgoRaw - 1, 1), self.VM, self.params) + 0.2  # with the rounding

    near_counts = self.echo.near_counts

    def near(angle):
      return near_counts and min(abs(angle - w) for w in wheel) <= step

    self.apply_angle_last = limited(target_angle, self.apply_angle_last)
    self.unbroken_angle = limited(target_angle, self.unbroken_angle)
    if restart and not near(self.apply_angle_last):
      if near(self.unbroken_angle):
        self.apply_angle_last = self.unbroken_angle
      else:
        self.restart_newest ^= self.restarted  # the restart before was refused too: try the other one
        self.restarted = True
        self.echo.on_restart()
        self.apply_angle_last = limited(wheel[self.restart_newest], wheel[self.restart_newest])
    elif not self.echo.refused:
      self.unbroken_angle = self.apply_angle_last
      self.restarted = False
    self.measured_last = CS.out.steeringAngleDeg
    if self.start_slow and self.start_window == 0 and \
       abs(CC.actuators.steeringAngleDeg - self.apply_angle_last) < self.params.START_SLOW_CAUGHT:
      self.start_slow = False

    # torque reduction gain, in whole raw counts: 0 when not steering; starts at ANGLE_GAIN_MIN, ramps to ANGLE_GAIN_MAX,
    # back down while the driver steers (or to 0 when held by the start check or the tracking hold, above)
    if not lat_active:
      self.angle_gain = 0
    elif releasing:
      pass
    elif self.angle_gain == 0:
      self.angle_gain = self.params.ANGLE_GAIN_MIN
      self.soft_frames = self.params.SOFT_START_FRAMES if self.soft_start else 0
    elif self.soft_frames > 0:
      # while the panda refuses, the MDPS has not begun: the wait begins with the first one it takes
      self.soft_frames = self.params.SOFT_START_FRAMES if self.echo.refused else self.soft_frames - 1
      self.soft_start = self.soft_frames > 0
      self.track_return.soft = self.track_return.soft and self.soft_start
    else:
      target = self.params.ANGLE_GAIN_MIN if driver else self.params.ANGLE_GAIN_MAX
      if self.track_return.active:
        most = int(self.params.ANGLE_GAIN_MAX * self.track_return.most_gain(abs(self.apply_angle_last - CS.out.steeringAngleDeg)))
        target = min(target, max(most, self.params.ANGLE_GAIN_MIN), self.params.ANGLE_GAIN_MAX if self.track_return.rises else self.angle_gain)
      self.angle_gain = min(max(target, self.angle_gain - self.params.ANGLE_GAIN_STEP_DOWN),
                            self.angle_gain + self.params.ANGLE_GAIN_STEP_UP)

    self.lat_active_sent = lat_active
    # the standstill steering test, instead of the not-steering frame above; the displays keep saying not steering
    test = self.standstill_steer.update(CC, CS, self.echo.refused, now_nanos)
    if test is not None:
      lat_active, (self.apply_angle_last, self.angle_gain) = True, test
    msgs = [
      hyundaicanfd.create_angle_steering(self.packer, self.CAN, lat_active, self.apply_angle_last,
                                         self.angle_gain * self.params.ANGLE_GAIN_SCALE),
      hyundaicanfd.create_angle_car_lfa(self.packer, self.CAN, lat_active),
    ]
    self.echo.on_sent(msgs[0][1][2], lat_active, near(self.apply_angle_last))  # byte 2: its counter
    self.steer_watch.on_sent(msgs[0][1][2], lat_active)
    self.lfa_cancel.on_sent(msgs[0][1][2], lat_active)

    # Mirror each new real MDPS frame to the camera once, with only the Lv2 nibble set to the camera's own (latest) LFA_ALT
    # request; the copy keeps the real frame's counter. CarState sets CS.mdps_pending when a new real frame arrives and only
    # the controller clears it, here, the first time it sees it: it sends the copy, or skips a frame it cannot mirror (no
    # camera request yet, so the panda forwards the real frame; a short MDPS frame the parser accepted with a valid
    # checksum/counter). So a second apply without a new frame sends nothing (no repeated counter), an update with no apply
    # keeps the copy pending for the next one, and a camera-only update never re-sends a frame the camera already had.
    # Whether the camera request is still fresh is the panda's call alone (it counts real MDPS frames); a copy it refuses
    # never reaches the camera.
    if CS.mdps_pending:
      CS.mdps_pending = False
      if len(CS.mdps_dat) == hyundaicanfd.MDPS_LEN and len(CS.camera_lfa_alt_dat) >= 4:
        msgs.append(hyundaicanfd.create_mdps_copy(self.CAN, CS.mdps_dat, CS.camera_lfa_alt_dat[3] >> 4))
    return msgs
