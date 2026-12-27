#!/usr/bin/env python3
"""Hyundai CAN-FD angle steering on LFA_ALT (0xCB): the Ioniq 9 on the camera-SCC harness (E-CAN bus 0, camera bus 2).

Angles here are LFA_ALT / MDPS CAN values (ADAS_StrAnglReqVal, MDPS_EstStrAnglVal), which share sign and scale.
"""
import math
import unittest
from unittest import mock

import numpy as np

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.interfaces import scale_rot_inertia_per_mass, scale_tire_stiffness_per_mass
from opendbc.car.structs import CarParams
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.hyundai_common as hyundai_common
from opendbc.safety.tests.common import away_round
from opendbc.safety.tests.hyundai_common import Buttons

# HyundaiSafetyFlags.CANFD_ANGLE_STEERING, set by the car port for HyundaiFlags.ANGLE_CONTROL on the camera-SCC harness
ANGLE_STEERING = 1024

# HYUNDAI_IONIQ_9: CarSpecs wheelbase and steerRatio, the Hyundai interface's centerToFront (0.4) and tireStiffnessFactor 1.0
SLIP_FACTOR = -0.0005358729078821586
STEER_RATIO = 16.02
WHEELBASE = 3.13
MAX_LAT = 3.0 + 9.81 * 0.06  # ISO 11270 lateral accel and jerk plus road roll, as lateral.h
STEER_ANGLE_MAX = 175.0

# mirrors of the MDPS-copy #defines in hyundai_canfd.h
MDPS_FWD_UNBLOCK_FRAMES = 5   # real frames with no accepted copy before the real MDPS may be forwarded
OP_LFA_ACTIVE_FRAMES = 5      # real frames openpilot's last steer request (lvl2==2) keeps the real MDPS blocked
CAMERA_LV2_FRESH_FRAMES = 10  # real frames the camera's last LFA_ALT request stays fresh

# mirrors of the cluster-copy #defines in hyundai_canfd.h (CCNC_0x161)
CLUSTER = 0x161
CLUSTER_LEN = 32
CLUSTER_COPY_MAX_AGE_US = 100000
CLUSTER_PERIOD_US = 50000  # the camera's 0x161, 20 Hz
# the display fields a copy may change: SETSPEED_HUD (181-183), SETSPEED_SPEED (200-207), SETSPEED (208-211), LFA_ICON (224-226);
# the set speed and its colors with openpilot longitudinal only
CLUSTER_LFA_BITS = set(range(224, 227))
CLUSTER_COPY_BITS = {*range(181, 184), *range(200, 208), *range(208, 212), *CLUSTER_LFA_BITS}
# the prompts a copy may hide (0 for the camera's value, with controls): ALERTS_2 (134-138), ALERTS_5 (152-156), SOUNDS_4 (172-174)
CLUSTER_PROMPT_BITS = {*range(134, 139), *range(152, 157), *range(172, 175)}
CLUSTER_PROMPT_WIDTH = {"ALERTS_2": 5, "ALERTS_5": 5, "SOUNDS_4": 3}
CLUSTER_COLLISION = ("FCA_ICON", "FCA_ALT_ICON", "FCA_IMAGE", "BCA_LEFT", "BCA_RIGHT", "LCA_LEFT_ARROW", "LCA_RIGHT_ARROW")
# a camera frame with no warning, pop-up or chime
CLUSTER_QUIET = {"ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0, "ALERTS_5": 0, "SOUNDS_1": 0, "SOUNDS_2": 0,
                 "SOUNDS_3": 0, "SOUNDS_4": 0, **dict.fromkeys(CLUSTER_COLLISION, 0)}
# beside any of these the double chime (SOUNDS_4 2) may be a lane departure's or a collision warning's: LKA_ICON not gray, an orange line
CLUSTER_CHIME_WARNS = [*(("LKA_ICON", v) for v in range(8) if v != 3), ("LANELINE_LEFT", 4), ("LANELINE_RIGHT", 4),
                       *((field, v) for field in CLUSTER_COLLISION for v in range(1, 8))]


def cluster_frame(counter: int, values: dict[str, int] | None = None) -> bytes:
  """a camera CCNC_0x161 with a busy warning state (every display and warning field set) and a valid checksum"""
  base = {"FCA_ICON": 1, "LKA_ICON": 3, "HDA_ICON": 1, "NAV_ICON": 1, "BACKGROUND": 1, "ALERTS_1": 11, "ALERTS_2": 1,
          "ALERTS_3": 26, "ALERTS_4": 145, "ALERTS_5": 5, "SOUNDS_1": 3, "SOUNDS_2": 2, "SOUNDS_3": 5, "SOUNDS_4": 2,
          "BCA_LEFT": 2, "LCA_RIGHT_ICON": 4, "DAW_ICON": 1, "SETSPEED": 1, "SETSPEED_HUD": 1, "SETSPEED_SPEED": 30,
          "LFA_ICON": 3, "COUNTER": counter}
  base.update(values or {})
  _, dat, _ = common.CANPackerSafety("hyundai_canfd_generated").make_can_msg("CCNC_0x161", 2, base)
  return bytes(dat)


def cluster_copy(cam: bytes, setspeed=None, hud=None, speed=None, lfa=None, counter=None, flip_bit=None, checksum=True,
                 bus=0):
  """openpilot's copy of a camera CCNC_0x161, with the display fields given set"""
  dat = bytearray(cam)
  if setspeed is not None:
    dat[26] = (dat[26] & 0xF0) | setspeed
  if hud is not None:
    dat[22] = (dat[22] & 0x1F) | (hud << 5)
  if speed is not None:
    dat[25] = speed
  if lfa is not None:
    dat[28] = (dat[28] & 0xF8) | lfa
  if counter is not None:
    dat[2] = counter
  if flip_bit is not None:
    dat[flip_bit // 8] ^= 1 << (flip_bit % 8)
  dat[0:2] = hkg_can_fd_checksum(CLUSTER, None, dat).to_bytes(2, "little")
  if not checksum:
    dat[0] ^= 0xFF
  return libsafety_py.make_CANPacket(CLUSTER, bus, bytes(dat))


def angle_from_curvature(curvature: float, speed: float) -> float:
  curvature_factor = 1.0 / (1.0 - SLIP_FACTOR * speed ** 2) / WHEELBASE
  return math.degrees(curvature * STEER_RATIO / curvature_factor)


def max_angle(speed: float) -> float:
  return angle_from_curvature(MAX_LAT / speed ** 2, speed)


def max_angle_delta(speed: float) -> float:
  return max_angle(speed) / 100  # 100 Hz


def safety_max_can(limit: float, offset: int = 0) -> int:
  # C: limit_to_can(limit, 10, 1.0f) = (int)(limit * 10 + 1)
  return int(limit * 10 + 1.) + offset


class TestHyundaiCanfdAngleSteeringBase(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.AngleSteeringSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | ANGLE_STEERING

  # no ADRV_0x160: the camera's FCA passes. CCNC_0x161: the cluster display copy
  TX_MSGS = [[0x12A, 0], [0x1A0, 0], [0x1CF, 2], [0x1E0, 0], [0xCB, 0], [0xEA, 2], [CLUSTER, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0xCB)}  # LFA, LFAHDA_CLUSTER, LFA_ALT
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0x12A, 0x1E0, 0xCB]}  # 0xEA: real MDPS never reaches the camera in angle mode

  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  PT_BUS = 0
  SCC_BUS = 2
  BUTTONS_TX_BUS = 2

  STEER_ANGLE_MAX = STEER_ANGLE_MAX
  DEG_TO_CAN = 10
  LATERAL_FREQUENCY = 100  # Hz

  cnt_angle_cmd = 0

  # these stock tests steer right after init; a running car has filled the speed filter by then
  # (test_steering_needs_full_speed_filter covers the empty filter)
  def test_angle_cmd_when_disabled(self):
    self._reset_speed_measurement(0)
    super().test_angle_cmd_when_disabled()

  def test_rt_limits(self):
    self._reset_speed_measurement(0)
    super().test_rt_limits()

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True, gain: float | None = None):
    # host: ADAS_ActvACILvl2Sta 2 while steering, else 1; the torque reduction gain only while steering
    values = {"ADAS_StrAnglReqVal": angle, "ADAS_ActvACILvl2Sta": 2 if enabled else 1,
              "ADAS_ACIAnglTqRedcGainVal": (1.0 if enabled else 0) if gain is None else gain}
    if increment_timer:
      self.safety.set_timer(self.__class__.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("LFA_ALT", 0, values)

  def _angle_meas_msg(self, angle: float):
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, {"MDPS_EstStrAnglVal": angle})

  def _speed_msg(self, speed):
    # m/s
    values = {f"WHL_Spd{pos}Val": speed * 3.6 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _vehicle_moving_msg(self, speed: float):
    # STANDSTILL_THRESHOLD is in raw wheel speed units
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, {"DriverBraking": brake})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ACCELERATOR", self.PT_BUS, {"ACCELERATOR_PEDAL": gas})

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 1 if enable else 0})

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {"CRUISE_BUTTONS": buttons, "ADAPTIVE_CRUISE_MAIN_BTN": main_button}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS if bus is None else bus, values)

  def _lfa_msg(self, values):
    return self.packer.make_can_msg_safety("LFA", 0, values)

  def _desired_angle_last(self):
    return self.safety.safety_a.state.desired_angle_last

  def _get_steer_cmd_angle_max(self, speed):
    return max_angle(max(speed, 1))

  def _sent_speed(self, speed):
    # the speed the safety sees after the 0.03125 kph wheel speed encoding and its own 1 m/s fudge
    sent_can = away_round((speed + 1) * 3.6 / 0.03125) * 0.03125 / 3.6
    return max(round(sent_can * 1000) / 1000 - 1, 1.0)

  def test_vehicle_model_params(self):
    # the constants in hyundai_canfd.h are the stock vehicle model's for the Ioniq 9 specs
    CP = CarParams(wheelbase=WHEELBASE, steerRatio=STEER_RATIO, centerToFront=WHEELBASE * 0.4, tireStiffnessFactor=1.0)
    CP.rotationalInertiaPerMass = scale_rot_inertia_per_mass(CP.wheelbase)
    CP.tireStiffnessFrontPerMass, CP.tireStiffnessRearPerMass = scale_tire_stiffness_per_mass(CP.wheelbase, CP.centerToFront, 1.0)
    VM = VehicleModel(CP)
    self.assertAlmostEqual(SLIP_FACTOR, calc_slip_factor(VM), places=12)
    for speed in (1., 5., 20.):
      vm_angle = math.degrees(VM.get_steer_from_curvature(MAX_LAT / speed ** 2, speed, 0))
      self.assertAlmostEqual(max_angle(speed), vm_angle, delta=abs(vm_angle) * 1e-6)

  # the lateral accel and jerk tests below replace the breakpoint test
  def test_angle_cmd_when_enabled(self):
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._sent_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)

        limit_can = min(safety_max_can(max_angle(speed)), int(STEER_ANGLE_MAX * 10))
        self.safety.set_desired_angle_last(sign * limit_can)
        self.assertTrue(self._tx(self._angle_cmd_msg(sign * limit_can / 10, True)), speed)

        # 1 unit above: the lateral accel limit or, at low speed, the MDPS limit
        over_can = min(safety_max_can(max_angle(speed), 1), int(STEER_ANGLE_MAX * 10) + 1)
        self.safety.set_desired_angle_last(sign * over_can)
        self.assertFalse(self._tx(self._angle_cmd_msg(sign * over_can / 10, True)), speed)

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._sent_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)
        self._reset_angle_measurement(0)
        self._tx(self._angle_cmd_msg(0, True))

        delta_can = safety_max_can(max_angle_delta(speed))
        self.assertTrue(self._tx(self._angle_cmd_msg(sign * delta_can / 10, True)), speed)
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)), speed)

        over_can = safety_max_can(max_angle_delta(speed), 1)
        self.assertFalse(self._tx(self._angle_cmd_msg(sign * over_can / 10, True)), speed)
        # a violation restarts the limit from the measured angle
        self.assertEqual(0, self._desired_angle_last())
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)), speed)

  def test_never_beyond_mdps_limit(self):
    # at parking speed the lateral accel limit is far above 175 deg
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(0)
    for sign in (-1, 1):
      self._reset_angle_measurement(sign * STEER_ANGLE_MAX)
      self.safety.set_desired_angle_last(sign * 1749)
      self.assertTrue(self._tx(self._angle_cmd_msg(sign * STEER_ANGLE_MAX, True)))
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * (STEER_ANGLE_MAX + 0.1), True)))
      # the refused command does not become the baseline
      self.assertEqual(sign * 1750, self._desired_angle_last())

  def test_steering_needs_controls(self):
    # no steering while not engaged, whatever the speed and angle inputs (stock authority, no always-on lateral)
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_steering_stops_on_stale_rx(self):
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    # no RX for over a second: the 1 Hz tick exits controls
    self.safety.set_timer(self.__class__.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY) + 3_000_000)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))

  def test_inactive_needs_zero_gain(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False, gain=0)))
      self.assertFalse(self._tx(self._angle_cmd_msg(0, False, gain=0.004)))

  def test_unrequested_fields_and_reserved_gain(self):
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0.2, True, gain=1.0)))
    self.assertEqual(2, self._desired_angle_last())

    def raw(angle, **fields):
      msg = self._angle_cmd_msg(angle, True)
      values = {"ADAS_StrAnglReqVal": angle, "ADAS_ActvACILvl2Sta": 2, "ADAS_ACIAnglTqRedcGainVal": 1.0, **fields}
      return self.packer.make_can_msg_safety("LFA_ALT", 0, values) if fields else msg

    # never sent, so an in-range angle on them must not move the baseline
    for fields in ({"ADAS_ACIAnglTqRedcGainVal": 251 * 0.004}, {"ADAS_ActvACISta": 1}, {"FCA_ESA_ActvSta": 1},
                   {"FCA_ESA_ActvSta": 2}, {"FCA_ESA_TqBstGainVal": 0.004}):
      self.assertFalse(self._tx(raw(0.3, **fields)), fields)
      self.assertEqual(2, self._desired_angle_last(), fields)
    self.assertTrue(self._tx(raw(0.3)))
    self.assertEqual(3, self._desired_angle_last())

  def test_lfa_requests_nothing(self):
    # the camera's LFA as recorded on the Ioniq 9: StrTqReqVal raw 0, ActToiSta 0
    self.assertTrue(self._tx(self._lfa_msg({"StrTqReqVal": -1024})))
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._lfa_msg({"StrTqReqVal": -1024, "LKA_SysIndReq": 2})))
      # ActToiSta must be 0: 1 activates the torque overlay, 2 is reserved, 3 is the error indicator
      for act_toi_sta in (1, 2, 3):
        self.assertFalse(self._tx(self._lfa_msg({"StrTqReqVal": -1024, "ActToiSta": act_toi_sta})), act_toi_sta)
      self.assertFalse(self._tx(self._lfa_msg({"StrTqReqVal": 0, "ActToiSta": 1})))
      for bit in (76, 77):
        msg = self._lfa_msg({"StrTqReqVal": -1024})
        msg[0].data[bit // 8] |= 1 << (bit % 8)
        # bits 76-77 = 2 is an angle request; 1 is not
        self.assertEqual(bit == 76, self._tx(msg), bit)
      msg = self._lfa_msg({"StrTqReqVal": -1024})
      msg[0].data[12] = 4
      self.assertFalse(self._tx(msg))

  def test_lfa_alt_on_wrong_bus(self):
    self.safety.set_controls_allowed(True)
    for bus in (1, 2):
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("LFA_ALT", bus, {"ADAS_ActvACILvl2Sta": 1})))

  def test_lfa_alt_wrong_length(self):
    # an inactive command that is valid at 24 bytes, refused at 16: the TX list matches the length
    self._reset_angle_measurement(0)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False, gain=0)))
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0xCB, 0, bytes(16))))

  def test_speed_is_the_wheel_average(self):
    # four different wheel speeds in one frame: the filter holds their mean, not any single wheel
    wheels = {"FL": 18., "FR": 19., "RL": 21., "RR": 22.}
    for _ in range(common.MAX_SAMPLE_VALS):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS,
                                                               {f"WHL_Spd{pos}Val": v * 3.6 for pos, v in wheels.items()})))
    # each wheel is encoded at 0.03125 kph, the mean of the four is 20 m/s within that resolution
    for value in (self.safety.get_vehicle_speed_min(), self.safety.get_vehicle_speed_max()):
      self.assertAlmostEqual(20.0, value, delta=0.005)

  def test_steering_needs_full_speed_filter(self):
    # after init the speed filter holds zeros until MAX_SAMPLE_VALS frames: its minimum would allow the 1 m/s limits
    self._reset_safety_hooks()
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    for frame in range(1, common.MAX_SAMPLE_VALS + 1):
      self._rx(self._speed_msg(30))
      if frame < common.MAX_SAMPLE_VALS:
        # 20 deg is beyond the 29 m/s lateral accel limit, 0.1 deg is within every limit: both refused
        self.assertGreater(20, max_angle(29))
        self.assertFalse(self._tx(self._angle_cmd_msg(20, True)), frame)
        self.assertFalse(self._tx(self._angle_cmd_msg(0.1, True)), frame)
        # a refusal restarts the limit from the measured angle
        self.assertEqual(0, self._desired_angle_last())
        # not steering is still allowed
        self.assertTrue(self._tx(self._angle_cmd_msg(0, False)), frame)
    self.assertTrue(self._tx(self._angle_cmd_msg(0.1, True)))
    self.assertFalse(self._tx(self._angle_cmd_msg(20, True)))

  def test_accel_never_grants_controls(self):
    # a sent SCC_CONTROL never grants controls (stock, kept for the angle config)
    for mode in range(8):
      self.safety.set_controls_allowed(False)
      self._tx(self.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": mode, "MainMode_ACC": 1}))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_buttons_are_stock(self):
    # stock rule, also for angle cars: RES only while engaged, CANCEL only while cruising, nothing else
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for btn in (Buttons.NONE, Buttons.SET):
        self.assertFalse(self._tx(self._button_msg(btn, bus=2)))

  # *** MDPS copy to the camera (0xEA on bus 2) ***
  # The camera faulted (FCA / LCA / DAS) seeing the MDPS report angle control for openpilot's request. It gets the real MDPS
  # frame with MDPS_ADASAciActvSta_Lv2 (byte 18 bits 0-3) its own LFA_ALT request, keeping the real counter; the panda blocks
  # the real MDPS 0xEA from the camera while copies flow (hyundai_canfd_fwd_hook), so during steering openpilot's copies are
  # the camera's only 0xEA stream, and forwards the real one again once the copies stop for HYUNDAI_MDPS_FWD_UNBLOCK_FRAMES.

  def test_rx_reads_only_signal_bits(self):
    # the copy must equal a real MDPS frame in every bit, so the safety keeps whole real MDPS frames (hyundai_mdps_rx);
    # past them it still reads only signal bits
    ffi = libsafety_py.ffi
    real_state_buffer = common.state_buffer

    def without_mdps_frames(copy):
      frames = getattr(libsafety_py.libsafety, copy).state.hyundai_mdps_rx
      saved = bytes(ffi.buffer(frames))
      ffi.memmove(frames, bytes(len(saved)), len(saved))
      state = bytes(real_state_buffer(copy))
      ffi.memmove(frames, saved, len(saved))
      return state

    with mock.patch.object(common, "state_buffer", without_mdps_frames):
      super().test_rx_reads_only_signal_bits()

  def _real_mdps(self, lv2=2, angle=12.5, torque=0):
    # the real MDPS on bus 0, through the RX hook; returns its bytes
    values = {"MDPS_ADASAciActvSta_Lv2": lv2, "MDPS_EstStrAnglVal": angle, "MDPS_StrTqSnsrVal": torque}
    _, dat, _ = self.packer.make_can_msg("MDPS", self.PT_BUS, values)
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0xEA, self.PT_BUS, dat)))
    return bytes(dat)

  def _camera_lfa_alt(self, lv2):
    # the camera's own LFA_ALT on bus 2 (its own counter sequence)
    if not hasattr(self, "camera_packer"):
      self.camera_packer = common.CANPackerSafety(self.DBC)
    self.assertTrue(self._rx(self.camera_packer.make_can_msg_safety("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": lv2})))

  @staticmethod
  def _copy(real, lv2, counter=None, flip_bit=None, checksum=True):
    # the real frame with the camera's request in the Lv2 nibble, keeping the real counter unless one is given
    dat = bytearray(real)
    if counter is not None:
      dat[2] = counter
    dat[18] = (dat[18] & 0xF0) | lv2
    if flip_bit is not None:
      dat[flip_bit // 8] ^= 1 << (flip_bit % 8)
    if checksum:
      dat[0:2] = hkg_can_fd_checksum(0xEA, None, dat).to_bytes(2, "little")
    return libsafety_py.make_CANPacket(0xEA, 2, bytes(dat))

  def _camera_gets_real_mdps(self):
    return self.safety.safety_fwd_hook(0, 0xEA) == 2

  def test_mdps_copy(self):
    # openpilot steers (real MDPS ACTIVE), the camera requests nothing: the copy says INACTIVE, controls or not
    for controls_allowed in (False, True):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(controls_allowed)
      self._camera_lfa_alt(1)
      real = self._real_mdps(lv2=2)
      self.assertFalse(self._tx(self._copy(real, 2)))  # the real MDPS state: what made the camera fault
      for lv2 in (0, 3, 15):
        self.assertFalse(self._tx(self._copy(real, lv2)))
      self.assertTrue(self._tx(self._copy(real, 1)))

  def test_mdps_copy_every_bit(self):
    # the real counter (a copy cannot invent one), checksum, and every other bit but the Lv2 nibble, as the real frame
    self._camera_lfa_alt(1)
    real = self._real_mdps(lv2=2, angle=-3.7, torque=40)
    for counter in (0, 1, 128, 255):
      if counter != real[2]:
        self.assertFalse(self._tx(self._copy(real, 1, counter=counter)), f"{counter=}")
    self.assertFalse(self._tx(self._copy(real, 1, checksum=False)))
    for bit in range(16, 24 * 8):
      if 144 <= bit < 148:
        continue
      self._reset_safety_hooks()  # one real frame in history, so a flipped counter cannot match an earlier frame
      self._camera_lfa_alt(1)
      real = self._real_mdps(lv2=2, angle=-3.7, torque=40)
      self.assertFalse(self._tx(self._copy(real, 1, flip_bit=bit)), f"{bit=}")
      self.assertTrue(self._tx(self._copy(real, 1)), f"{bit=}")  # the same frame unflipped

  def test_mdps_copy_of_a_recent_frame(self):
    # a copy of one of the last 4 real frames; at most 3 copies between two real frames (openpilot catching up)
    self._camera_lfa_alt(1)
    frames = [self._real_mdps(angle=a) for a in (1., 2., 3., 4.)]
    self.assertTrue(self._tx(self._copy(frames[0], 1)))
    self.assertTrue(self._tx(self._copy(frames[2], 1)))
    self.assertTrue(self._tx(self._copy(frames[3], 1)))
    self.assertFalse(self._tx(self._copy(frames[3], 1)))  # a fourth copy, no new real frame
    newest = self._real_mdps(angle=5.)
    self.assertFalse(self._tx(self._copy(frames[0], 1)))  # out of the last 4
    self.assertTrue(self._tx(self._copy(frames[1], 1)))
    self.assertTrue(self._tx(self._copy(newest, 1)))

  def test_mdps_copy_needs_the_camera_request(self):
    # no camera LFA_ALT yet: refused. Its request counts for 10 real MDPS frames, then is stale
    real = self._real_mdps(lv2=1)
    self.assertFalse(self._tx(self._copy(real, 1)))
    self.assertFalse(self._tx(self._copy(real, 0)))  # not the empty history either
    self._camera_lfa_alt(1)
    for _ in range(9):
      real = self._real_mdps(lv2=1)
    self.assertTrue(self._tx(self._copy(real, 1)))
    real = self._real_mdps(lv2=1)
    self.assertFalse(self._tx(self._copy(real, 1)))
    self._camera_lfa_alt(1)
    self.assertTrue(self._tx(self._copy(real, 1)))

  def test_mdps_copy_camera_request_history(self):
    # the camera's request in one of its last 3 LFA_ALT frames (openpilot reads it a frame or two late)
    for requests, allowed in (((1, 2), {1, 2}), ((1, 2, 2), {1, 2}), ((1, 2, 2, 2), {2})):
      for lv2 in (1, 2):
        self._reset_safety_hooks()
        for r in requests:
          self._camera_lfa_alt(r)
        real = self._real_mdps(lv2=2)
        self.assertEqual(lv2 in allowed, self._tx(self._copy(real, lv2)), f"{requests=} {lv2=}")

  def test_mdps_forwarding(self):
    # the real MDPS is kept from the camera while copies flow (each accepted copy resets the un-block counter), so during
    # steering the camera sees only copies. The panda forwards the real MDPS again only when it is SAFE: the copies have
    # stopped for MDPS_FWD_UNBLOCK_FRAMES real frames AND the real MDPS is no longer ACTIVE (the EPS has released angle
    # control, Lv2 back to 1). The ACTIVE frame that faulted the camera is never forwarded, however long the copies are gone.
    # The camera's own 0xEA and neighboring addresses always forward.
    self._camera_lfa_alt(1)
    real = self._real_mdps(lv2=2)
    self.assertFalse(self._camera_gets_real_mdps())      # blocked before the first copy (one is expected)
    for _ in range(5):
      self.assertTrue(self._tx(self._copy(real, 1)))     # each copy resets the un-block counter
      real = self._real_mdps(lv2=2)
      self.assertFalse(self._camera_gets_real_mdps())    # still blocked: copies are flowing
      self.assertEqual(0, self.safety.safety_fwd_hook(2, 0xEA))  # the camera's own 0xEA still reaches the MDPS bus
      self.assertEqual(2, self.safety.safety_fwd_hook(0, 0xEB))  # a neighboring address forwards as usual
    # the copies stop while the MDPS is still ACTIVE (openpilot crashed mid-steer): the real stays blocked, however long
    for _ in range(10):
      self._real_mdps(lv2=2)
      self.assertFalse(self._camera_gets_real_mdps())    # the ACTIVE fault frame is never forwarded
    # the EPS releases angle control: with the MDPS INACTIVE and the copies long gone, the real forwards again
    self._real_mdps(lv2=1)
    self.assertTrue(self._camera_gets_real_mdps())       # un-blocked: a benign (INACTIVE) real MDPS reaches the camera
    self._camera_lfa_alt(1)                              # the camera request is still being sent
    real = self._real_mdps(lv2=1)
    self.assertTrue(self._tx(self._copy(real, 1)))       # a copy blocks it again
    self.assertFalse(self._camera_gets_real_mdps())

  def test_mdps_forwarding_blocked_while_openpilot_steers(self):
    # the 1->2 leak: openpilot steers (LFA_ALT lvl2==2) but its copies have lapsed (e.g. the camera's own request went stale,
    # so the controller stopped mirroring). The real MDPS is one frame from reporting ACTIVE; the panda must keep it from the
    # camera even though the copies have been gone past MDPS_FWD_UNBLOCK_FRAMES and the last stored real Lv2 is still 1. The
    # steer request ages out in real MDPS frames, so a crash mid-steer cannot hold the block once the MDPS is INACTIVE.
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self._camera_lfa_alt(1)
    for _ in range(MDPS_FWD_UNBLOCK_FRAMES + 5):
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))  # openpilot steering: the steer request is set each frame
      self._real_mdps(lv2=1)                                   # the MDPS has not caught up to ACTIVE yet (one frame behind)
      self.assertFalse(self._camera_gets_real_mdps())          # blocked: openpilot is steering, copies gone or not
    # openpilot crashes: no more LFA_ALT, no more copies. The steer request ages out, the MDPS stays INACTIVE, so it forwards
    for _ in range(OP_LFA_ACTIVE_FRAMES):
      self._real_mdps(lv2=1)
    self.assertTrue(self._camera_gets_real_mdps())             # un-blocked only after the steer request aged out

  def _unblocked_without_copies(self):
    # copies lapsed (no camera request mirrored), openpilot not steering, the MDPS benign at 0 deg: the real MDPS forwards
    self._camera_lfa_alt(1)
    for _ in range(MDPS_FWD_UNBLOCK_FRAMES + 1):
      self._real_mdps(lv2=1, angle=0)
    self.assertTrue(self._camera_gets_real_mdps())

  def test_mdps_inactive_request_keeps_the_steer_guard(self):
    # review r5 #4: openpilot requests a steer (lvl2 2), then no steer (lvl2 1) before the EPS's first ACTIVE answer to the
    # earlier request reaches the panda. The stored real Lv2 is still 1, so only the steer guard keeps that ACTIVE frame from
    # the camera (which requested 1): an accepted inactive request must not clear it; only real MDPS frames age it out.
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self._unblocked_without_copies()
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))   # steer request accepted
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))  # no-steer request accepted right after
    self.assertFalse(self._camera_gets_real_mdps())           # the next real frame (the EPS's ACTIVE answer) stays blocked
    for _ in range(OP_LFA_ACTIVE_FRAMES - 1):
      self._real_mdps(lv2=2, angle=0)                         # the EPS answers the earlier steer request
      self.assertFalse(self._camera_gets_real_mdps())
    for _ in range(3):
      self._real_mdps(lv2=1, angle=0)                         # the EPS releases; the guard has aged out by now
    self.assertTrue(self._camera_gets_real_mdps())

  def test_mdps_late_copy_after_a_forwarded_frame(self):
    # review r5 #3, documented residual (not fixed): in the fallback the panda forwards real N, then real N+1, and only then
    # openpilot's copy of N arrives. It is a recent real frame, so it is accepted and the camera sees N, N+1, N — one step
    # back, once, at the recovery edge; mirroring then resumes (the real MDPS is blocked again). Refusing it would keep a
    # controller that is steadily one frame late from ever resuming the mirror while idle (report section 8).
    self._unblocked_without_copies()
    self._camera_lfa_alt(1)
    frame_n = self._real_mdps(lv2=1, angle=0)
    self.assertTrue(self._camera_gets_real_mdps())            # N+1 forwards too
    self._real_mdps(lv2=1, angle=0)
    self.assertTrue(self._tx(self._copy(frame_n, 1)))        # the late copy of N: accepted (the documented back-step)
    self.assertFalse(self._camera_gets_real_mdps())           # mirroring resumed: the real MDPS is blocked again
    self.assertFalse(self._tx(self._copy(frame_n, 1, counter=(frame_n[2] + 100) % 256)))  # a copy cannot invent a counter

  def test_mdps_copy_reset_by_init(self):
    # init clears the copy state (camera request, real-frame history, un-block counter): a copy is refused until both the
    # request and a real frame return, and the real MDPS is blocked again (rx_since_copy reset to 0 expects a copy).
    self._camera_lfa_alt(1)
    real = self._real_mdps()
    self.assertTrue(self._tx(self._copy(real, 1)))
    self.assertFalse(self._camera_gets_real_mdps())
    self._reset_safety_hooks()
    self.assertFalse(self._camera_gets_real_mdps())  # blocked again after init
    self.assertFalse(self._tx(self._copy(real, 1)))  # state cleared: refused until the camera request and a real frame return

  def test_mdps_copy_lapsed_request_not_revived(self):
    # a camera request that went stale (10 real MDPS frames with no LFA_ALT) must not be made eligible again by the next
    # camera frame refreshing the whole history: a copy still carrying the expired request stays refused
    self._camera_lfa_alt(1)
    real = self._real_mdps(lv2=2)
    self.assertTrue(self._tx(self._copy(real, 1)))  # request 1 fresh and in history
    for _ in range(10):  # 10 real frames, no camera frame: request 1 expires
      real = self._real_mdps(lv2=2)
    self.assertFalse(self._tx(self._copy(real, 1)))  # stale: refused
    self._camera_lfa_alt(2)  # a new request after the lapse
    real = self._real_mdps(lv2=2)
    self.assertFalse(self._tx(self._copy(real, 1)))  # the expired request 1 must not be revived by this frame
    self.assertTrue(self._tx(self._copy(real, 2)))   # only the new request is eligible

  # *** cluster display copy (CCNC_0x161 on bus 0), both longitudinal modes ***
  # The ccNC cluster draws the set speed, its color and the LFA icon from the camera's 0x161, which also carries every OEM
  # warning and chime. openpilot sends one copy of each camera frame; the camera's own frame is kept from the cluster for one
  # camera frame per accepted copy. ENGAGED_EDIT: a display edit the mode allows with controls

  def _cluster(self, counter, values=None, step=True):
    # the camera's next 0x161, one camera period later; returns (bytes, forwarded)
    if step:
      self.safety.set_timer(self.safety.microsecond_timer_get() + CLUSTER_PERIOD_US)
    cam = cluster_frame(counter, values)
    return cam, deliver_cluster(self.safety, cam)

  def _longitudinal(self) -> bool:
    return bool(self.SAFETY_PARAM & HyundaiSafetyFlags.LONG)

  def _prompt_hidden_ok(self, field: str, camera: dict[str, int], controls: bool) -> bool:
    """may the copy show 0 where the camera's frame (all fields given in camera) shows camera[field]"""
    value = camera[field]
    if not controls or value == 0:
      return value == 0
    if field == "ALERTS_2":
      return value in (1, 2)
    if field == "ALERTS_5":
      return value in (4, 5) and self._longitudinal()
    # SOUNDS_4: the hands-off chime only in a frame with no other alert
    return value == 2 and camera["ALERTS_2"] in (0, 1, 2) and all(camera[f] == 0 for f in ("ALERTS_1", "ALERTS_3", "ALERTS_4",
                                                                                           "ALERTS_5"))

  def test_red_hands_constant_chime(self):
    from opendbc.car.hyundai.hyundaicanfd import hide_cluster_prompts
    competing = {"ALERTS_1": 11, "ALERTS_3": 26, "ALERTS_4": 145, "ALERTS_5": 5,
                 "FCA_ICON": 2, "FCA_ALT_ICON": 3, "FCA_IMAGE": 2, "BCA_LEFT": 2, "BCA_RIGHT": 2,
                 "LCA_LEFT_ARROW": 1, "LCA_RIGHT_ARROW": 1}
    for controls in (False, True):
      for a2 in (0, 1, 2, 3, 9):
        for sound in range(16):
          for other in ({}, *({field: value} for field, value in competing.items())):
            camera = {**CLUSTER_QUIET, **dict.fromkeys(competing, 0), "ALERTS_2": a2, "SOUNDS_2": sound, **other}
            cam, _ = self._cluster(40, camera)
            dat = bytearray(cam)
            hide_cluster_prompts(dat, controls, False)
            hidden = controls and a2 == 2 and sound == 3 and not other
            self.assertEqual(0 if hidden else sound, int.from_bytes(dat, "little") >> 164 & 15)
            self.safety.set_controls_allowed(controls)
            if controls or self._longitudinal():
              self.assertTrue(self._tx(cluster_copy(bytes(dat))), (controls, camera))
            # A forged sound removal must be rejected beside every competing warning.
            if sound and other and controls:
              self._cluster(41, camera)
              forged = cluster_frame(41, {**camera, "ALERTS_2": 0 if a2 in (1, 2) else a2, "SOUNDS_2": 0})
              self.assertFalse(self._tx(cluster_copy(forged)), camera)

  def test_cluster_prompts_every_value(self):
    # each prompt field, every camera value against every copy value: the copy shows the camera's value, or 0 where it may hide
    # it (ALERTS_2 1/2 and SOUNDS_4 2 with controls; ALERTS_5 4/5 with controls and openpilot longitudinal); never another value
    counter = 0
    for controls in (False, True):
      self._reset_safety_hooks()
      if controls:
        self._engage()
      for field, width in CLUSTER_PROMPT_WIDTH.items():
        for cam_value in range(2 ** width):
          camera = {**CLUSTER_QUIET, field: cam_value}
          for value in range(2 ** width):
            counter = (counter + 1) % 256
            cam, _ = self._cluster(counter, camera)
            # with stock longitudinal no copy without controls
            allowed = (controls or self._longitudinal()) and \
                      (value == cam_value or (value == 0 and self._prompt_hidden_ok(field, camera, controls)))
            edited = cluster_frame(counter, {**camera, field: value})
            self.assertEqual(allowed, self._tx(cluster_copy(edited)), (controls, field, cam_value, value))

  def test_cluster_take_control_never_hidden(self):
    # every ALERTS_2 outside the hands-off pair stays, with controls too: take control (8-10, 21), collision (7, 14), ...
    self._engage()
    for value in range(3, 32):
      cam, _ = self._cluster(value, {**CLUSTER_QUIET, "ALERTS_2": value, "SOUNDS_2": 3})
      self.assertFalse(self._tx(cluster_copy(cluster_frame(value, {**CLUSTER_QUIET, "SOUNDS_2": 3}))), value)
      self.assertTrue(self._tx(cluster_copy(cam)), value)

  def test_cluster_chime_kept_beside_another_alert(self):
    # the double chime is the camera's hands-off chime only in a frame with no other alert: beside a collision warning, any
    # ALERTS_3 / 4 / 5 or another ALERTS_2 it belongs to that warning and stays
    self._engage()
    hands_off = {**CLUSTER_QUIET, "ALERTS_2": 1, "SOUNDS_4": 2}
    for other, value, hidden in (("ALERTS_1", 11, False), ("ALERTS_1", 1, False), ("ALERTS_3", 26, False),
                                 ("ALERTS_4", 145, False), ("ALERTS_5", 5, False), ("ALERTS_5", 1, False),
                                 ("ALERTS_2", 3, False), ("ALERTS_2", 9, False), ("ALERTS_2", 2, True), ("ALERTS_2", 0, True)):
      camera = {**hands_off, other: value}
      cam, _ = self._cluster(40, camera)
      self.assertEqual(hidden, self._tx(cluster_copy(cluster_frame(40, {**camera, "SOUNDS_4": 0}))), (other, value))
      if not hidden:
        self.assertTrue(self._tx(cluster_copy(cam)), (other, value))

  def test_cluster_chime_kept_in_a_lane_departure(self):
    # the double chime is hidden only as the camera's pausing LFA plays it: LKA_ICON gray, no orange line, no collision icon. Anything
    # else in the frame and it stays, with the hands-off text beside it hidden or not
    from opendbc.car.hyundai.hyundaicanfd import hide_cluster_prompts
    self._engage()
    lines = [(side, v) for side in ("LANELINE_LEFT", "LANELINE_RIGHT") for v in range(16)]
    for a2 in (0, 1, 2):
      for other, value in ((None, 0), *CLUSTER_CHIME_WARNS, *(line for line in lines if line[1] != 4)):
        camera = {**CLUSTER_QUIET, "ALERTS_2": a2, "SOUNDS_4": 2, **({other: value} if other else {})}
        self._cluster(41, camera)
        hidden = (other, value) not in CLUSTER_CHIME_WARNS
        self.assertEqual(hidden, self._tx(cluster_copy(cluster_frame(41, {**camera, "ALERTS_2": 0, "SOUNDS_4": 0}))), (a2, other, value))
        if not hidden:
          self.assertTrue(self._tx(cluster_copy(cluster_frame(41, {**camera, "ALERTS_2": 0}))), (a2, other, value))
        dat = bytearray(cluster_frame(41, camera))  # openpilot's own rule for one frame hides exactly that
        hide_cluster_prompts(dat, True, False)
        self.assertEqual(0 if hidden else 2, dat[21] >> 4 & 7, (a2, other, value))

  def test_cluster_lfa_cancel_with_a_chime_that_warns(self):
    # the LFA cancel takes its double chime along only where that chime alone may be hidden. Without one a lane line changes nothing
    self._engage()
    self._wheels(0)
    for field, value in CLUSTER_CHIME_WARNS:
      self.assertFalse(self._lfa_cancel_hidden(SOUNDS_4=2, **{field: value}), (field, value))
      self.assertEqual(field not in CLUSTER_COLLISION, self._lfa_cancel_hidden(**{field: value}), (field, value))

  def test_cluster_hide_prompts_together(self):
    # one copy may hide the hands-off text and its chime together, with the display edit; the other sounds stay
    self._engage()
    camera = {**CLUSTER_QUIET, "ALERTS_2": 1, "SOUNDS_4": 2}
    cam, _ = self._cluster(50, camera)
    hidden = cluster_frame(50, {**camera, "ALERTS_2": 0, "SOUNDS_4": 0})
    self.assertTrue(self._tx(cluster_copy(hidden, **self.ENGAGED_EDIT)))
    for sound in ("SOUNDS_1", "SOUNDS_2", "SOUNDS_3"):
      camera = {**CLUSTER_QUIET, "ALERTS_2": 1, sound: 3}
      cam, _ = self._cluster(51, camera)
      self.assertFalse(self._tx(cluster_copy(cluster_frame(51, {**camera, "ALERTS_2": 0, sound: 0}))), sound)
      self.assertTrue(self._tx(cluster_copy(cluster_frame(51, {**camera, "ALERTS_2": 0}))), sound)
    # the busy frame: the hands-off text may go, the departure prompt with openpilot longitudinal only, the chime never (ALERTS_1)
    cam, _ = self._cluster(52)
    self.assertTrue(self._tx(cluster_copy(cluster_frame(52, {"ALERTS_2": 0}))))
    cam, _ = self._cluster(53)
    self.assertEqual(self._longitudinal(), self._tx(cluster_copy(cluster_frame(53, {"ALERTS_2": 0, "ALERTS_5": 0}))))
    cam, _ = self._cluster(54)
    self.assertFalse(self._tx(cluster_copy(cluster_frame(54, {"SOUNDS_4": 0}))))

  def test_cluster_prompts_need_controls(self):
    # without controls every prompt is the camera's (with stock longitudinal no copy at all)
    self.safety.set_controls_allowed(False)
    camera = {**CLUSTER_QUIET, "ALERTS_2": 1, "SOUNDS_4": 2}
    for field in ("ALERTS_2", "SOUNDS_4"):
      cam, _ = self._cluster(60, camera)
      self.assertFalse(self._tx(cluster_copy(cluster_frame(60, {**camera, field: 0}))), field)
      self.assertEqual(self._longitudinal(), self._tx(cluster_copy(cam)), field)

  def test_cluster_scc_refusal_hidden_alone(self):
    # ALERTS_5 4 (smart cruise conditions not met) may go with controls and openpilot longitudinal; not one other bit with it
    base = {**CLUSTER_QUIET, "ALERTS_5": 4}
    busy = {**base, "ALERTS_1": 11, "ALERTS_3": 26, "ALERTS_4": 145, "FCA_ICON": 2, "FCA_ALT_ICON": 3, "FCA_IMAGE": 2, "BCA_LEFT": 2,
            "BCA_RIGHT": 2, "LCA_LEFT_ARROW": 1, "LCA_RIGHT_ARROW": 1, "SOUNDS_1": 1, "SOUNDS_2": 3, "SOUNDS_3": 1, "SOUNDS_4": 2}
    for controls in (False, True):
      self._reset_safety_hooks()
      if controls:
        self._engage()
      ok = controls and self._longitudinal()
      for camera in (base, busy, {**base, "SOUNDS_4": 2}, {**base, "SOUNDS_2": 3}):
        hidden = {**camera, "ALERTS_5": 0}
        self._cluster(70, camera)
        self.assertEqual(ok, self._tx(cluster_copy(cluster_frame(70, hidden))), (controls, camera))
        for field in camera:
          if camera[field] and field != "ALERTS_5" and field in busy:
            self._cluster(71, camera)
            self.assertFalse(self._tx(cluster_copy(cluster_frame(71, {**hidden, field: 0}))), (controls, field))
        self._cluster(72, camera)
        frame = cluster_frame(72, hidden)
        self.assertFalse(self._tx(cluster_copy(frame, counter=73)))
        self.assertFalse(self._tx(cluster_copy(frame, checksum=False)))
      # the red hands-on chime is hidden beside a hidden 5, never beside 4
      for prompt in (4, 5):
        camera = {**base, **dict.fromkeys(("FCA_ICON", "FCA_ALT_ICON", "FCA_IMAGE", "BCA_LEFT", "BCA_RIGHT", "LCA_LEFT_ARROW", "LCA_RIGHT_ARROW"), 0),
                  "ALERTS_5": prompt, "ALERTS_2": 2, "SOUNDS_2": 3}
        self._cluster(74, camera)
        self.assertEqual(ok and prompt == 5, self._tx(cluster_copy(cluster_frame(74, {**camera, "ALERTS_5": 0, "ALERTS_2": 0, "SOUNDS_2": 0}))),
                         (controls, prompt))

  LFA_CANCEL = {**CLUSTER_QUIET, "ALERTS_2": 3, "SOUNDS_2": 6}
  LFA_CANCEL_HIDDEN = {"ALERTS_2": 0, "SOUNDS_2": 0, "SOUNDS_4": 0}

  def _lfa_cancel_hidden(self, counter=90, **other):
    """may a copy hide the camera's LFA cancel in this frame, whole"""
    camera = {**self.LFA_CANCEL, **other}
    self._cluster(counter, camera)
    return bool(self._tx(cluster_copy(cluster_frame(counter, {**camera, **self.LFA_CANCEL_HIDDEN}))))

  def _wheels(self, speed):
    for _ in range(common.MAX_SAMPLE_VALS):
      self.assertTrue(self._rx(self._speed_msg(speed)))

  def test_cluster_lfa_cancel_whole_and_alone(self):
    # ALERTS_2 3 with its beep and chime: all or none, with controls, and beside nothing else
    self._wheels(0)
    for controls in (False, True):
      if controls:
        self._engage()
      for chime in (0, 2):
        self.assertEqual(controls, self._lfa_cancel_hidden(SOUNDS_4=chime), (controls, chime))
        camera = {**self.LFA_CANCEL, "SOUNDS_4": chime}
        for kept in ("ALERTS_2", "SOUNDS_2", "SOUNDS_4"):
          if camera[kept]:
            cam, _ = self._cluster(91, camera)
            self.assertFalse(self._tx(cluster_copy(cluster_frame(91, {**camera, **self.LFA_CANCEL_HIDDEN, kept: camera[kept]}))), kept)
            if controls:
              self.assertTrue(self._tx(cluster_copy(cam)))
    for field, value in (("ALERTS_1", 11), ("ALERTS_3", 12), ("ALERTS_3", 26), ("ALERTS_4", 145), ("ALERTS_5", 1), ("ALERTS_5", 4),
                         ("ALERTS_5", 5), ("FCA_ICON", 1), ("FCA_ALT_ICON", 1), ("FCA_IMAGE", 2), ("BCA_LEFT", 2), ("BCA_RIGHT", 2),
                         ("LCA_LEFT_ARROW", 1), ("LCA_RIGHT_ARROW", 1), ("SOUNDS_1", 1), ("SOUNDS_3", 1),
                         *(("SOUNDS_2", v) for v in range(16) if v != 6), *(("SOUNDS_4", v) for v in range(8) if v not in (0, 2)),
                         *(("ALERTS_2", v) for v in range(4, 32))):
      self.assertFalse(self._lfa_cancel_hidden(**{field: value}), (field, value))
    # beside a hold prompt that is hidden too, which only openpilot longitudinal may
    self.assertEqual(self._longitudinal(), self._hidden_beside_hold())

  def _hidden_beside_hold(self):
    camera = {**self.LFA_CANCEL, "ALERTS_5": 5}
    self._cluster(92, camera)
    return bool(self._tx(cluster_copy(cluster_frame(92, {**camera, **self.LFA_CANCEL_HIDDEN, "ALERTS_5": 0}))))

  def test_cluster_lfa_cancel_window(self):
    # 50 real MDPS frames from the last accepted steer request, 60 from the last wheel speeds of a stop, whichever ends later.
    # A stop: 0.5 m/s, between two steps of the wheel speeds (0.03125 km/h)
    self._engage()
    self._wheels(10)
    for _ in range(50):
      self._real_mdps(lv2=1, angle=0)
    self.assertFalse(self._lfa_cancel_hidden())
    for refresh, window in (("steer", 50), ("level 1", 0), ("refused", 0), ("stop", 60), ("0.495 m/s", 60), ("0.504 m/s", 0), ("stop, steer", 60)):
      for frames in (1, 49, 50, 59, 60):
        self._wheels(10)
        for _ in range(60):
          self._real_mdps(lv2=1, angle=0)
        self._reset_angle_measurement(0)
        self.safety.set_controls_allowed(True)
        if refresh == "refused":
          self.assertFalse(self._tx(self._angle_cmd_msg(80, True, increment_timer=False)))
        elif refresh[0].isdigit() or refresh.startswith("stop"):
          self._wheels(0 if refresh.startswith("stop") else float(refresh.split()[0]))
          self._rx(self._speed_msg(10))
        if refresh in ("steer", "level 1", "stop, steer"):
          self.safety.set_desired_angle_last(0)
          self.assertTrue(self._tx(self._angle_cmd_msg(0, refresh != "level 1", increment_timer=False)), refresh)
        for _ in range(frames):
          self._real_mdps(lv2=1, angle=0)
        self.assertEqual(frames < window, self._lfa_cancel_hidden(), (refresh, frames))

  def test_cluster_copy_counter_and_checksum(self):
    self._engage()
    cam, _ = self._cluster(77)
    for counter in range(256):
      if counter != 77:
        self.assertFalse(self._tx(cluster_copy(cam, counter=counter, **self.ENGAGED_EDIT)), counter)
    self.assertFalse(self._tx(cluster_copy(cam, checksum=False, **self.ENGAGED_EDIT)))
    self.assertTrue(self._tx(cluster_copy(cam, **self.ENGAGED_EDIT)))

  def test_cluster_counter_rollover(self):
    self._engage()
    for counter in (253, 254, 255, 0, 1, 2):
      cam, _ = self._cluster(counter)
      self.assertTrue(self._tx(cluster_copy(cam, **self.ENGAGED_EDIT)), counter)

  def test_cluster_one_copy_per_frame(self):
    # a duplicate copy is refused; so is a late copy of a frame the camera has since replaced
    self._engage()
    old, _ = self._cluster(1)
    self.assertTrue(self._tx(cluster_copy(old, **self.ENGAGED_EDIT)))
    self.assertFalse(self._tx(cluster_copy(old, **self.ENGAGED_EDIT)))  # duplicate
    self.assertFalse(self._tx(cluster_copy(old)))                       # nor an unmodified one
    new, fwd = self._cluster(2)
    self.assertFalse(fwd)
    self.assertFalse(self._tx(cluster_copy(old, **self.ENGAGED_EDIT)))  # the replaced frame
    self.assertTrue(self._tx(cluster_copy(new, **self.ENGAGED_EDIT)))

  def test_cluster_copy_needs_a_valid_camera_frame(self):
    self._engage()
    edit = self.ENGAGED_EDIT
    self.assertFalse(self._tx(cluster_copy(cluster_frame(5), **edit)))  # none seen yet
    good, _ = self._cluster(5)
    bad = bytearray(cluster_frame(6))
    bad[0] ^= 0xFF
    deliver_cluster(self.safety, bytes(bad))
    self.assertFalse(self._tx(cluster_copy(good, **edit)))  # the bad-checksum frame replaced it: nothing to copy
    self.assertFalse(self._tx(cluster_copy(bytes(bad), **edit)))
    # wrong length: a 24-byte frame with its own valid checksum, and a copy of it padded with zeros to 32
    short = bytearray(cluster_frame(7)[:24])
    short[0:2] = hkg_can_fd_checksum(CLUSTER, None, short).to_bytes(2, "little")
    deliver_cluster(self.safety, bytes(short))
    self.assertFalse(self._tx(cluster_copy(bytes(short) + bytes(8), **edit)))
    self.assertFalse(self._tx(cluster_copy(cluster_frame(7), **edit)))
    cam, _ = self._cluster(8)
    self.assertTrue(self._tx(cluster_copy(cam, **edit)))
    # only the camera's bus: a 0x161 on bus 0 or 1 is never copied, and our copy goes on bus 0 only
    for bus in (0, 1):
      deliver_cluster(self.safety, cluster_frame(9), bus=bus)
      self.assertFalse(self._tx(cluster_copy(cluster_frame(9), **edit)), bus)
    cam, _ = self._cluster(10)
    for bus in (1, 2, 3):
      self.assertFalse(self._tx(cluster_copy(cam, bus=bus, **edit)), bus)

  def test_cluster_forwarding(self):
    # the camera's own frame is blocked only for the one frame after an accepted copy: a stalled or crashed openpilot loses
    # the cluster one frame, then the camera's frames pass unchanged
    self._engage()
    cam, fwd = self._cluster(1)
    self.assertTrue(fwd)                                        # nothing copied yet
    for counter in range(2, 8):
      self.assertTrue(self._tx(cluster_copy(cam, **self.ENGAGED_EDIT)))
      cam, fwd = self._cluster(counter)
      self.assertFalse(fwd, counter)                            # the copy stands in for it
    for counter in range(8, 14):                                # openpilot stops copying
      cam, fwd = self._cluster(counter)
      self.assertTrue(fwd, counter)
    # copies resume: the first follows a forwarded frame (that counter reaches the cluster twice, once), then blocking
    self.assertTrue(self._tx(cluster_copy(cam, **self.ENGAGED_EDIT)))
    cam, fwd = self._cluster(14)
    self.assertFalse(fwd)

  def test_cluster_late_copy(self):
    # openpilot a frame late: the camera's next frame is forwarded, the late copy refused, the next copy restarts
    self._engage()
    first, _ = self._cluster(1)
    self.assertTrue(self._tx(cluster_copy(first, **self.ENGAGED_EDIT)))
    late, fwd = self._cluster(2)
    self.assertFalse(fwd)                                       # blocked: its copy is expected
    nxt, fwd = self._cluster(3)
    self.assertTrue(fwd)                                        # no copy came: forwarded
    self.assertFalse(self._tx(cluster_copy(late, **self.ENGAGED_EDIT)))  # the late copy: refused
    self.assertTrue(self._tx(cluster_copy(nxt, **self.ENGAGED_EDIT)))
    _, fwd = self._cluster(4)
    self.assertFalse(fwd)

  def test_cluster_refused_copy_does_not_block(self):
    # only an accepted copy keeps the camera's frame from the cluster: a refused one (collision warning edited) never does
    self._engage()
    cam, _ = self._cluster(1)
    for counter in range(2, 6):
      self.assertFalse(self._tx(cluster_copy(cluster_frame(counter - 1, {"ALERTS_1": 0}), **self.ENGAGED_EDIT)))
      cam, fwd = self._cluster(counter)
      self.assertTrue(fwd, counter)

  def test_cluster_copy_reset_by_init(self):
    self._engage()
    cam, _ = self._cluster(1)
    self.assertTrue(self._tx(cluster_copy(cam, **self.ENGAGED_EDIT)))
    self._reset_safety_hooks()
    self.assertEqual(0, self.safety.safety_fwd_hook(2, CLUSTER))  # forwarded again
    self.assertFalse(self._tx(cluster_copy(cam)))                 # nothing captured since init


def deliver_cluster(safety, dat: bytes, bus: int = 2) -> bool:
  """a CCNC_0x161 arrives as the panda's RX interrupt sees it (fwd hook, RX hook, rx_tx hook): True if it is forwarded"""
  msg = libsafety_py.make_CANPacket(CLUSTER, bus, dat)
  fwd = safety.safety_fwd_hook(bus, CLUSTER)
  safety.safety_rx_hook(msg)
  assert not safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *"))  # nothing is ever sent behind it
  return fwd != -1


class TestHyundaiCanfdAngleSteeringStockLongBase(TestHyundaiCanfdAngleSteeringBase):
  # stock longitudinal: the camera's SCC is real, so the copy keeps its set speed and colors; only LFA_ICON (green while
  # openpilot steers) and the hidden prompts may differ
  ENGAGED_EDIT = {"lfa": 2}

  def _engage(self):
    self.safety.set_controls_allowed(True)

  def test_cluster_copy_stock_long(self):
    # LFA green with controls; the camera's frame after an accepted copy is blocked, the copy stands in for it
    self._engage()
    cam, fwd = self._cluster(10, {"LFA_ICON": 0})
    self.assertTrue(fwd)
    self.assertTrue(self._tx(cluster_copy(cam, lfa=2)))
    cam, fwd = self._cluster(11, {"LFA_ICON": 0})
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cam, lfa=2)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x160))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, CLUSTER))

  def test_cluster_stock_long_keeps_the_scc_display(self):
    # set speed, SETSPEED and SETSPEED_HUD are the camera's whatever the state; LFA_ICON the camera's or 2 with controls (no
    # standby gray: the camera's MAIN is not the panda's gate here)
    camera = {"SETSPEED": 3, "SETSPEED_HUD": 3, "SETSPEED_SPEED": 30, "LFA_ICON": 0}
    for controls in (False, True):
      self.safety.set_controls_allowed(controls)
      for field, values in (("setspeed", range(16)), ("hud", range(8)), ("speed", (0, 8, 25, 29, 31, 145, 254, 255)),
                            ("lfa", range(8))):
        for value in values:
          cam, _ = self._cluster(30, camera)
          own = {"setspeed": 3, "hud": 3, "speed": 30, "lfa": 0}[field]
          allowed = controls and (value == own or (field == "lfa" and value == 2))
          self.assertEqual(allowed, self._tx(cluster_copy(cam, **{field: value})), (controls, field, value))

  def test_cluster_copy_every_bit_stock_long(self):
    # every bit outside LFA_ICON and the hideable prompts is the camera's, the set speed group included
    self._engage()
    for bit in range(16, CLUSTER_LEN * 8):
      if bit in CLUSTER_LFA_BITS or bit in CLUSTER_PROMPT_BITS:
        continue
      cam, _ = self._cluster(10)
      self.assertFalse(self._tx(cluster_copy(cam, lfa=2, flip_bit=bit)), f"{bit=}")
      self.assertTrue(self._tx(cluster_copy(cam, lfa=2)), f"{bit=}")

  def test_cluster_engaged_lfa_ends_with_controls(self):
    self._engage()
    cam, _ = self._cluster(1, {"LFA_ICON": 0})
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(cluster_copy(cam, lfa=2)))
    self.assertFalse(self._tx(cluster_copy(cam, lfa=1)))
    self.assertFalse(self._tx(cluster_copy(cam)))  # no copy without controls: the frame was forwarded

  def test_cluster_unchanged_copy_keeps_the_next_frame(self):
    # invariant A, the panda's half: with controls an unchanged copy (engaged, nothing to edit yet) keeps the camera's next
    # frame from the cluster like any accepted copy, so a hands-off prompt appearing in it never reaches the cluster before
    # its edited copy
    self._engage()
    cam, fwd = self._cluster(1, {**CLUSTER_QUIET, "LFA_ICON": 0})
    self.assertTrue(fwd)
    self.assertTrue(self._tx(cluster_copy(cam)))
    prompt = {**CLUSTER_QUIET, "LFA_ICON": 0, "ALERTS_2": 1, "SOUNDS_4": 2}
    cam, fwd = self._cluster(2, prompt)
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cluster_frame(2, {**prompt, "ALERTS_2": 0, "SOUNDS_4": 0}))))

  def test_cluster_stock_long_disengaged_never_blocks(self):
    # without controls no copy, unchanged or not, is accepted, so none blocks the camera's next frame: a late controller can
    # not drop a one-frame warning (the camera's frames reach the cluster as without the copy)
    self.safety.set_controls_allowed(False)
    for counter in range(1, 6):
      values = {"ALERTS_1": 11} if counter == 3 else {}
      cam, fwd = self._cluster(counter, values)
      self.assertTrue(fwd, counter)
      self.assertFalse(self._tx(cluster_copy(cam)), counter)

  def test_cluster_stock_long_trailing_copy(self):
    # controls end: the frame the last accepted copy blocked gets one more copy (the grace, unchanged or as checked under
    # controls); it blocks nothing, the frames after it are the camera's own and no copy is accepted for them
    self._engage()
    cam, _ = self._cluster(1, {"LFA_ICON": 0})
    self.assertTrue(self._tx(cluster_copy(cam, lfa=2)))
    self.safety.set_controls_allowed(False)
    cam, fwd = self._cluster(2, {"LFA_ICON": 0, "ALERTS_1": 11})
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cam)))  # the grace: the blocked frame, its warning in the copy
    for counter in (3, 4):
      cam, fwd = self._cluster(counter, {"LFA_ICON": 0})
      self.assertTrue(fwd, counter)
      self.assertFalse(self._tx(cluster_copy(cam)), counter)


class TestHyundaiCanfdAngleSteering(TestHyundaiCanfdAngleSteeringStockLongBase):
  pass


CAMERA_SCC_PERIOD_US = 20000  # the camera's SCC_CONTROL, 50 Hz


class TestHyundaiCanfdAngleSteeringLong(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdAngleSteeringBase):

  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG | ANGLE_STEERING
  TX_MSGS = TestHyundaiCanfdAngleSteeringBase.TX_MSGS

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1A0, 0xCB)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0x12A, 0x1E0, 0x1A0, 0xCB]}  # 0xEA: real MDPS never reaches the camera

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  CAMERA_MAIN_FRESH_FRAMES = 10  # HYUNDAI_CAMERA_MAIN_FRESH_FRAMES, in real MDPS frames

  def setUp(self):
    # the camera's MAIN as a live camera shows it before each PT frame (every RX frame checks that the camera's MAIN is valid
    # and recent, and the stock tests set controls and steer for many frames); None: the test sends the camera's SCC_CONTROL
    self.camera_main: int | None = 1
    self.camera_scc_packer = common.CANPackerSafety(self.DBC)  # its own counter: our SCC_CONTROL shares the address
    self.camera_t: int | None = None  # safety clock of the live camera's last frame
    self.__class__.cnt_angle_cmd = 0  # the commands' clock starts with each test, not where the last test left it
    super().setUp()

  def _camera_scc(self, main, acc_mode=0):
    msg = self.camera_scc_packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": main, "ACCMode": acc_mode})
    return self.safety.safety_rx_hook(msg)

  def _live_camera(self):
    # a live camera sends every 20 ms: the stock tests move the clock with their commands and set_timer, so the frames the
    # camera sent meanwhile are delivered first, each on its own time (the check reads the gap from the previous one)
    if self.camera_main is None:
      return
    now = self.safety.microsecond_timer_get()
    if self.camera_t is not None and self.camera_t <= now:
      t = self.camera_t + CAMERA_SCC_PERIOD_US
      while t < now:
        self.safety.set_timer(t)
        self._camera_scc(self.camera_main)
        t += CAMERA_SCC_PERIOD_US
      self.safety.set_timer(now)
    self._camera_scc(self.camera_main)
    self.camera_t = now

  def _rx(self, msg):
    if msg.bus == self.PT_BUS:
      self._live_camera()
    return super()._rx(msg)

  def _tx(self, msg):
    self._live_camera()
    return super()._tx(msg)

  # these compare the state an RX frame leaves with and without a change to it: no camera frame in between
  def test_rx_checksum(self):
    self.camera_main = None
    super().test_rx_checksum()

  def test_rx_counter(self):
    self.camera_main = None
    super().test_rx_counter()

  def test_rx_reads_only_signal_bits(self):
    self.camera_main = None
    super().test_rx_reads_only_signal_bits()

  def test_rx_checks_unused_msgs(self):
    self.camera_main = None
    super().test_rx_checks_unused_msgs()

  def _press_set(self):
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))

  def _mdps(self, n):
    for _ in range(n):
      self._rx(self._angle_meas_msg(0))

  def test_set_needs_the_camera_main(self):
    # the camera boots with MAIN off and is silent until it sends: SET / RES grant nothing until its SCC_CONTROL shows MAIN on
    self.camera_main = None
    for btn in (Buttons.SET, Buttons.RESUME):
      self._reset_safety_hooks()
      self._rx(self._button_msg(btn))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed(), "no camera SCC_CONTROL yet")
      self.assertTrue(self._camera_scc(0))
      self._rx(self._button_msg(btn))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed(), "camera MAIN off")
      self.assertTrue(self._camera_scc(1))
      self._rx(self._button_msg(btn))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertTrue(self.safety.get_controls_allowed(), "camera MAIN on")
      self.assertTrue(self.safety.get_acc_main_on())

  def test_camera_main_off_exits(self):
    # MAIN switched off while engaged: the camera's next SCC_CONTROL exits, whatever its ACCMode
    for acc_mode in (0, 1, 2, 4):
      self.camera_main = 1
      self._press_set()
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self._camera_scc(1, acc_mode))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self._camera_scc(0, acc_mode))
      self.assertFalse(self.safety.get_controls_allowed(), acc_mode)

  def test_main_toggled_while_engaged(self):
    # off -> on again does not re-enter: only the driver's next SET / RES does
    self._press_set()
    self.camera_main = None
    self._camera_scc(0)
    self.assertFalse(self.safety.get_controls_allowed())
    self._camera_scc(1)
    self._mdps(3)
    self._camera_scc(1)
    self.assertFalse(self.safety.get_controls_allowed())
    self._press_set()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_stale_camera_scc_exits(self):
    # counted in real MDPS frames: the camera's SCC_CONTROL every 2 keeps controls; none for CAMERA_MAIN_FRESH_FRAMES exits,
    # and SET grants nothing until a fresh frame shows MAIN on again
    self._press_set()
    self.camera_main = None
    for _ in range(50):
      self._camera_scc(1)
      self._mdps(2)
    self.assertTrue(self.safety.get_controls_allowed())
    self._camera_scc(1)
    self._mdps(self.CAMERA_MAIN_FRESH_FRAMES - 1)
    self.assertTrue(self.safety.get_controls_allowed())
    self._mdps(1)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_acc_main_on())
    self._press_set()
    self.assertFalse(self.safety.get_controls_allowed(), "stale MAIN is not on")
    self._camera_scc(1)
    self._press_set()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_invalid_camera_scc_exits(self):
    # a bad checksum or broken counter on the camera's SCC_CONTROL exits (RX check), as a missing one does after 1 s
    self._press_set()
    self.camera_main = None
    msg = self.camera_scc_packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": 1})
    msg.data[0] ^= 0xFF
    self.assertFalse(self.safety.safety_rx_hook(msg))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_invalid_camera_scc_clears_the_main(self):
    # review r1: an invalid camera SCC_CONTROL never reaches the RX hook, so it cannot overwrite MAIN itself; the last MAIN on
    # must not stand while the check is invalid: SET grants nothing until a valid frame shows MAIN on again
    def bad_checksum():
      msg = self.camera_scc_packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": 1})
      msg.data[0] ^= 0xFF
      self.assertFalse(self.safety.safety_rx_hook(msg))

    def repeated_counter():
      msg = self.camera_scc_packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": 1})
      for _ in range(10):  # the same counter again and again: past MAX_WRONG_COUNTERS
        self.safety.safety_rx_hook(msg)
      self.assertFalse(self.safety.safety_rx_hook(msg))

    for break_check in (bad_checksum, repeated_counter):
      self._reset_safety_hooks()
      self.camera_main = None
      self.assertTrue(self._camera_scc(1))
      self._press_set()
      self.assertTrue(self.safety.get_controls_allowed())
      break_check()
      self.assertFalse(self.safety.get_controls_allowed())
      self._press_set()  # valid button frames, the camera check still invalid
      self.assertFalse(self.safety.get_controls_allowed(), break_check.__name__)
      self.assertFalse(self.safety.get_acc_main_on(), break_check.__name__)
      for _ in range(10):  # valid frames again (counters recover one per frame)
        self._camera_scc(1)
      self._press_set()
      self.assertTrue(self.safety.get_controls_allowed(), break_check.__name__)

  def test_camera_main_expires_by_the_clock(self):
    # review r1: the frame count runs on real MDPS frames; with those stopped too, MAIN still expires after
    # HYUNDAI_CAMERA_MAIN_MAX_AGE_US while the buttons keep coming
    max_age_us = 100000
    self.camera_main = None
    for age_us, granted in ((max_age_us, True), (max_age_us + 1, False)):
      self._reset_safety_hooks()
      self.safety.set_timer(1000)
      self.assertTrue(self._camera_scc(1))
      self.safety.set_timer(1000 + age_us)
      self._press_set()
      self.assertEqual(granted, self.safety.get_controls_allowed(), age_us)
      self.assertEqual(granted, self.safety.get_acc_main_on(), age_us)
    # engaged: a button frame after the camera went silent with the MDPS exits controls
    self._reset_safety_hooks()
    self.safety.set_timer(1000)
    self._camera_scc(1)
    self._press_set()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_timer(1000 + max_age_us + 1)
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())
    self._camera_scc(1)
    self._press_set()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_receive_gap_exits_whichever_frame_ends_it(self):
    # review r2: after a gap past HYUNDAI_CAMERA_MAIN_MAX_AGE_US with no frames at all, the first frame back exits controls,
    # the camera's own MAIN-on SCC_CONTROL as well as an MDPS frame; the camera's frame only re-arms MAIN for the next SET
    max_age_us = 100000
    self.camera_main = None
    for first_back in ('camera', 'mdps'):
      for gap_us, exits in ((max_age_us, False), (max_age_us + 1, True), (150000, True)):
        self._reset_safety_hooks()
        self.safety.set_timer(1000)
        self.assertTrue(self._camera_scc(1))
        self._press_set()
        self.assertTrue(self.safety.get_controls_allowed())
        self.safety.set_timer(1000 + gap_us)
        if first_back == 'camera':
          self.assertTrue(self._camera_scc(1))
        else:
          self.assertTrue(self._rx(self._angle_meas_msg(0)))
        self.assertEqual(not exits, self.safety.get_controls_allowed(), (first_back, gap_us))
        if first_back == 'camera':
          self.assertTrue(self.safety.get_acc_main_on(), "the late frame re-arms MAIN")
          self._press_set()
          self.assertTrue(self.safety.get_controls_allowed(), (first_back, gap_us))

  def test_camera_main_is_read_on_bus_2_only(self):
    # our own SCC_CONTROL (MainMode_ACC 1, bus 0) never stands in for the camera's
    self.camera_main = None
    self._reset_safety_hooks()
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", 0, {"MainMode_ACC": 1}))
    self._press_set()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_engaged_acc_mode_needs_controls(self):
    # with aReq 0 the accel check passes; ACCMode still says engaged (1) or override (2) to the ESC: only with controls
    for controls_allowed in (False, True):
      for gas in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._user_gas_msg(1 if gas else 0))
        for mode in range(8):
          msg = self.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": mode, "aReqRaw": 0, "aReqValue": 0})
          self.assertEqual(mode == 0 or controls_allowed, self._tx(msg), (controls_allowed, gas, mode))

  def test_engaged_acc_mode_rule_is_the_angle_mode_only(self):
    # other CAN-FD camera-SCC longitudinal cars keep the upstream accel-only check
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.SAFETY_PARAM & ~ANGLE_STEERING)
    self.safety.set_controls_allowed(False)
    msg = self.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": 1, "aReqRaw": 0, "aReqValue": 0})
    self.assertTrue(self._tx(msg))

  def test_camera_main_gate_does_not_outlive_the_mode(self):
    # the gate is mode setup, not mode state: a hyundai (CAN) longitudinal mode set after this one engages on SET without any
    # camera SCC_CONTROL, as it always did
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    can_packer = common.CANPackerSafety("hyundai_can_generated")
    for buttons in (Buttons.SET, Buttons.NONE):
      self.safety.safety_rx_hook(can_packer.make_can_msg_safety("CLU11", 0, {"CF_Clu_CruiseSwState": buttons}))
    self.assertTrue(self.safety.get_controls_allowed())

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {"aReqRaw": accel, "aReqValue": accel if accel_value is None else accel_value}
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    # the camera-SCC harness disables no ECU
    super().test_tester_present_allowed(ecu_disable=False)

  def test_camera_fca_forwarded(self):
    # ADRV_0x160 carries the camera's FCA (AEB) stage and fault bit on the Ioniq 9: with openpilot longitudinal the camera's
    # frame still reaches the car, whatever the controls state, and openpilot cannot replace or block it
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x160))
      for bus in range(4):
        self.assertFalse(self._tx(common.make_msg(bus, 0x160, 16)), (controls_allowed, bus))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1A0))  # SCC_CONTROL stays openpilot's

  # *** cluster display copy (CCNC_0x161 on bus 0) ***
  # The ccNC cluster draws the set speed, its color and the LFA icon from the camera's 0x161, which also carries every OEM
  # warning and chime. openpilot sends one copy of each camera frame with only SETSPEED_SPEED, SETSPEED / SETSPEED_HUD and
  # LFA_ICON (bits 224-226) its own; the camera's own frame is kept from the cluster for one camera frame per accepted copy.

  ENGAGED_EDIT = {"setspeed": 3}

  def _engage(self):
    self._press_set()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_cluster_copy(self):
    # engaged: set speed 25 (below the camera's 30 floor) in white, LFA green. The camera's frame before the first copy
    # reaches the cluster; the one after it is blocked, the copy stands in for it
    self._engage()
    cam, fwd = self._cluster(10)
    self.assertTrue(fwd)
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=3, hud=3, speed=25, lfa=2)))
    cam, fwd = self._cluster(11)
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=3, hud=3, speed=25, lfa=2)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x160))  # ADRV_0x160 (FCA) and neighbors still forward
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x162))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, CLUSTER))  # a 0x161 from the car side is not ours to block

  def test_cluster_copy_every_bit(self):
    # every bit outside the display fields and the hideable prompts is the camera's: the counter, every other warning, pop-up
    # and chime, LFA_ICON bit 227
    self._engage()
    cam, _ = self._cluster(10)
    self.assertFalse(self._tx(cluster_copy(cam, checksum=False)))
    for bit in range(16, CLUSTER_LEN * 8):
      if bit in CLUSTER_COPY_BITS or bit in CLUSTER_PROMPT_BITS:
        continue
      self._reset_safety_hooks()
      self._engage()
      cam, _ = self._cluster(10)
      self.assertFalse(self._tx(cluster_copy(cam, setspeed=3, flip_bit=bit)), f"{bit=}")
      self.assertTrue(self._tx(cluster_copy(cam, setspeed=3)), f"{bit=}")  # the same copy unflipped

  def test_cluster_copy_keeps_warnings(self):
    # a copy that clears or invents a warning, pop-up or chime is refused, engaged or not (the hideable prompts:
    # test_cluster_prompts_every_value; in this busy frame SOUNDS_4 stays, beside ALERTS_1)
    self._engage()
    for field, value in (("ALERTS_1", 0), ("ALERTS_2", 3), ("ALERTS_3", 0), ("ALERTS_4", 0), ("ALERTS_5", 4), ("SOUNDS_1", 0),
                         ("SOUNDS_2", 0), ("SOUNDS_3", 0), ("SOUNDS_4", 0), ("FCA_ICON", 2), ("BCA_LEFT", 0), ("DAW_ICON", 0),
                         ("LCA_RIGHT_ICON", 0), ("HDA_ICON", 2), ("LKA_ICON", 4), ("MUTE", 1)):
      cam, _ = self._cluster(20)
      edited = cluster_frame(20, {field: value})
      self.assertNotEqual(cam, edited, field)
      self.assertFalse(self._tx(cluster_copy(edited, setspeed=3)), field)
      self.assertTrue(self._tx(cluster_copy(cam, setspeed=3)), field)

  def test_cluster_copy_colors(self):
    # SETSPEED / SETSPEED_HUD: the camera's, 1 (gray) with the camera's MAIN on, 3 (white) with controls. LFA_ICON: the
    # camera's, 1 with MAIN on, 2 (green) with controls
    camera = {"SETSPEED": 6, "SETSPEED_HUD": 5, "LFA_ICON": 5}
    for main_on, controls in ((False, False), (True, False), (True, True)):
      for field, width in (("setspeed", 4), ("hud", 3), ("lfa", 3)):
        for value in range(2 ** width):
          self._reset_safety_hooks()
          self.camera_main = 1 if main_on else 0
          if controls:
            self._engage()
          cam, _ = self._cluster(30, camera)
          own = {"setspeed": 6, "hud": 5, "lfa": 5}[field]
          engaged = 2 if field == "lfa" else 3
          allowed = value == own or (value == 1 and main_on) or (value == engaged and controls)
          self.assertEqual(allowed, self._tx(cluster_copy(cam, **{field: value})), (main_on, controls, field, value))

  def test_cluster_set_speed(self):
    # any set speed, below 30 too, but only beside openpilot's cruise state (SETSPEED 1 with MAIN on, 3 with controls)
    self.camera_main = 0
    cam, _ = self._cluster(40)
    self.assertFalse(self._tx(cluster_copy(cam, speed=25)))           # MAIN off: the camera's set speed stays
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=1, speed=25)))
    self._reset_safety_hooks()
    self.camera_main = 1
    for speed in (0, 8, 15, 29, 30, 145, 254, 255):
      cam, _ = self._cluster(41)
      self.assertFalse(self._tx(cluster_copy(cam, setspeed=0, speed=speed)) and speed != 30, speed)  # 0 is not our state
      cam, _ = self._cluster(42)
      self.assertTrue(self._tx(cluster_copy(cam, setspeed=1, speed=speed)), speed)
      cam, _ = self._cluster(43)
      self.assertFalse(self._tx(cluster_copy(cam, setspeed=3, speed=speed)), speed)  # white needs controls
    self._engage()
    for speed in (0, 8, 25, 30, 145, 255):
      cam, _ = self._cluster(44)
      self.assertTrue(self._tx(cluster_copy(cam, setspeed=3, speed=speed)), speed)
      cam, _ = self._cluster(45, {"SETSPEED": 3})
      self.assertTrue(self._tx(cluster_copy(cam, speed=speed)), speed)  # the camera's own white, now with controls

  def test_cluster_copy_max_age(self):
    # a copy within CLUSTER_COPY_MAX_AGE_US of its camera frame (the camera silent meanwhile), not later
    for age_us, allowed in ((CLUSTER_COPY_MAX_AGE_US - 1, True), (CLUSTER_COPY_MAX_AGE_US, False)):
      self._reset_safety_hooks()
      self.camera_main = 1
      self._engage()
      cam, _ = self._cluster(3)
      self.safety.set_timer(self.safety.microsecond_timer_get() + age_us)
      self.camera_main = None  # nothing else in between
      self.assertEqual(allowed, self._tx(cluster_copy(cam, setspeed=1)), age_us)
    # the microsecond timer wraps: more than one safety tick apart is stale whatever the timer says
    self._reset_safety_hooks()
    self.camera_main = 1
    cam, _ = self._cluster(4)
    self.safety.safety_tick()
    self.safety.safety_tick()
    self.assertFalse(self._tx(cluster_copy(cam)))

  def test_cluster_engaged_color_ends_with_controls(self):
    # brake: controls exit at once, and so does the engaged color and the green LFA; standby stays (MAIN still on)
    self._engage()
    cam, _ = self._cluster(1)
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=3, speed=40)))
    self.assertFalse(self._tx(cluster_copy(cam, lfa=2)))
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=1, hud=1, speed=40, lfa=1)))

  def test_cluster_main_off_race_keeps_the_alert(self):
    # openpilot builds the copy of a blocked frame before it sees what the panda saw first: here the camera's MAIN goes off
    # with the camera's next 0x161, which carries a new warning. That frame is kept from the cluster, so its copy (still
    # engaged, green) is the only version of the warning: it is accepted on the state the last accepted copy was checked
    # under, for that one frame. The camera's next frame then passes (the grace never blocks), and copies resume on the
    # panda's own state
    for exit_by in ("main_off", "brake"):
      self._reset_safety_hooks()
      self.camera_main = 1
      self._engage()
      cam, fwd = self._cluster(1)
      self.assertTrue(fwd)
      self.assertTrue(self._tx(cluster_copy(cam, setspeed=3, hud=3, speed=40, lfa=2)))
      if exit_by == "main_off":
        self.camera_main = None
        self.assertTrue(self._camera_scc(0))
      else:
        self._rx(self._user_brake_msg(1))
      self.assertFalse(self.safety.get_controls_allowed(), exit_by)
      alert, fwd = self._cluster(2, {"ALERTS_2": 3, "SOUNDS_1": 1, "LFA_ICON": 3})
      self.assertFalse(fwd, exit_by)                                                         # blocked: the copy stands in
      self.assertFalse(self._tx(cluster_copy(alert, setspeed=3, hud=3, speed=40, lfa=2, flip_bit=8 * 9)), exit_by)
      self.assertTrue(self._tx(cluster_copy(alert, setspeed=3, hud=3, speed=40, lfa=2)), exit_by)  # the warning arrives
      nxt, fwd = self._cluster(3, {"ALERTS_2": 3, "SOUNDS_1": 1, "LFA_ICON": 3})
      self.assertTrue(fwd, exit_by)                                                          # the grace blocks nothing
      self.assertFalse(self._tx(cluster_copy(nxt, setspeed=3, hud=3, speed=40, lfa=2)), exit_by)  # no grace again
      self.assertFalse(self._tx(cluster_copy(nxt, lfa=2)), exit_by)
      self.assertTrue(self._tx(cluster_copy(nxt)), exit_by)                                  # the panda's state now

  def test_cluster_hide_grace_after_brake(self):
    # a blocked frame's copy built before the brake may still hide the hands-off text, for that one frame only
    self._engage()
    camera = {**CLUSTER_QUIET, "ALERTS_2": 1}
    cam, _ = self._cluster(1, camera)
    self.assertTrue(self._tx(cluster_copy(cluster_frame(1, CLUSTER_QUIET), setspeed=3, lfa=2)))
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    cam, fwd = self._cluster(2, camera)
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cluster_frame(2, CLUSTER_QUIET), setspeed=3, lfa=2)))  # the grace
    cam, fwd = self._cluster(3, camera)
    self.assertTrue(fwd)
    self.assertFalse(self._tx(cluster_copy(cluster_frame(3, CLUSTER_QUIET))))  # no grace again: the warning stays
    self.assertTrue(self._tx(cluster_copy(cam)))

  def test_cluster_standby_grace_after_main_off(self):
    # standby (gray, openpilot's set speed) needs the camera's MAIN: a blocked frame's copy may still show it once after MAIN
    # goes off; a copy accepted with MAIN off leaves no standby grace for the blocked frame after it
    camera = {"SETSPEED": 0, "SETSPEED_HUD": 0}
    cam, _ = self._cluster(1, camera)
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=1, hud=1, speed=40)))
    self.camera_main = None
    self.assertTrue(self._camera_scc(0))
    cam, fwd = self._cluster(2, camera)
    self.assertFalse(fwd)
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=1, hud=1, speed=40)))  # the grace
    cam, fwd = self._cluster(3, camera)
    self.assertTrue(fwd)
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=1, hud=1, speed=40)))
    self.assertTrue(self._tx(cluster_copy(cam)))                                # MAIN off: the camera's own
    cam, fwd = self._cluster(4, camera)
    self.assertFalse(fwd)
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=1, hud=1, speed=40)))  # no grace: accepted with MAIN off
    self.assertFalse(self._tx(cluster_copy(cam, speed=40)))
    self.assertTrue(self._tx(cluster_copy(cam)))

  def test_cluster_grace_only_for_a_blocked_frame(self):
    # a forwarded frame already reached the cluster: its copy gets no grace after controls exit
    self._engage()
    cam, _ = self._cluster(1)
    self.assertTrue(self._tx(cluster_copy(cam, setspeed=3, lfa=2)))
    for counter in (2, 3):
      cam, fwd = self._cluster(counter)  # 2 blocked, its copy missing; 3 forwarded
    self.assertTrue(fwd)
    self.camera_main = None
    self.assertTrue(self._camera_scc(0))
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=3)))
    self.assertFalse(self._tx(cluster_copy(cam, lfa=2)))
    self.assertTrue(self._tx(cluster_copy(cam)))
    # that copy was accepted with controls off: the blocked frame after it gets no engaged grace either
    cam, fwd = self._cluster(4)
    self.assertFalse(fwd)
    self.assertFalse(self._tx(cluster_copy(cam, setspeed=3)))
    self.assertFalse(self._tx(cluster_copy(cam, lfa=2)))
    self.assertTrue(self._tx(cluster_copy(cam)))

  def test_cluster_copy_in_stock_long(self):
    # the same angle mode with stock longitudinal: the camera's SCC display stays (no white, no set speed, no departure prompt
    # hidden), LFA green with controls is the copy's only display edit
    self.camera_main = None  # stock longitudinal: the camera's SCC_CONTROL is its cruise state, not sent here
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.SAFETY_PARAM & ~HyundaiSafetyFlags.LONG)
    self.safety.set_controls_allowed(True)
    for counter in range(3):
      cam, fwd = self._cluster(counter, {"LFA_ICON": 0})
      self.assertEqual(counter == 0, fwd)
      self.assertFalse(self._tx(cluster_copy(cam, setspeed=3)))
      self.assertFalse(self._tx(cluster_copy(cam, speed=40)))
      self.assertFalse(self._tx(cluster_copy(cluster_frame(counter, {"LFA_ICON": 0, "ALERTS_5": 0}), lfa=2)))
      self.assertTrue(self._tx(cluster_copy(cluster_frame(counter, {"LFA_ICON": 0, "ALERTS_2": 0}), lfa=2)))

  def test_camera_fca_seen_on_the_car_bus_is_not_a_relay_fault(self):
    # the forwarded frame is not relay-checked any more; SCC_CONTROL still is
    self._rx(common.make_msg(0, 0x160, 16))
    self.assertFalse(self.safety.get_relay_malfunction())
    self._rx(common.make_msg(0, 0x1A0, 32))
    self.assertTrue(self.safety.get_relay_malfunction())


class TestHyundaiCanfdAngleSteeringLongAltButtons(TestHyundaiCanfdAngleSteeringLong):
  # the same angle longitudinal mode on the alternative button message: the camera MAIN gate needs its own RX list
  SAFETY_PARAM = TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_ALT_BUTTONS

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {"CRUISE_BUTTONS": buttons, "ADAPTIVE_CRUISE_MAIN_BTN": main_button}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS if bus is None else bus, values)


# the generic suite with the SPAS2 blinker piggyback on (its behavior in test_hyundai_canfd_spas_piggyback.py): SPAS2 is allowed
# on bus 0 without a relay check (the parking ECU always sends it) and forwarding is unchanged
class TestHyundaiCanfdAngleSteeringSpas(TestHyundaiCanfdAngleSteeringStockLongBase):
  SAFETY_PARAM = TestHyundaiCanfdAngleSteeringBase.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK
  TX_MSGS = TestHyundaiCanfdAngleSteeringBase.TX_MSGS + [[0x16A, 0]]


class TestHyundaiCanfdAngleSteeringLongSpas(TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK
  TX_MSGS = TestHyundaiCanfdAngleSteeringLong.TX_MSGS + [[0x16A, 0]]


class TestHyundaiCanfdAngleFlagIgnoredBase(common.SafetyTestBase):
  """The angle flag outside the camera-SCC harness allows no LFA_ALT and keeps the torque checks on the steering message"""

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  STEER_MSG = ""
  STEER_BUS = 0

  def test_no_lfa_alt(self):
    self.safety.set_controls_allowed(True)
    for bus in range(3):
      for active in (1, 2):
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("LFA_ALT", bus, {"ADAS_ActvACILvl2Sta": active})))

  def test_no_mdps_copy(self):
    # no MDPS to the camera, and the real one always forwarded
    real = self.packer.make_can_msg("MDPS", 0, {})[1]
    for bus in range(3):
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0xEA, bus, real)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0xEA))

  def test_torque_checked(self):
    # the steering message keeps the torque rules: a small torque request only while engaged (the angle cars' rule
    # would refuse any torque request)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      msg = self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, {"StrTqReqVal": 1, "ActToiSta": 1})
      self.assertEqual(controls_allowed, self._tx(msg))


class TestHyundaiCanfdAngleFlagRadarSCC(TestHyundaiCanfdAngleFlagIgnoredBase):
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | ANGLE_STEERING
  STEER_MSG = "LFA"


class TestHyundaiCanfdAngleFlagLKASteering(TestHyundaiCanfdAngleFlagIgnoredBase):
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | ANGLE_STEERING
  STEER_MSG = "LKAS"


if __name__ == "__main__":
  unittest.main()
