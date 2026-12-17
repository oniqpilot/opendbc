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

  TX_MSGS = [[0x12A, 0], [0x1A0, 0], [0x1CF, 2], [0x1E0, 0], [0xCB, 0], [0xEA, 2]]  # no ADRV_0x160: the camera's FCA passes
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
    # The camera's own 0xEA and neighbouring addresses always forward.
    self._camera_lfa_alt(1)
    real = self._real_mdps(lv2=2)
    self.assertFalse(self._camera_gets_real_mdps())      # blocked before the first copy (one is expected)
    for _ in range(5):
      self.assertTrue(self._tx(self._copy(real, 1)))     # each copy resets the un-block counter
      real = self._real_mdps(lv2=2)
      self.assertFalse(self._camera_gets_real_mdps())    # still blocked: copies are flowing
      self.assertEqual(0, self.safety.safety_fwd_hook(2, 0xEA))  # the camera's own 0xEA still reaches the MDPS bus
      self.assertEqual(2, self.safety.safety_fwd_hook(0, 0xEB))  # a neighbouring address forwards as usual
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


class TestHyundaiCanfdAngleSteering(TestHyundaiCanfdAngleSteeringBase):
  pass


CAMERA_SCC_PERIOD_US = 20000  # the camera's SCC_CONTROL, 50 Hz


class TestHyundaiCanfdAngleSteeringLong(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdAngleSteeringBase):

  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG | ANGLE_STEERING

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
class TestHyundaiCanfdAngleSteeringSpas(TestHyundaiCanfdAngleSteeringBase):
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
