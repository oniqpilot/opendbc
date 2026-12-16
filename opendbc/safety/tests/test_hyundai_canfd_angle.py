#!/usr/bin/env python3
"""Hyundai CAN-FD angle steering on LFA_ALT (0xCB): the Ioniq 9 on the camera-SCC harness (E-CAN bus 0, camera bus 2).

Angles here are LFA_ALT / MDPS CAN values (ADAS_StrAnglReqVal, MDPS_EstStrAnglVal), which share sign and scale.
"""
import math
import unittest

import numpy as np

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.interfaces import scale_rot_inertia_per_mass, scale_tire_stiffness_per_mass
from opendbc.car.structs import CarParams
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

  TX_MSGS = [[0x12A, 0], [0x1A0, 0], [0x1CF, 2], [0x1E0, 0], [0x160, 0], [0xCB, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0xCB)}  # LFA, LFAHDA_CLUSTER, LFA_ALT
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0, 0xCB]}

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


class TestHyundaiCanfdAngleSteering(TestHyundaiCanfdAngleSteeringBase):
  pass


class TestHyundaiCanfdAngleSteeringLong(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdAngleSteeringBase):

  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG | ANGLE_STEERING

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1A0, 0x160, 0xCB)}
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0, 0x1A0, 0x160, 0xCB]}

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {"aReqRaw": accel, "aReqValue": accel if accel_value is None else accel_value}
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    # the camera-SCC harness disables no ECU
    super().test_tester_present_allowed(ecu_disable=False)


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
