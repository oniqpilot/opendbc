"""Ioniq 9 receive path: identification, CarParams, CarState and radar decoding, body decoder. Synthetic frames only.

Most frames are built with the same DBCs the parsers read: those tests check the wiring (bus, message, rule, validity).
The bit layout of what we added is pinned by raw frames written byte by byte (TestIoniq9RawLayout), so moving a signal in
a DBC fails here. That layout is the one the fork decoded on the car, checked by replaying recorded drives against the
fork's decoded output.
"""
import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_versions import build_fw_dict, match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.ioniq9_body import BODY_DBC, FRAME_TIMEOUT_NS, Ioniq9BodyDecoder, Tires, supported
from opendbc.car.hyundai.radar_interface import RADAR_CANFD_MSG_COUNT, RADAR_CANFD_START_ADDR
from opendbc.car.hyundai.values import CAR, DBC, FW_QUERY_CONFIG, HyundaiFlags, HyundaiSafetyFlags, match_fw_to_car_fuzzy

Ecu = structs.CarParams.Ecu
GearShifter = structs.CarState.GearShifter

RADAR = (Ecu.fwdRadar, 0x7d0, None)
CAMERA = (Ecu.fwdCamera, 0x7c4, None)
E, A, CAM = 0, 1, 2  # panda buses of the Ioniq 9 harness: E-CAN, A-CAN (front radar), camera
DT = 10_000_000  # 100 Hz


def fingerprint():
  fp = gen_empty_fingerprint()
  fp[E].update({0x1cf: 8, 0x130: 16, 0x40: 32, 0xa0: 24, 0xea: 24})
  fp[A].update({addr: 24 for addr in range(RADAR_CANFD_START_ADDR, RADAR_CANFD_START_ADDR + RADAR_CANFD_MSG_COUNT)})
  fp[A][0x500] = 16  # present on the car, but not a Mando radar track
  fp[CAM].update({0x1a0: 32, 0x1ba: 24, 0xcb: 24, 0x12a: 16})
  return fp


def car_fw(versions):
  return [structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=fw,
                                  brand='hyundai', request=FW_QUERY_CONFIG.requests[0].request)
          for (ecu, addr, sub), fw in versions.items()]


def get_params(fp=None, alpha_long=False):
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint() if fp is None else fp, [], alpha_long=alpha_long,
                                 is_release=False, docs=False)


class TestIoniq9Identification(unittest.TestCase):
  def test_exact_fw_match(self):
    versions = {ecu: fws[0] for ecu, fws in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()}
    exact, matches = match_fw_to_car(car_fw(versions), '', allow_fuzzy=False)
    assert exact and matches == {CAR.HYUNDAI_IONIQ_9}

  def test_fuzzy_fw_match(self):
    radar = FW_VERSIONS[CAR.HYUNDAI_IONIQ_9][RADAR][0]
    camera = FW_VERSIONS[CAR.HYUNDAI_IONIQ_9][CAMERA][0]
    # a software revision bump keeps the platform codes, part numbers and date: the platform is still recognized
    bumped = {RADAR: radar.replace(b'1.00 1.00', b'1.00 1.01'), CAMERA: camera.replace(b'1.00 1.00', b'1.00 1.02')}
    assert match_fw_to_car_fuzzy(build_fw_dict(car_fw(bumped)), '', FW_VERSIONS) == {CAR.HYUNDAI_IONIQ_9}
    # missing camera, or a camera dated outside the known range: no match
    assert match_fw_to_car_fuzzy(build_fw_dict(car_fw({RADAR: radar})), '', FW_VERSIONS) == set()
    later = {RADAR: radar, CAMERA: camera.replace(b'241007', b'251007')}
    assert match_fw_to_car_fuzzy(build_fw_dict(car_fw(later)), '', FW_VERSIONS) == set()


# What the FW query logged on our Ioniq 9 (KOR, first drives 2026-12-06, fork 0.11.1, which came up MOCK; stock v1.0 got
# the same camera and radar answers): every CarFw as recorded, with each entry's request, logging, obdMultiplexing and bus.
# The radar answers on bus 0 and 1; in one drive only on bus 1.
LONG, ALT, DATE = bytes.fromhex('22f100'), bytes.fromhex('22f110'), bytes.fromhex('22f18b')
OBSERVED_FW = [
  # ecu, address, fwVersion, request, logging, obdMultiplexing, bus
  (Ecu.adas, 0x730, b'\xf1\x00ME  FBL5 1.00 1.01 250122', LONG, True, True, 0),
  (Ecu.adas, 0x730, b'\xf1\x8b %\x02\x01', DATE, True, True, 0),
  (Ecu.combinationMeter, 0x7c6, b'\xf1\x00452', LONG, True, True, 0),
  (Ecu.combinationMeter, 0x7c6, b'\xf1\x10', ALT, True, True, 0),
  (Ecu.combinationMeter, 0x7c6, b'\xf1\x8b %\x06\x11', DATE, True, True, 0),
  (Ecu.cornerRadar, 0x7b7, b"\xf1\x8b %\x05' %\x05' %\x05! %\x05!", DATE, True, True, 0),
  (Ecu.fwdCamera, 0x7c4, b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.01 99211-GO000 250103', LONG, False, True, 0),
  (Ecu.fwdCamera, 0x7c4, b'\xf1\x8b %\x06\x14', DATE, True, True, 0),
  (Ecu.fwdRadar, 0x7d0, b'\xf1\x00MEev RDR -----      1.00 1.00 99110-GO000         ', LONG, False, False, 1),
  (Ecu.fwdRadar, 0x7d0, b'\xf1\x00MEev RDR -----      1.00 1.00 99110-GO000         ', LONG, False, True, 0),
  (Ecu.fwdRadar, 0x7d0, b'\xf1\x8b %\x05\x15', DATE, True, True, 0),
  (Ecu.hvac, 0x7b3, b"\xf1\x00ME    97255-GO000CONTROL ASS'Y-DATC  1.03.00_v24.05.02        ", LONG, True, True, 0),
  (Ecu.hvac, 0x7b3, b'\xf1\x10\x07\x00\x00\x00', ALT, True, True, 0),
  (Ecu.hvac, 0x7b3, b'\xf1\x8b %\x06\x12', DATE, True, True, 0),
]


def observed_car_fw(rows):
  return [structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=0, fwVersion=fw, request=[request], brand='hyundai',
                                  logging=logging, obdMultiplexing=obd, bus=bus)
          for ecu, addr, fw, request, logging, obd, bus in rows]


class TestIoniq9ObservedFw(unittest.TestCase):
  def test_all_14_responses_match_exactly(self):
    assert len(OBSERVED_FW) == 14
    assert match_fw_to_car(observed_car_fw(OBSERVED_FW), '') == (True, {CAR.HYUNDAI_IONIQ_9})

  def test_radar_on_bus_1_only_matches_exactly(self):
    rows = [r for r in OBSERVED_FW if not (r[0] == Ecu.fwdRadar and r[3] == LONG and r[6] == 0)]
    assert len(rows) == 13
    assert match_fw_to_car(observed_car_fw(rows), '') == (True, {CAR.HYUNDAI_IONIQ_9})

  def test_older_camera_still_matches_exactly(self):
    older = b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.00 99211-GO000 241007'
    rows = [(e, a, older if e == Ecu.fwdCamera and r == LONG else fw, r, lg, o, b) for e, a, fw, r, lg, o, b in OBSERVED_FW]
    assert match_fw_to_car(observed_car_fw(rows), '') == (True, {CAR.HYUNDAI_IONIQ_9})

  def test_unknown_camera_does_not_match_exactly(self):
    unknown = b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.02 99211-GO000 250103'
    rows = [(e, a, unknown if e == Ecu.fwdCamera and r == LONG else fw, r, lg, o, b) for e, a, fw, r, lg, o, b in OBSERVED_FW]
    assert match_fw_to_car(observed_car_fw(rows), '', allow_fuzzy=False) == (True, set())

  def test_fuzzy_window_spans_the_known_camera_dates(self):
    # Hyundai fuzzy matching accepts a camera with the Ioniq 9 platform code and part number (ME, 99211-GO000) whose date
    # lies between the oldest and newest known camera dates, now 241007..250103. Intended: an unseen software revision of
    # the same camera still identifies the car. The radar must still be the Ioniq 9 one (MEev 99110-GO000).
    def with_camera(fw):
      return [(e, a, fw if e == Ecu.fwdCamera and r == LONG else v, r, lg, o, b) for e, a, v, r, lg, o, b in OBSERVED_FW]

    inside = b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.02 99211-GO000 241201'
    assert match_fw_to_car(observed_car_fw(with_camera(inside)), '') == (False, {CAR.HYUNDAI_IONIQ_9})
    for date in (b'241006', b'250104'):
      outside = inside.replace(b'241201', date)
      assert match_fw_to_car(observed_car_fw(with_camera(outside)), '') == (True, set()), date
    other_part = inside.replace(b'99211-GO000', b'99211-GO100')
    assert match_fw_to_car(observed_car_fw(with_camera(other_part)), '') == (True, set())


class TestIoniq9CarParams(unittest.TestCase):
  def test_output_on_the_camera_scc_harness(self):
    for alpha_long in (False, True):
      assert not get_params(alpha_long=alpha_long).dashcamOnly

  def test_receive_only_without_the_angle_mode(self):
    # an LKA steering harness has no camera SCC, so no panda angle mode: card must stay passive (noOutput)
    for lkas in (0x50, 0x110):
      fp = fingerprint()
      fp[CAM][lkas] = 16
      for alpha_long in (False, True):
        assert get_params(fp, alpha_long=alpha_long).dashcamOnly
    # every angle platform without its fingerprint (no camera SCC_CONTROL seen) too, alpha long asked for
    for platform in CAR:
      if platform.config.flags & HyundaiFlags.ANGLE_CONTROL:
        self.assert_receive_only(CarInterface.get_params(platform, gen_empty_fingerprint(), [], True, False, False))

  def assert_receive_only(self, CP):
    # passive and on the stock cruise: no openpilot long advertised, no panda long or angle mode
    param = HyundaiSafetyFlags(CP.safetyConfigs[-1].safetyParam)
    assert CP.dashcamOnly and CP.pcmCruise, CP
    assert not CP.alphaLongitudinalAvailable and not CP.openpilotLongitudinalControl
    assert not param & (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ANGLE_STEERING), param

  def test_no_camera_scc_control_no_output(self):
    # no LKA steering message is not proof of the camera-SCC harness: without the camera's SCC_CONTROL on the camera bus
    # there is no angle mode, and nothing is sent even when openpilot long is asked for
    no_scc = fingerprint()
    del no_scc[CAM][0x1a0]
    e_can_only = fingerprint()  # an SCC_CONTROL on E-CAN alone is some other ECU's (radar SCC), not the camera's
    del e_can_only[CAM][0x1a0]
    e_can_only[E][0x1a0] = 32
    for fp in (no_scc, e_can_only):
      for alpha_long in (False, True):
        self.assert_receive_only(CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fp, [], alpha_long=alpha_long,
                                                         is_release=False, docs=False))

  def test_receive_only_keeps_the_stock_cruise(self):
    # LKA harness with an ADAS ECU (which would make openpilot long available on a torque car), alpha long asked for
    adas = car_fw({(Ecu.adas, 0x730, None): b'\xf1\x00test'})
    for lkas in (0x50, 0x110):
      fp = fingerprint()
      fp[CAM][lkas] = 16
      self.assert_receive_only(CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fp, adas, alpha_long=True, is_release=False,
                                                       docs=False))

  def test_longitudinal(self):
    # openpilot long is alpha (camera SCC: the panda blocks the camera's SCC_CONTROL); stock cruise otherwise
    CP = get_params(alpha_long=False)
    assert CP.alphaLongitudinalAvailable and not CP.openpilotLongitudinalControl and CP.pcmCruise
    assert not CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG
    CP = get_params(alpha_long=True)
    assert CP.openpilotLongitudinalControl and not CP.pcmCruise
    assert CP.safetyConfigs[-1].safetyParam == HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | \
                                               HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ANGLE_STEERING  # 1037

  def test_angle_safety_param(self):
    # the panda's LFA_ALT angle mode; it needs the camera-SCC harness, which the Ioniq 9 has
    for alpha_long in (False, True):
      CP = get_params(alpha_long=alpha_long)
      assert [c.safetyModel for c in CP.safetyConfigs] == [structs.CarParams.SafetyModel.hyundaiCanfd]
      param = HyundaiSafetyFlags(CP.safetyConfigs[-1].safetyParam)
      assert param & HyundaiSafetyFlags.CANFD_ANGLE_STEERING and param & HyundaiSafetyFlags.CAMERA_SCC, param

  def test_no_angle_safety_param_without_camera_scc(self):
    # an LKA steering harness (LKAS 0x50 or LKAS_ALT 0x110 from the camera) has no camera SCC: the panda would ignore the
    # flag, so it is not set and nothing claims angle steering
    for lkas in (0x50, 0x110):
      fp = fingerprint()
      fp[CAM][lkas] = 16
      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fp, [], alpha_long=False, is_release=False, docs=False)
      param = HyundaiSafetyFlags(CP.safetyConfigs[-1].safetyParam)
      assert CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not CP.flags & HyundaiFlags.CANFD_CAMERA_SCC
      assert not param & HyundaiSafetyFlags.CANFD_ANGLE_STEERING, param

  def test_panda_takes_the_angle_mode(self):
    # the param as the panda reads it: with it LFA_ALT (0xCB) is in the TX list, without it (LKA harness) it is not
    from opendbc.safety.tests.libsafety import libsafety_py
    lib = libsafety_py.libsafety
    packer = CANPacker(DBC[CAR.HYUNDAI_IONIQ_9][Bus.pt])
    _, inactive, _ = packer.make_can_msg("LFA_ALT", E, {"ADAS_ActvACILvl2Sta": 1})  # angle 0 = measured 0 after init

    lka = fingerprint()
    lka[CAM][0x50] = 16
    for fp, allowed in ((fingerprint(), True), (lka, False)):
      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fp, [], alpha_long=False, is_release=False, docs=False)
      cfg = CP.safetyConfigs[-1]
      assert str(cfg.safetyModel) == 'hyundaiCanfd'
      assert lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, cfg.safetyParam) == 0
      lib.init_tests()
      assert lib.safety_tx_hook(libsafety_py.make_CANPacket(0xCB, E, inactive)) == allowed

  def test_torque_cars_never_get_the_angle_param(self):
    for platform in CAR:
      if platform.config.flags & HyundaiFlags.CANFD and not platform.config.flags & HyundaiFlags.ANGLE_CONTROL:
        CP = CarInterface.get_params(platform, fingerprint(), [], alpha_long=True, is_release=False, docs=False)
        assert not CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING, platform

  def test_identity(self):
    CP = get_params()
    assert CP.steerControlType == structs.CarParams.SteerControlType.angle
    flags = HyundaiFlags(CP.flags)
    assert flags & HyundaiFlags.CANFD and flags & HyundaiFlags.EV and flags & HyundaiFlags.ANGLE_CONTROL
    # camera-side LFA harness: no LKA steering message on the camera bus, so E-CAN stays bus 0
    assert not flags & HyundaiFlags.CANFD_LKA_STEER_MSG and flags & HyundaiFlags.CANFD_CAMERA_SCC
    assert flags & HyundaiFlags.HAS_BSM  # from 0x1BA on the camera bus
    assert math.isclose(CP.wheelbase, 3.13, rel_tol=1e-6) and math.isclose(CP.steerRatio, 16.02, rel_tol=1e-6)

  def test_bsm_only_from_camera_bus(self):
    fp = fingerprint()
    del fp[CAM][0x1ba]
    fp[E][0x1ba] = 24  # E-CAN copy seen through the relay only: not a reason to read it there
    assert not get_params(fp).flags & HyundaiFlags.HAS_BSM

  def test_radar_available_from_front_radar_only(self):
    assert not get_params().radarUnavailable
    fp = fingerprint()
    for addr in range(RADAR_CANFD_START_ADDR, RADAR_CANFD_START_ADDR + RADAR_CANFD_MSG_COUNT):
      del fp[A][addr]
    # 0x500 on A-CAN is not this radar
    assert get_params(fp).radarUnavailable


def set_bits(dat, bits, checksum_addr=None):
  """Frame bytes with the given absolute bits set (bit n = byte n // 8, bit n % 8), CAN-FD checksum redone if asked."""
  d = bytearray(dat)
  for n in bits:
    d[n // 8] |= 1 << (n % 8)
  if checksum_addr is not None:
    d[0:2] = hkg_can_fd_checksum(checksum_addr, None, d).to_bytes(2, 'little')
  return bytes(d)


def raw(length, bits=(), byte_values=None):
  """A frame written by hand: zeros, the given absolute bits set, then whole bytes overwritten."""
  d = bytearray(set_bits(bytes(length), bits))
  for i, v in (byte_values or {}).items():
    d[i] = v
  return bytes(d)


def put_le(d, start, length, value):
  """Write a little-endian (Intel) field of `length` bits from absolute bit `start`, two's complement if negative."""
  value &= (1 << length) - 1
  for i in range(length):
    if value >> i & 1:
      d[(start + i) // 8] |= 1 << ((start + i) % 8)


class Bench:
  """Packs synthetic frames of the Ioniq 9 harness and feeds them to CarInterface / RadarInterface at 100 Hz."""

  def __init__(self, alpha_long=False):
    self.CP = get_params(alpha_long=alpha_long)
    self.CI = CarInterface(self.CP)
    self.RI = CarInterface.RadarInterface(self.CP)
    self.pt = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.radar = CANPacker(DBC[self.CP.carFingerprint][Bus.radar])
    self.t = 0
    self.counter = 0
    self.values = {
      'ACCELERATOR': {'GEAR': 5, 'ACCELERATOR_PEDAL': 0},  # 5: D
      'TCS': {'DriverBraking': 0, 'ACCEnable': 0, 'ESC_PrkBrkActvSta': 0},
      'DOORS_SEATBELTS': {'DRIVER_DOOR': 0, 'DRIVER_SEATBELT': 1},
      'WHEEL_SPEEDS': {'WHL_SpdFLVal': 36.0, 'WHL_SpdFRVal': 36.0, 'WHL_SpdRLVal': 36.0, 'WHL_SpdRRVal': 36.0},
      'STEERING_SENSORS': {'STEERING_ANGLE': 1.0, 'STEERING_RATE': 8.0},
      'MDPS': {'MDPS_EstStrAnglVal': 12.5, 'MDPS_StrTqSnsrVal': 0, 'MDPS_OutTqVal': 0},
      'BLINKERS': {'USE_ALT_LAMP': 1, 'LEFT_LAMP_ALT': 0, 'RIGHT_LAMP_ALT': 0},
      'CRUISE_BUTTONS_ALT': {'DISTANCE_UNIT': 0},
      'CRUISE_BUTTONS': {'CRUISE_BUTTONS': 0},
      'MANUAL_SPEED_LIMIT_ASSIST': {'MSLA_ENABLED': 0},
    }
    self.cam_values = {
      'SCC_CONTROL': {'ACCMode': 0, 'VSetDis': 0},
      'ADAS_CMD_50_50ms': {'BCW_LtIndSta': 0, 'BCW_RtIndSta': 0},
      'LFA_ALT': {'ADAS_ActvACILvl2Sta': 1},  # the camera's own angle request, mirrored in the MDPS copy
    }
    self.tracks = {}  # slot -> signals
    self.silent_slots = set()  # slots whose frame is not sent
    self.raw_bits = {}  # pt message name -> absolute bit indexes set in the packed frame, checksum redone
    self.raw_cam: bytes | None = None  # the camera's LFAHDA_CLUSTER body, when cam_values has it

  def frames(self):
    self.counter += 1  # the packer keeps the message counters
    out = []
    for name, v in self.values.items():
      addr, dat, bus = self.pt.make_can_msg(name, E, v)
      if name in self.raw_bits:
        dat = set_bits(dat, self.raw_bits[name], checksum_addr=addr)
      out.append((addr, dat, bus))
    out += [self.pt.make_can_msg(name, CAM, v) for name, v in self.cam_values.items()]
    if self.raw_cam is not None and 'LFAHDA_CLUSTER' in self.cam_values:
      # the camera's LFAHDA_CLUSTER with every bit given (the DBC names only some): its body, the packer's counter
      i = next(i for i, m in enumerate(out) if m[0] == 0x1E0 and m[2] == CAM)
      dat = bytearray(self.raw_cam)
      dat[2] = out[i][1][2]
      dat[0:2] = hkg_can_fd_checksum(0x1E0, None, dat).to_bytes(2, 'little')
      out[i] = (0x1E0, bytes(dat), CAM)
    if self.counter % 5 == 0:  # radar at 20 Hz, all 32 slots, last one triggers the RadarData
      for slot in sorted(set(range(RADAR_CANFD_MSG_COUNT)) - self.silent_slots):
        out.append(self.radar.make_can_msg(f"RADAR_TRACK_{RADAR_CANFD_START_ADDR + slot:x}", A, self.tracks.get(slot, {'VALID_CNT': 0})))
    return [CanData(addr, dat, bus) for addr, dat, bus in out]

  def step(self, n=1, extra=()):
    cs = rd = None
    for _ in range(n):
      self.t += DT
      pkt = [(self.t, self.frames() + list(extra))]
      cs = self.CI.update(pkt)
      new_rd = self.RI.update(pkt)
      rd = rd if new_rd is None else new_rd
    return cs, rd


class TestIoniq9CarState(unittest.TestCase):
  def test_valid_and_decoded(self):
    bench = Bench()
    cs, _ = bench.step(100)
    assert cs.canValid
    assert math.isclose(cs.vEgoRaw, 10.0, rel_tol=1e-6)  # 36 kph
    assert cs.gearShifter == GearShifter.drive
    # angle-control EPS: steering angle from MDPS, not from STEERING_SENSORS
    assert cs.steeringAngleDeg == 12.5
    assert not cs.leftBlinker and not cs.rightBlinker and not cs.doorOpen and not cs.seatbeltUnlatched

  def test_blinkers_from_alt_lamps(self):
    bench = Bench()
    bench.step(10)
    bench.values['BLINKERS'].update({'LEFT_LAMP_ALT': 1, 'LEFT_LAMP': 0})
    cs, _ = bench.step()
    assert cs.leftBlinker and not cs.rightBlinker

  def test_blindspot_from_camera_bus(self):
    bench = Bench()
    bench.cam_values['ADAS_CMD_50_50ms'].update({'BCW_RtIndSta': 1})
    cs, _ = bench.step(10)
    assert cs.rightBlindspot and not cs.leftBlindspot and cs.canValid

  def test_parking_brake(self):
    bench = Bench()
    cs, _ = bench.step(10)
    assert not cs.parkingBrake
    bench.values['TCS']['ESC_PrkBrkActvSta'] = 1
    cs, _ = bench.step()
    assert cs.parkingBrake
    bench.values['TCS']['ESC_PrkBrkActvSta'] = 2  # any other state is not "applied"
    cs, _ = bench.step()
    assert not cs.parkingBrake

  def test_parking_brake_bit_on_the_wire(self):
    # TCS 0x175: ESC_PrkBrkActvSta is bits 86-87 (byte 10, bits 6-7), 1 = applied
    bench = Bench()
    bench.raw_bits['TCS'] = {86}
    cs, _ = bench.step(10)
    assert cs.parkingBrake and cs.canValid
    bench.raw_bits['TCS'] = {87}  # state 2
    cs, _ = bench.step()
    assert not cs.parkingBrake and cs.canValid

  def test_invalid_without_e_can(self):
    bench = Bench()
    bench.step(200)  # the parser learns each message's rate after 1 s
    bench.values.clear()
    cs, _ = bench.step(100)
    assert not cs.canValid

  def test_camera_request_never_gates_canvalid(self):
    # LFA_ALT (0xCB) is the camera's own request, mirrored into the MDPS copy. It must not be a required input for
    # CarState.canValid: if it is absent or drops out the copy just stops (the camera gets a gap, not a fault frame).
    # never seen: absent from startup must not invalidate the camera bus (the strongest check — an aliveness-gating
    # registration would fail here immediately)
    bench = Bench()
    del bench.cam_values['LFA_ALT']  # only LFA_ALT absent; the other camera frames stay live
    cs, _ = bench.step(50)
    assert cs.canValid and bench.CI.CS.camera_lfa_alt_dat == b""
    # dropout after being present: still valid, past its timeout, then recovers
    bench = Bench()
    cs, _ = bench.step(200)
    assert cs.canValid and bench.CI.CS.camera_lfa_alt_dat
    del bench.cam_values['LFA_ALT']
    cs, _ = bench.step(50)
    assert cs.canValid
    bench.cam_values['LFA_ALT'] = {'ADAS_ActvACILvl2Sta': 1}
    cs, _ = bench.step(10)
    assert cs.canValid and bench.CI.CS.camera_lfa_alt_dat

  def test_long_cruise_available_needs_the_camera_main(self):
    # openpilot longitudinal: the panda allows controls only while the camera's MAIN is on (hyundai_canfd.h), so cruise is
    # available only then, and while the TCS allows ACC
    bench = Bench(alpha_long=True)
    for main, acc_enable, available in ((0, 0, False), (1, 0, True), (1, 1, False), (0, 0, False), (1, 0, True)):
      bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = main
      bench.values['TCS']['ACCEnable'] = acc_enable
      cs, _ = bench.step(5)
      assert cs.cruiseState.available == available, (main, acc_enable)
      assert cs.canValid

  def test_stock_long_cruise_available_ignores_the_camera_main(self):
    # with the camera's own longitudinal its SCC is the cruise state; availability stays the TCS's
    bench = Bench()
    bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    cs, _ = bench.step(5)
    assert cs.cruiseState.available

  def test_long_needs_a_live_camera_scc(self):
    # the camera's SCC_CONTROL gates longitudinal: missing from startup or dropping out invalidates the CAN state, so a
    # stale MAIN can never keep cruise available
    bench = Bench(alpha_long=True)
    del bench.cam_values['SCC_CONTROL']
    cs, _ = bench.step(200)
    assert not cs.canValid
    bench = Bench(alpha_long=True)
    bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1
    cs, _ = bench.step(200)
    assert cs.canValid and cs.cruiseState.available
    del bench.cam_values['SCC_CONTROL']
    cs, _ = bench.step(50)
    assert not cs.canValid
    bench.cam_values['SCC_CONTROL'] = {'ACCMode': 0, 'VSetDis': 0, 'MainMode_ACC': 1}
    cs, _ = bench.step(10)
    assert cs.canValid and cs.cruiseState.available
    # two frames and silence: its 50 Hz is known from the start, not learned from the frames it never sent
    bench = Bench(alpha_long=True)
    bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1
    bench.step(2)
    del bench.cam_values['SCC_CONTROL']
    cs, _ = bench.step(50)
    assert not cs.canValid


class TestIoniq9Radar(unittest.TestCase):
  def test_front_tracks(self):
    bench = Bench()
    bench.tracks[3] = {'VALID_CNT': 40, 'LONG_DIST': 30.0, 'LAT_DIST': 1.5, 'REL_SPEED': -2.0}
    bench.tracks[7] = {'VALID_CNT': 5, 'LONG_DIST': 50.0}  # too young: not reported
    _, rd = bench.step(20)
    assert rd is not None and not rd.errors.canError
    assert [(p.dRel, p.yRel, p.vRel) for p in rd.points] == [(30.0, 1.5, -2.0)]

  def test_slot_reuse_gets_new_track_id(self):
    bench = Bench()
    bench.tracks[3] = {'VALID_CNT': 40, 'LONG_DIST': 30.0}
    _, rd = bench.step(10)
    first = rd.points[0].trackId
    bench.tracks[3] = {'VALID_CNT': 0}
    _, rd = bench.step(10)
    assert len(rd.points) == 0
    bench.tracks[3] = {'VALID_CNT': 40, 'LONG_DIST': 12.0}
    _, rd = bench.step(10)
    assert rd.points[0].trackId != first

  def test_can_error_on_missing_slot(self):
    bench = Bench()
    _, rd = bench.step(200)
    assert not rd.errors.canError
    bench.silent_slots.add(0)  # one slot frame stops: the trigger (last slot) still arrives
    _, rd = bench.step(200)
    assert rd.errors.canError


class TestIoniq9Body(unittest.TestCase):
  def setUp(self):
    self.CP = get_params()
    self.decoder = Ioniq9BodyDecoder(self.CP)
    self.packer = CANPacker(BODY_DBC)
    self.t = 0

  def feed(self, frames):
    self.t += DT
    return self.decoder.update([(self.t, [CanData(addr, dat, bus) for addr, dat, bus in frames])])

  def test_supported(self):
    assert supported(self.CP)

  def test_absent_is_none(self):
    body = self.feed([])
    assert body.stop_lamp is None and body.tires is None and body.locked is None and body.low_beam is None

  def test_decode(self):
    frames = [
      self.packer.make_can_msg('BRAKE_LIGHT_412', E, {'STOP_LAMP': 1}),
      self.packer.make_can_msg('HEADLAMP_41A', E, {'HEADLAMP_STATE': 0x45}),
      self.packer.make_can_msg('DOORS_LOCKS', E, {'PASSENGER_REAR_DOOR': 1, 'UNLOCKED_2': 1}),
      self.packer.make_can_msg('TAILGATE_3A6', E, {'TAILGATE_STATE': 0x5}),
      self.packer.make_can_msg('TPMS', E, {'UNIT': 0, 'PRESSURE_FL': 36, 'PRESSURE_FR': 37, 'PRESSURE_RL': 38, 'PRESSURE_RR': 39}),
      self.packer.make_can_msg('TCS_BRAKE_LIGHT', E, {'BrakeLight': 0}),
    ]
    body = self.feed(frames)
    assert body.stop_lamp and body.low_beam and body.high_beam
    assert body.rear_right_door_open and not body.front_left_door_open and not body.locked
    assert body.tailgate_open and body.tcs_brake_light is False
    assert body.tires == Tires(36, 37, 38, 39)

  def test_unknown_values_and_stale_frames(self):
    body = self.feed([self.packer.make_can_msg('HEADLAMP_41A', E, {'HEADLAMP_STATE': 0x99}),
                      self.packer.make_can_msg('TAILGATE_3A6', E, {'TAILGATE_STATE': 0x4})])
    assert body.low_beam is None and body.tailgate_open is None
    self.feed([self.packer.make_can_msg('BRAKE_LIGHT_412', E, {'STOP_LAMP': 1})])
    assert self.feed([]).stop_lamp
    self.t += FRAME_TIMEOUT_NS
    assert self.feed([]).stop_lamp is None

  def test_wrong_bus_or_length_ignored(self):
    addr, dat, _ = self.packer.make_can_msg('BRAKE_LIGHT_412', E, {'STOP_LAMP': 1})
    assert self.feed([(addr, dat, A)]).stop_lamp is None
    assert self.feed([(addr, dat + b'\x00' * 8, E)]).stop_lamp is None
    assert self.feed([(addr, dat, E)]).stop_lamp


class TestIoniq9RawLayout(unittest.TestCase):
  """Frames written byte by byte as they appear on the bus, independent of the DBCs that decode them."""

  def setUp(self):
    self.decoder = Ioniq9BodyDecoder(get_params())
    self.t = 0

  def feed(self, *frames):
    self.t += DT
    return self.decoder.update([(self.t, [CanData(addr, dat, E) for addr, dat in frames])])

  def test_front_radar_track_layout(self):
    # 0x3A5-0x3C4, 24 B, little-endian: VALID_CNT byte 5, LONG_DIST bits 63-75 (0.05 m), LAT_DIST bits 76-87 signed
    # (0.05 m, left positive), REL_SPEED bits 88-101 signed (0.01 m/s)
    RI = CarInterface.RadarInterface(get_params())
    track = bytearray(24)
    track[5] = 40
    put_le(track, 63, 13, 600)
    put_le(track, 76, 12, -30)
    put_le(track, 88, 14, -200)
    young = bytearray(track)
    young[5] = 5  # VALID_CNT 5: too young, not reported
    rd = None
    for step in range(20):  # 20 Hz
      frames = [CanData(RADAR_CANFD_START_ADDR + slot, bytes({3: track, 7: young}.get(slot, bytes(24))), A)
                for slot in range(RADAR_CANFD_MSG_COUNT)]
      out = RI.update([((step + 1) * 50_000_000, frames)])
      rd = rd if out is None else out
    assert rd is not None and not rd.errors.canError
    assert len(rd.points) == 1
    pt = rd.points[0]
    assert math.isclose(pt.dRel, 30.0, rel_tol=1e-6) and math.isclose(pt.yRel, -1.5, rel_tol=1e-6)
    assert math.isclose(pt.vRel, -2.0, rel_tol=1e-6)

  def test_stop_lamp_is_bit_50(self):
    assert self.feed((0x412, raw(8, {50}))).stop_lamp
    assert self.feed((0x412, raw(8, {51}))).stop_lamp is False
    assert self.feed((0x412, raw(8, {49}))).stop_lamp is False

  def test_tcs_brake_light_is_bits_74_75(self):
    assert self.feed((0x175, raw(24, {74}))).tcs_brake_light
    assert self.feed((0x175, raw(24, {75}))).tcs_brake_light is False  # 2 is not "on"
    assert self.feed((0x175, raw(24, {73}))).tcs_brake_light is False

  def test_tpms_bytes_and_unit(self):
    # 0x3A0, 16 B: pressures in bytes 4-7 (FL, FR, RL, RR), unit in bits 3-4 of byte 8
    pressures = {4: 50, 5: 51, 6: 52, 7: 53}
    assert self.feed((0x3a0, raw(16, byte_values=pressures))).tires == Tires(50, 51, 52, 53)
    tires = self.feed((0x3a0, raw(16, byte_values=pressures | {8: 1 << 3}))).tires  # UNIT 1: raw x 0.725
    assert all(math.isclose(got, want) for got, want in zip((tires.fl, tires.fr, tires.rl, tires.rr),
                                                            (36.25, 36.975, 37.7, 38.425), strict=True))
    # the status bits below the unit (bits 0-2 of byte 8) do not change the unit
    assert self.feed((0x3a0, raw(16, byte_values=pressures | {8: 0x7}))).tires == Tires(50, 51, 52, 53)

  def test_doors_and_locks(self):
    # 0x411: doors at bits 24 (driver), 34 (passenger), 52 (driver rear), 56 (passenger rear); unlocked at 22, 28, 30
    doors = self.feed((0x411, raw(8, {24, 56})))
    assert doors.front_left_door_open and doors.rear_right_door_open
    assert doors.front_right_door_open is False and doors.rear_left_door_open is False and doors.locked
    doors = self.feed((0x411, raw(8, {34, 52, 28})))
    assert doors.front_right_door_open and doors.rear_left_door_open and doors.locked is False
    assert doors.front_left_door_open is False and doors.rear_right_door_open is False
    for bit in (22, 30):
      assert self.feed((0x411, raw(8, {bit}))).locked is False

  def test_tailgate_is_upper_nibble_of_byte_5(self):
    assert self.feed((0x3a6, raw(8, byte_values={5: 0x50}))).tailgate_open
    assert self.feed((0x3a6, raw(8, byte_values={5: 0x30}))).tailgate_open is False
    assert self.feed((0x3a6, raw(8, byte_values={5: 0x05}))).tailgate_open is None  # lower nibble: not the state

  def test_headlamp_is_byte_5_bits(self):
    # every byte 5 value logged on the car (2026-12-12/13/17/18): bit 0 low, bit 2 high, bit 6 AUTO
    for value, want in ((0x45, (True, True, True)), (0x41, (True, False, True)), (0x40, (False, False, True)),
                        (0x01, (True, False, False)), (0x00, (False, False, False))):
      lamps = self.feed((0x41a, raw(8, byte_values={5: value})))
      assert (lamps.low_beam, lamps.high_beam, lamps.auto_headlamp) == want, hex(value)
    # a bit never seen on the car: the whole field is unknown
    for value in (0x42, 0x80, 0x10):
      lamps = self.feed((0x41a, raw(8, byte_values={5: value})))
      assert (lamps.low_beam, lamps.high_beam, lamps.auto_headlamp) == (None, None, None), hex(value)


if __name__ == "__main__":
  unittest.main()
