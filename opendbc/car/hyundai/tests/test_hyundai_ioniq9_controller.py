"""Ioniq 9 controller (LFA_ALT angle steering) in a closed loop with the panda's safety code.

Synthetic car frames (Bench) go to both the car port and libsafety (the C safety, ALLOW_DEBUG build, in the mode the
CarParams ask for); every frame the controller sends goes through the panda's TX hook. A frame the panda refuses never
reaches the car, so the controller must produce none, whatever openpilot asks for.
"""
import json
import math
import os
import unittest

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.carcontroller import get_safety_CP
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.hyundaicanfd import CanBus, create_mdps_copy, hkg_can_fd_checksum
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import CAM, DT, E, Bench
from opendbc.car.hyundai.values import CAR, Buttons, CarControllerParams, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

LFA_ALT, LFA, LFAHDA_CLUSTER, CRUISE_BUTTONS, SCC_CONTROL, ADRV_0x160, MDPS = 0xCB, 0x12A, 0x1E0, 0x1CF, 0x1A0, 0x160, 0xEA
CCNC = 0x161
KPH = 1 / 3.6
LOW_SPEED_RESUME = 15 * KPH  # m/s: the Ioniq 9 steers again from here (minSteerSpeed 12 km/h + 3)


def mdps_lv2(dat: bytes) -> int:
  """MDPS_ADASAciActvSta_Lv2: byte 18 bits 0-3."""
  return dat[18] & 0xF


def s14(v: int) -> int:
  return v - (1 << 14) if v & (1 << 13) else v


def lfa_alt_fields(dat: bytes) -> dict:
  """0xCB as the panda reads it (hyundai_canfd_lfa_alt_violation)."""
  return {
    'lvl2': dat[3] >> 4, 'lvl1': dat[3] & 0xF, 'angle': s14(int.from_bytes(dat[4:6], 'little') & 0x3FFF), 'gain': dat[6],
    'esa': dat[7] & 0x3, 'boost': dat[8], 'counter': dat[2], 'checksum': int.from_bytes(dat[0:2], 'little'),
  }


def scc_accel(dat: bytes) -> tuple[int, int]:
  """SCC_CONTROL (aReqValue, aReqRaw) in 0.01 m/s^2 (bits 128 and 140), as the panda reads them."""
  return (int.from_bytes(dat[16:18], 'little') & 0x7FF) - 1023, (int.from_bytes(dat[17:19], 'little') >> 4) - 1023


class Loop:
  """Car frames -> car port and panda; CarControl -> controller -> panda TX hook. 100 Hz."""

  def __init__(self, alpha_long=False):
    self.bench = Bench(alpha_long=alpha_long)
    self.CP = self.bench.CP
    self.CI = self.bench.CI
    self.lib = libsafety_py.libsafety
    cfg = self.CP.safetyConfigs[-1]
    assert str(cfg.safetyModel) == 'hyundaiCanfd'
    assert self.lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, cfg.safetyParam) == 0
    self.lib.init_tests()
    self.t_us = 0
    self.cs = None
    self.follow_angle = True  # the MDPS reaches each commanded angle by the next frame
    self.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # INACTIVE; follows the accepted LFA_ALT request
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1  # the driver pressed MAIN: with openpilot long it gates controls
    self.camera = []  # the MDPS frames the camera receives, in order: ('real', dat) forwarded or ('copy', dat) from openpilot
    # the camera's CCNC_0x161 (20 Hz) when set: its signals. cluster: what the car's cluster receives, in order: ('camera', dat)
    # forwarded, ('copy', dat) openpilot's; refused: openpilot's copies the panda refused
    self.cluster_values: dict | None = None
    self.cluster_counter = 0
    self.cluster: list[tuple[str, bytes]] = []
    self.refused: list[bytes] = []
    self.cam_cluster: list[bytes] = []  # every camera 0x161 sent

  def rx(self, dt=DT, cam_delay=None):
    """The car's frames after dt. With cam_delay (ns) the camera's frames reach openpilot in a second batch that much later
    (both before the controller runs), as pandad can split them; the panda sees them in the same order either way."""
    self.bench.t += dt
    self.t_us += dt // 1000
    self.lib.set_timer(self.t_us)
    frames = self.bench.frames()
    if self.cluster_values is not None and self.bench.counter % 5 == 0:
      self.cluster_counter = (self.cluster_counter + 1) % 256
      _, dat, _ = self.bench.pt.make_can_msg("CCNC_0x161", CAM, {**self.cluster_values, "COUNTER": self.cluster_counter})
      frames.append(CanData(CCNC, bytes(dat), CAM))
      self.cam_cluster.append(bytes(dat))
    for f in frames:
      if f.address == CCNC:
        # fwd hook, RX hook, then the rx_tx hook, which captures the camera's frame (fdcan.h)
        pkt = libsafety_py.make_CANPacket(f.address, f.src, f.dat)
        if self.lib.safety_fwd_hook(f.src, CCNC) == E:
          self.cluster.append(('camera', bytes(f.dat)))
        self.lib.safety_rx_hook(pkt)
        assert not self.lib.safety_rx_tx_hook(pkt, libsafety_py.ffi.new("CANPacket_t *"))
        continue
      # the panda decides forwarding first, then runs the RX hook (fdcan.h)
      if (f.address, f.src) == (MDPS, E) and self.lib.safety_fwd_hook(E, MDPS) == CAM:
        self.camera.append(('real', bytes(f.dat)))
      self.lib.safety_rx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat))
    if cam_delay is None:
      batches = [(self.bench.t, frames)]
    else:
      batches = [(self.bench.t, [f for f in frames if f.src != CAM]), (self.bench.t + cam_delay, [f for f in frames if f.src == CAM])]
    self.cs = self.CI.update(batches)
    return self.cs

  def step(self, enabled=False, lat_active=False, angle=0., accel=0., long_active=False, cancel=False, resume=False,
           override=False, dt=DT, cam_delay=None, set_speed_kph=255.):
    """One frame: the car's frames, then the controller's. Returns [(addr, bus, dat, allowed)]."""
    self.rx(dt, cam_delay)
    CC = structs.CarControl()
    CC.hudControl.setSpeed = set_speed_kph * CV.KPH_TO_MS  # vCruiseCluster; 255 unset
    CC.enabled = enabled
    CC.latActive = lat_active
    CC.longActive = long_active
    CC.actuators.steeringAngleDeg = angle
    CC.actuators.accel = accel
    CC.cruiseControl.cancel = cancel
    CC.cruiseControl.resume = resume
    CC.cruiseControl.override = override
    self.actuators, sends = self.CI.apply(CC.as_reader(), self.bench.t)
    out = []
    for addr, dat, bus in sends:
      allowed = bool(self.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      out.append((addr, bus, bytes(dat), allowed))
      if addr == LFA_ALT and allowed:
        self.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = lfa_alt_fields(dat)['lvl2']
      if addr == LFA_ALT and allowed and self.follow_angle and lfa_alt_fields(dat)['lvl2'] == 2:
        self.bench.values['MDPS']['MDPS_EstStrAnglVal'] = lfa_alt_fields(dat)['angle'] / 10
      if (addr, bus) == (MDPS, CAM) and allowed:
        self.camera.append(('copy', bytes(dat)))
      if (addr, bus) == (CCNC, E) and allowed:
        self.cluster.append(('copy', bytes(dat)))
      elif (addr, bus) == (CCNC, E):
        self.refused.append(bytes(dat))
    return out

  def measured(self):
    return self.bench.values['MDPS']['MDPS_EstStrAnglVal']

  def start_steering(self, window=True, **kw):
    """Engaged, openpilot asking for the measured angle: a start is held (level 1) for START_AGREE_FRAMES - 1 frames and
    steers from the next. With window, steers on past START_WINDOW_FRAMES, after which a request far from the wheel no
    longer holds it again (the steering tests below then ask for what they test)."""
    for i in range(CarControllerParams.START_AGREE_FRAMES - 1 + (CarControllerParams.START_WINDOW_FRAMES + 1 if window else 0)):
      sends = self.step(enabled=True, lat_active=True, angle=self.measured(), **kw)
      f = lfa_alt_fields(only(sends, LFA_ALT)[2])
      assert all(allowed for *_, allowed in sends) and f['lvl2'] == (1 if i < CarControllerParams.START_AGREE_FRAMES - 1 else 2), (i, f)

  def set_speed(self, v_ms):
    kph = v_ms * 3.6
    self.bench.values['WHEEL_SPEEDS'] = {f'WHL_Spd{w}Val': kph for w in ('FL', 'FR', 'RL', 'RR')}

  def engage(self):
    """The driver presses and releases SET, the stock cruise engages: the panda allows controls."""
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      self.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      self.step()
    self.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.step()
    assert self.lib.get_controls_allowed()


def cluster_fields(dat: bytes) -> dict:
  """CCNC_0x161 display fields as the panda reads them"""
  return {'speed': dat[25], 'setspeed': dat[26] & 0xF, 'hud': dat[22] >> 5, 'lfa': dat[28] & 0x7, 'counter': dat[2]}


def cluster_rest(dat: bytes) -> bytes:
  """every bit a copy keeps from the camera's frame (the counter, warnings, pop-ups, chimes, LFA_ICON bit 227)"""
  keep = bytearray(b'\xff' * 32)
  keep[0] = keep[1] = 0
  keep[22], keep[25], keep[26], keep[28] = 0x1F, 0x00, 0xF0, 0xF8
  return bytes(d & k for d, k in zip(dat, keep, strict=True))


# a camera 0x161 showing its own SCC at 30 (gray), LFA white, and a busy warning state that must reach the cluster untouched
CAMERA_CLUSTER = {"SETSPEED": 1, "SETSPEED_HUD": 1, "SETSPEED_SPEED": 30, "LFA_ICON": 3, "ALERTS_2": 1, "ALERTS_5": 5,
                  "SOUNDS_2": 2, "FCA_ICON": 1, "BCA_RIGHT": 2, "LCA_LEFT_ICON": 4, "HDA_ICON": 1}


class TestIoniq9ClusterCopy(unittest.TestCase):
  """openpilot long (alpha): one copy of each camera CCNC_0x161 with openpilot's set speed, color and LFA state."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    self.loop.cluster_values = dict(CAMERA_CLUSTER)
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()

  def run_frames(self, n, **kw):
    start = len(self.loop.cluster)
    for _ in range(n):
      self.loop.step(**kw)
    return self.loop.cluster[start:]

  def assert_truthful(self, stream):
    # every copy carries the camera's frame of that counter in every bit outside the display fields
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    for kind, dat in stream:
      self.assertEqual(cluster_rest(by_counter[dat[2]]), cluster_rest(dat), kind)

  def test_engaged(self):
    # engaged, steering: white, openpilot's 25 (below the camera's floor), LFA green; the camera's own frames stop reaching
    # the cluster after the first copy, and no copy is ever refused
    self.loop.start_steering(set_speed_kph=25.)
    stream = self.run_frames(100, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=25.)
    self.assertEqual(20, len(stream))
    self.assertTrue(all(kind == 'copy' for kind, _ in stream))
    self.assertTrue(all(cluster_fields(d) | {'counter': 0} == {'speed': 25, 'setspeed': 3, 'hud': 3, 'lfa': 2, 'counter': 0}
                        for _, d in stream))
    self.assertEqual(sorted({d[2] for _, d in stream}), sorted(d[2] for _, d in stream))  # one copy per camera frame
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_set_speeds_below_30(self):
    for kph in (8., 15., 29., 30., 145.):
      stream = self.run_frames(10, enabled=True, long_active=True, set_speed_kph=kph)
      self.assertEqual({int(kph)}, {cluster_fields(d)['speed'] for _, d in stream if d[2] != stream[0][1][2]}, kph)
    self.assertEqual([], self.loop.refused)

  def test_standby_and_unset(self):
    # not engaged, MAIN on: gray. Unset set speed: the camera's byte. Not steering: the camera's LFA (white) stays
    stream = self.run_frames(20)
    self.assertTrue(all(cluster_fields(d) | {'counter': 0} == {'speed': 30, 'setspeed': 1, 'hud': 1, 'lfa': 3, 'counter': 0}
                        for _, d in stream))
    stream = self.run_frames(20, set_speed_kph=40.)
    self.assertEqual({40}, {cluster_fields(d)['speed'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_lfa_green_only_while_steering(self):
    # latActive but below the low-speed floor (12 km/h): openpilot does not steer (LFA_ALT level 1), so no green
    self.loop.set_speed(5 * KPH)
    stream = self.run_frames(30, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True)
    self.assertEqual({3}, {cluster_fields(d)['lfa'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)

  def test_camera_lfa_green_without_openpilot_steering(self):
    # the camera's LFA claims to steer (its request mirrored back to it): gray, not green, while openpilot does not steer
    self.loop.cluster_values = CAMERA_CLUSTER | {"LFA_ICON": 2}
    stream = self.run_frames(20, enabled=True, long_active=True)
    self.assertEqual({1}, {cluster_fields(d)['lfa'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)

  def test_brake(self):
    # brake: the panda exits controls on this frame's CAN; the copy shows standby at once, never refused
    self.run_frames(20, enabled=True, long_active=True, set_speed_kph=50.)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    stream = self.run_frames(20, enabled=True, long_active=True, set_speed_kph=50.)
    self.assertFalse(self.loop.lib.get_controls_allowed())
    self.assertEqual({1}, {cluster_fields(d)['setspeed'] for _, d in stream if _ == 'copy'})
    self.assertEqual([], self.loop.refused)

  def test_main_off(self):
    # the driver switches MAIN off: the camera's own color and set speed
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.cluster_values = CAMERA_CLUSTER | {"SETSPEED": 0, "SETSPEED_HUD": 0}
    self.run_frames(5)
    stream = self.run_frames(20, set_speed_kph=40.)
    self.assertTrue(all(cluster_fields(d)['setspeed'] == 0 and cluster_fields(d)['speed'] == 30 for _, d in stream))
    self.assertEqual([], self.loop.refused)

  def test_imperial_unset_keeps_the_camera_speed(self):
    # DISTANCE_UNIT 1 (mph), MAIN on, no set speed yet: the 255 km/h sentinel is unset, not 158 mph; the camera's 30 stays
    self.loop.bench.values['CRUISE_BUTTONS_ALT']['DISTANCE_UNIT'] = 1
    stream = self.run_frames(20)
    self.assertFalse(self.loop.CI.CS.is_metric)
    self.assertTrue(stream)
    self.assertEqual({30}, {cluster_fields(d)['speed'] for _, d in stream})
    self.assertEqual({1}, {cluster_fields(d)['setspeed'] for kind, d in stream if kind == 'copy'})
    stream = self.run_frames(20, set_speed_kph=40 * CV.MPH_TO_KPH)  # a chosen 40 mph shows as 40
    self.assertEqual({40}, {cluster_fields(d)['speed'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)

  def test_main_off_while_steering_keeps_every_camera_frame(self):
    # the camera's MAIN goes off just before its next 0x161, which carries a new warning, and the panda sees it a frame before
    # openpilot does (CarState and carControl still engaged and steering): the copy of that blocked frame still shows engaged
    # and is accepted, so every camera frame reaches the cluster (as itself or its copy), the warning included
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    self.run_frames(10, **kw)
    while (self.loop.bench.counter + 1) % 5:  # the next step carries a camera 0x161
      self.loop.step(**kw)
    start_cam, start = len(self.loop.cam_cluster), len(self.loop.cluster)
    _, off, _ = self.loop.bench.pt.make_can_msg("SCC_CONTROL", CAM, {**self.loop.bench.cam_values['SCC_CONTROL'],
                                                                     'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.lib.safety_rx_hook(libsafety_py.make_CANPacket(SCC_CONTROL, CAM, bytes(off)))  # the panda only
    self.assertFalse(self.loop.lib.get_controls_allowed())
    self.loop.cluster_values = CAMERA_CLUSTER | {"ALERTS_2": 3, "SOUNDS_1": 1}
    self.loop.step(**kw)
    self.assertEqual('copy', self.loop.cluster[-1][0])  # the blocked frame's copy, engaged: accepted
    self.assertEqual((3, 2), (cluster_fields(self.loop.cluster[-1][1])['setspeed'], cluster_fields(self.loop.cluster[-1][1])['lfa']))
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.run_frames(30, set_speed_kph=40.)
    sent = self.loop.cam_cluster[start_cam:]
    got = self.loop.cluster[start:]
    self.assertEqual([], self.loop.refused)
    self.assertEqual({d[2] for d in sent}, {d[2] for _, d in got})
    self.assertTrue(all(cluster_fields(d)['lfa'] != 2 for _, d in got[1:]))
    self.assert_truthful(got)

  def test_lfa_green_needs_engaged(self):
    # a frame whose CarState shows MAIN off while carControl still steers: no green (the panda would refuse it)
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    self.run_frames(10, **kw)
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    stream = self.run_frames(20, **kw)
    self.assertTrue(stream)
    self.assertTrue(all(cluster_fields(d)['lfa'] != 2 for kind, d in stream if kind == 'copy'))
    self.assertEqual([], self.loop.refused)

  def test_controller_stall(self):
    # openpilot stops sending: the camera's next frame but one reaches the cluster, then every camera frame unchanged
    self.run_frames(20, enabled=True, long_active=True, set_speed_kph=25.)
    start = len(self.loop.cluster)
    for _ in range(50):
      self.loop.rx()
    stalled = self.loop.cluster[start:]
    self.assertEqual(9, len(stalled))                             # 10 camera frames, the first still covered by the last copy
    self.assertTrue(all(kind == 'camera' for kind, _ in stalled))
    self.assertEqual(self.loop.cam_cluster[-9:], [d for _, d in stalled])

  def test_no_camera_frame(self):
    # no camera 0x161: no copy
    self.loop.cluster_values = None
    sends = []
    for _ in range(20):
      sends += self.loop.step(enabled=True, long_active=True, set_speed_kph=25.)
    self.assertNotIn(CCNC, {a for a, *_ in sends})


class TestIoniq9DisplayOnlyCounters(unittest.TestCase):
  """A bad rolling counter on the display-only camera frames (0x161, 0x1E0) never makes CarState CAN-invalid."""

  def test_repeated_counter(self):
    for name in ("CCNC_0x161", "LFAHDA_CLUSTER"):
      loop = Loop(alpha_long=True)
      for _ in range(50):
        loop.step()
      self.assertTrue(loop.cs.canValid, name)
      for _ in range(6):  # six checksum-valid frames, counter 1 each: the first sets the counter, five then fail it
        _, dat, _ = loop.bench.pt.make_can_msg(name, CAM, {**(CAMERA_CLUSTER if name == "CCNC_0x161" else {}), "COUNTER": 1})
        loop.bench.t += DT
        cs = loop.CI.update([(loop.bench.t, loop.bench.frames() + [CanData(CCNC if name == "CCNC_0x161" else LFAHDA_CLUSTER,
                                                                           bytes(dat), CAM)])])
        self.assertTrue(cs.canValid, name)
      self.assertEqual(1, loop.CI.can_parsers[Bus.cam].message_states[CCNC if name == "CCNC_0x161" else LFAHDA_CLUSTER].dat[2])


class TestIoniq9ClusterCopyStockLong(unittest.TestCase):
  def test_no_copy(self):
    # stock longitudinal: the cluster is the camera's, as before
    loop = Loop(alpha_long=False)
    loop.cluster_values = dict(CAMERA_CLUSTER)
    sends = []
    for _ in range(50):
      sends += loop.step()
    self.assertNotIn(CCNC, {a for a, *_ in sends})
    self.assertEqual(10, len(loop.cluster))
    self.assertEqual(loop.cam_cluster, [d for _, d in loop.cluster])


def lfahda_fields(dat: bytes) -> dict:
  """LFAHDA_CLUSTER: HDA_CntrlModSta (bits 30-31), HDA_LFA_SymSta (bits 47-48)"""
  return {'mode': dat[3] >> 6, 'lfa': ((dat[5] >> 7) & 1) | ((dat[6] & 1) << 1)}


def lfahda_rest(dat: bytes) -> bytes:
  keep = bytearray(b'\xff' * 16)
  keep[0] = keep[1] = keep[2] = 0
  keep[3], keep[5], keep[6] = 0x3F, 0x7F, 0xFE
  return bytes(d & k for d, k in zip(dat, keep, strict=True))


class TestIoniq9LfahdaCopy(unittest.TestCase):
  """openpilot long (alpha): LFAHDA_CLUSTER is the camera's own frame with only the HDA mode and LFA symbol openpilot's."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    # the camera's 0x1E0: options applied (HDA_OptUsmSta / LFA_OptUsmSta 2, bits 24-29) and a hands-off pop-up (bits 32-34)
    self.cam = bytearray(16)
    self.cam[3] = 0b010_010 | (1 << 6)  # HDA_OptUsmSta 2, LFA_OptUsmSta 2, HDA_CntrlModSta 1
    self.cam[4] = 5                     # HDA_InfoPUDis 5
    self.cam[7] = 0xA5                  # bits the DBC does not name
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()

  def camera_frame(self, on=True):
    # the bench sends the camera's raw frame every 10 ms (counter advancing, checksum redone)
    if not on:
      self.loop.bench.cam_values.pop('LFAHDA_CLUSTER', None)
      return
    self.loop.bench.cam_values['LFAHDA_CLUSTER'] = {}
    self.loop.bench.raw_cam = bytes(self.cam)

  def sent(self, n, **kw):
    out = []
    for _ in range(n):
      out += [s for s in self.loop.step(**kw) if s[0] == LFAHDA_CLUSTER]
    self.assertTrue(all(allowed for *_, allowed in out))
    return out

  def test_copy_engaged_and_steering(self):
    self.camera_frame()
    self.loop.start_steering()
    out = self.sent(50, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True)
    self.assertEqual(10, len(out))
    for _, bus, dat, _ in out:
      self.assertEqual(E, bus)
      self.assertEqual({'mode': 2, 'lfa': 2}, lfahda_fields(dat))
      self.assertEqual(lfahda_rest(bytes(self.cam)), lfahda_rest(dat))
      self.assertEqual(hkg_can_fd_checksum(LFAHDA_CLUSTER, None, bytearray(dat)), int.from_bytes(dat[0:2], 'little'))
    counters = [dat[2] for _, _, dat, _ in out]
    self.assertEqual([(counters[0] + i) % 256 for i in range(len(counters))], counters)

  def test_copy_not_steering(self):
    # engaged below the steering floor: HDA mode on, LFA symbol off; disengaged: both off, the camera's pop-up stays
    self.camera_frame()
    self.loop.set_speed(5 * KPH)
    out = self.sent(20, enabled=True, lat_active=True, long_active=True)
    self.assertEqual({(2, 0)}, {tuple(lfahda_fields(d).values()) for _, _, d, _ in out})
    out = self.sent(20)
    self.assertEqual({(0, 0)}, {tuple(lfahda_fields(d).values()) for _, _, d, _ in out})
    self.assertTrue(all(d[4] == 5 for _, _, d, _ in out))

  def test_zero_frame_without_the_camera(self):
    # no camera 0x1E0, or none for LFAHDA_FRESH_FRAMES: the zero frame as before, one counter sequence across the switch
    out = self.sent(20, enabled=True, long_active=True)
    self.assertTrue(all(lfahda_rest(d) == bytes(16) for _, _, d, _ in out))
    self.camera_frame()
    out += self.sent(20, enabled=True, long_active=True)
    self.assertEqual(lfahda_rest(bytes(self.cam)), lfahda_rest(out[-1][2]))
    self.camera_frame(on=False)
    stale = self.sent(30, enabled=True, long_active=True)
    self.assertEqual(lfahda_rest(bytes(self.cam)), lfahda_rest(stale[0][2]))  # still fresh
    self.assertEqual(bytes(16), lfahda_rest(stale[-1][2]))                  # stale: the zero frame
    counters = [d[2] for _, _, d, _ in out + stale]
    self.assertEqual([(counters[0] + i) % 256 for i in range(len(counters))], counters)


class TestIoniq9LfahdaStockLong(unittest.TestCase):
  def test_zero_frame(self):
    # stock longitudinal: the zero frame, whatever the camera sends
    loop = Loop(alpha_long=False)
    loop.bench.cam_values['LFAHDA_CLUSTER'] = {}
    loop.bench.raw_cam = bytes(range(16))
    out = []
    for _ in range(20):
      out += [s for s in loop.step() if s[0] == LFAHDA_CLUSTER]
    self.assertTrue(out and all(lfahda_rest(d) == bytes(16) for _, _, d, _ in out))


class TestIoniq9LongitudinalCameraMain(unittest.TestCase):
  def test_set_needs_the_camera_main(self):
    # the camera boots with MAIN off: SET engages nothing (panda) and cruise is not available (openpilot's no-entry) until the
    # driver's MAIN press turns the camera's MAIN on
    loop = Loop(alpha_long=True)
    loop.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    loop.set_speed(10.)
    for _ in range(10):
      loop.step()
    assert not loop.cs.cruiseState.available
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      loop.step()
    assert not loop.lib.get_controls_allowed()
    loop.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1
    loop.step()
    assert loop.cs.cruiseState.available
    loop.engage()


def only(sends, addr):
  found = [s for s in sends if s[0] == addr]
  assert len(found) == 1, (hex(addr), found)
  return found[0]


class TestIoniq9AngleSteering(unittest.TestCase):
  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):  # the panda's speed filter fills (6 frames) before anything steers
      self.loop.step()

  def test_not_steering(self):
    # LFA_ALT every frame at level 1, the measured angle and no gain; LFA requests nothing
    for _ in range(5):
      sends = self.loop.step(angle=30.)
      addr, bus, dat, allowed = only(sends, LFA_ALT)
      f = lfa_alt_fields(dat)
      assert (bus, len(dat), allowed) == (E, 24, True)
      assert (f['lvl2'], f['lvl1'], f['gain'], f['esa'], f['boost']) == (1, 0, 0, 0, 0)
      assert f['angle'] == 125  # MDPS_EstStrAnglVal 12.5 deg, not the 30 deg asked for
      _, bus, dat, allowed = only(sends, LFA)
      assert (bus, allowed, (dat[6] >> 4) & 3, dat[12]) == (E, True, 0, 0)
    assert self.loop.actuators.steeringAngleDeg == 12.5

  def test_counter_and_checksum(self):
    frames = [only(self.loop.step(), addr)[2] for _ in range(300) for addr in (LFA_ALT,)]
    counters = [lfa_alt_fields(d)['counter'] for d in frames]
    assert all((b - a) % 256 == 1 for a, b in zip(counters, counters[1:], strict=False))
    assert {lfa_alt_fields(d)['checksum'] == hkg_can_fd_checksum(LFA_ALT, None, bytearray(d)) for d in frames} == {True}

  def test_steers_inside_the_panda_limits(self):
    loop = self.loop
    loop.engage()
    VM = VehicleModel(get_safety_CP())
    for v in (0., 1., 3., 4.5, 8., 15., 25., 35.):
      loop.set_speed(v)
      # vEgo settles, across the low-speed gate both ways (the release ramp, the restart), openpilot asking for the measured
      # angle so that it steers again past the start window when above the gate
      for i in range(50 + CarControllerParams.START_AGREE_FRAMES + CarControllerParams.START_WINDOW_FRAMES):
        sends = loop.step(enabled=True, lat_active=True, angle=loop.measured())
        assert all(allowed for *_, allowed in sends), v
        if i >= 50 and v < LOW_SPEED_RESUME:  # vEgo settled below the gate, the request at the wheel: the gate holds it
          assert lfa_alt_fields(only(sends, LFA_ALT)[2])['lvl2'] == 1, v
      for target in (90., -400., 0.):
        for _ in range(150):
          sends = loop.step(enabled=True, lat_active=True, angle=target)
          for addr, _bus, dat, allowed in sends:
            assert allowed, (v, target, hex(addr), lfa_alt_fields(dat) if addr == LFA_ALT else dat.hex())
          f = lfa_alt_fields(only(sends, LFA_ALT)[2])
          assert f['lvl2'] == (2 if v > LOW_SPEED_RESUME else 1), v  # below the low-speed gate it does not steer
          v_lim = max(v, 1.)
          assert abs(f['angle']) <= math.ceil(min(get_max_angle_vm(v_lim, VM, CarControllerParams(loop.CP)), 175.) * 10)
    assert loop.lib.get_controls_allowed()

  def test_reaches_the_target(self):
    self.loop.engage()
    self.loop.start_steering()
    for _ in range(300):
      sends = self.loop.step(enabled=True, lat_active=True, angle=-20.)
    assert lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == -200
    assert self.loop.actuators.steeringAngleDeg == -20.

  def test_lateral_accel_limit_at_the_wheel_speed(self):
    # the limit is taken at vEgoRaw (the wheel speed mean, as the panda): held at the limit, not below it
    loop = self.loop
    loop.set_speed(25.)
    loop.engage()
    loop.start_steering()
    for _ in range(400):
      sends = loop.step(enabled=True, lat_active=True, angle=90.)
    limit = get_max_angle_vm(25., VehicleModel(get_safety_CP()), CarControllerParams(loop.CP))
    assert abs(lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] - limit * 10) <= 1, limit

  def test_eps_angle_limit(self):
    loop = self.loop
    loop.set_speed(4.5)  # just above the low-speed gate: the lateral accel limit allows far more than 175 deg
    loop.engage()
    loop.start_steering()
    for _ in range(300):
      sends = loop.step(enabled=True, lat_active=True, angle=-400.)
      assert only(sends, LFA_ALT)[3]
    assert lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == -1750  # 175 deg: the panda's max_angle

  def test_low_speed_rate_cap(self):
    # below ~10 m/s the lateral jerk limit allows more than the EPS should see: MAX_ANGLE_RATE per frame
    loop = self.loop
    loop.set_speed(4.5)  # just above the low-speed gate
    loop.engage()
    loop.start_steering()
    VM = VehicleModel(get_safety_CP())
    assert get_max_angle_delta_vm(4.5, VM, CarControllerParams(loop.CP)) > 4 * CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE
    last = lfa_alt_fields(only(loop.step(enabled=True, lat_active=True, angle=loop.measured()), LFA_ALT)[2])['angle']
    deltas = []
    for _ in range(50):
      angle = lfa_alt_fields(only(loop.step(enabled=True, lat_active=True, angle=150.), LFA_ALT)[2])['angle']
      deltas.append(angle - last)
      last = angle
    assert max(deltas) == 11 and min(deltas) >= 10  # 1.1 deg per frame, the fork's highest low-speed rate

  def test_gain(self):
    loop = self.loop
    loop.engage()
    loop.start_steering(window=False)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(70)]
    assert gains[0] == CarControllerParams.ANGLE_GAIN_MIN == 25
    assert all(0 < b - a <= 5 for a, b in zip(gains, gains[1:], strict=False) if a < 250)
    assert gains[-1] == 250 == CarControllerParams.ANGLE_GAIN_MAX  # the panda's ceiling
    # the driver steers: gives way fast, as the fork drove (20 raw a frame on steeringPressed, which the MDPS took
    # without fault), down to the minimum and never to 0 while steering. steeringPressed itself lags the torque by
    # its 5-frame debounce, so the drop starts on the 6th frame.
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(30)]
    assert gains[-1] == 25 and min(gains) == 25, gains
    assert all(0 <= a - b <= 20 for a, b in zip(gains, gains[1:], strict=False)), gains  # never up, never a jump
    first_drop = next(i for i, g in enumerate(gains) if g < 250)
    assert first_drop <= 6 and gains.index(25) - first_drop <= 11, gains  # 250 -> 25 in 12 frames (0.12 s)
    # the driver lets go: climbs back at the engagement rate (ANGLE_GAIN_STEP_UP, 4 counts: 0.57 s to full)
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 0
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(70)]
    assert all(0 <= b - a <= 5 for a, b in zip(gains, gains[1:], strict=False)), gains
    steps = (CarControllerParams.ANGLE_GAIN_MAX - CarControllerParams.ANGLE_GAIN_MIN) / CarControllerParams.ANGLE_GAIN_STEP_UP
    assert sum(25 < g < 250 for g in gains) >= math.floor(steps) - 1 and gains[-1] == 250, gains  # about 56 frames
    # not steering: 0 at once
    assert lfa_alt_fields(only(loop.step(enabled=True), LFA_ALT)[2])['gain'] == 0

  def test_gain_gives_way_mid_climb(self):
    # the driver steers while the gain is still climbing (just engaged): it turns down at once, never climbs on
    loop = self.loop
    loop.engage()
    loop.start_steering(window=False)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(20)]
    assert 25 < gains[-1] < 250, gains
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    for _ in range(5):  # steeringPressed debounce: still climbing
      loop.step(enabled=True, lat_active=True)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(10)]
    assert all(b < a or b == 25 for a, b in zip(gains, gains[1:], strict=False)) and gains[-1] == 25, gains

  def test_gain_step_whatever_the_climb(self):
    # review r1 B1: the step limit holds on the wire, in raw counts, wherever in the climb the driver takes over. With a
    # float gain, a press after 7 or 9 climbing frames sent 75 -> 54 (21 counts) through the packer's rounding.
    for climbing in range(1, 70):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      loop.engage()
      loop.start_steering(window=False)
      sends = [loop.step(enabled=True, lat_active=True) for _ in range(climbing)]
      loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
      sends += [loop.step(enabled=True, lat_active=True) for _ in range(20)]
      frames = [only(s, LFA_ALT) for s in sends]
      assert all(f[3] for f in frames), climbing  # the panda takes every frame
      gains = [lfa_alt_fields(f[2])['gain'] for f in frames]
      steps = [b - a for a, b in zip(gains, gains[1:], strict=False)]
      assert all(-CarControllerParams.ANGLE_GAIN_STEP_DOWN <= d <= CarControllerParams.ANGLE_GAIN_STEP_UP for d in steps), \
        (climbing, gains)
      assert CarControllerParams.ANGLE_GAIN_STEP_DOWN == 20 and gains[-1] == 25, (climbing, gains)  # the fork's 20 counts

  def test_gain_counts_reach_the_wire(self):
    # the controller's whole counts are the counts on the wire: the packer's scaling never rounds one to its neighbour
    packer = CANPacker('hyundai_canfd_generated')
    for raw in range(251):
      dat = packer.make_can_msg('LFA_ALT', 0, {'ADAS_ACIAnglTqRedcGainVal': raw * CarControllerParams.ANGLE_GAIN_SCALE})[1]
      assert lfa_alt_fields(dat)['gain'] == raw

  def test_lfa_state(self):
    self.loop.engage()
    self.loop.start_steering(window=False)
    dat = only(self.loop.step(enabled=True, lat_active=True), LFA)[2]
    assert (dat[3], dat[4], dat[5], dat[6] & 0x3F, dat[9] & 3, dat[11], dat[12]) == (24, 128, 0, 0, 2, 4, 0)
    dat = only(self.loop.step(enabled=True), LFA)[2]
    assert (dat[3], dat[4]) == (0, 64)


class TestIoniq9SteersOnlyWhenAllowed(unittest.TestCase):
  """openpilot's CarControl lags the CAN by a loop: on the frame the panda exits, the controller must already stop."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering(window=False)
    for _ in range(20):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=2)

  def assert_frame(self, sends, lvl2):
    addr, bus, dat, allowed = only(sends, LFA_ALT)
    assert allowed and lfa_alt_fields(dat)['lvl2'] == lvl2, (allowed, lfa_alt_fields(dat))

  def test_brake(self):
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    for _ in range(5):  # openpilot still asks to steer
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    assert not self.loop.lib.get_controls_allowed()

  def test_stock_cruise_off(self):
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    for _ in range(5):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    assert not self.loop.lib.get_controls_allowed()

  def test_lateral_needs_openpilot_engaged(self):
    # latActive without enabled (the fork's AlwaysLateral) does not steer, even while the panda would allow it
    for _ in range(5):
      self.assert_frame(self.loop.step(enabled=False, lat_active=True, angle=15.), lvl2=1)
    assert self.loop.lib.get_controls_allowed()
    for _ in range(CarControllerParams.START_AGREE_FRAMES - 1):  # engaged again: a new start, held by the start check
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=2)

  def test_restart_with_cruise_on(self):
    # openpilot restarts while the stock cruise is on and stays disengaged (no rising edge): nothing steers, all accepted
    loop = Loop()
    loop.set_speed(10.)
    loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    for _ in range(50):
      self.assertTrue(only(loop.step(), LFA_ALT)[3])
    assert not loop.lib.get_controls_allowed()


class TestIoniq9Longitudinal(unittest.TestCase):
  """openpilot long (alpha): SCC_CONTROL (0x1A0) inside [-3.5, 2.0], exactly 0 when the panda does not allow accel."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    assert self.loop.CP.openpilotLongitudinalControl
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()  # SET released: the panda's long mode enters controls on the button

  def drive(self, n, accel, **kw):
    """n frames engaged asking for accel; every frame accepted. Returns the last SCC_CONTROL (aReqValue, aReqRaw)."""
    last = None
    for _ in range(n):
      args = dict(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=accel) | kw
      sends = self.loop.step(**args)
      for addr, bus, dat, allowed in sends:
        assert allowed, (hex(addr), bus, dat.hex())
      scc = [s for s in sends if s[0] == SCC_CONTROL]
      if scc:
        last = scc_accel(scc[0][2])
    return last

  def test_messages(self):
    sends = self.loop.step(enabled=True, long_active=True) + self.loop.step(enabled=True, long_active=True)
    assert {(a, b) for a, b, _, _ in sends} == {(LFA_ALT, E), (LFA, E), (LFAHDA_CLUSTER, E), (SCC_CONTROL, E), (MDPS, CAM)}
    assert all(allowed for *_, allowed in sends)

  def test_camera_main_off_exits(self):
    # the driver switches MAIN off while engaged: the panda exits on the camera's frame and cruise is no longer available
    # (openpilot disengages on it); our next SCC_CONTROL, disengaged, is accepted
    self.drive(20, 0.5)
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.step(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=0.5)
    assert not self.loop.lib.get_controls_allowed()
    assert not self.loop.cs.cruiseState.available
    sends = self.loop.step() + self.loop.step()  # SCC_CONTROL goes out every second frame
    assert only(sends, SCC_CONTROL)[3]
    assert scc_accel(only(sends, SCC_CONTROL)[2]) == (0, 0)

  def test_camera_fca_not_replaced(self):
    # no "AEB off" ADRV_0x160: the panda forwards the camera's own frame (its FCA / AEB), engaged or not
    sends = []
    for enabled in (False, True, False):
      for _ in range(50):
        sends += self.loop.step(enabled=enabled, long_active=enabled)
    assert {a for a, *_ in sends} >= {SCC_CONTROL, LFA_ALT}
    assert ADRV_0x160 not in {a for a, *_ in sends}

  def test_accel_limits(self):
    assert self.drive(100, 1.0) == (100, 100)
    assert self.drive(100, 5.0) == (200, 200)    # ACCEL_MAX
    assert self.drive(300, -10.0) == (-350, -350)  # ACCEL_MIN

  def test_disengaged(self):
    self.drive(100, 1.5)
    assert self.drive(2, 1.5, enabled=False, long_active=False) == (0, 0)

  def test_gas_on_this_frame(self):
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    # openpilot has not seen the pedal yet (no override): the frame is 0 anyway, and the panda keeps controls
    assert self.drive(4, 1.5) == (0, 0)
    assert self.loop.lib.get_controls_allowed() and self.loop.lib.get_gas_pressed_prev()

  def scc_frames(self, n, accel, **kw):
    """n frames engaged asking for accel; the SCC_CONTROL (aReqValue, aReqRaw) of each SCC tick, all accepted."""
    out = []
    for _ in range(n):
      args = dict(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=accel) | kw
      for addr, bus, dat, allowed in self.loop.step(**args):
        assert allowed, (hex(addr), bus, dat.hex())
        if addr == SCC_CONTROL:
          out.append(scc_accel(dat))
    return out

  def assert_ramps_from_zero(self, frames, target):
    values = [v for v, _ in frames]
    assert values[0] == 10, frames  # ACC_JERK / 50 = 0.1 m/s^2 above the 0 just sent
    assert all(0 <= b - a <= 10 for a, b in zip(values, values[1:], strict=False)), values
    assert values[-1] == target and all(r == target for _, r in frames), frames  # aReqRaw is the request itself

  def test_gas_release_ramps(self):
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    # openpilot keeps asking for 1.5 under the pedal override: every frame is 0
    assert set(self.scc_frames(100, 1.5, long_active=False, override=True)) == {(0, 0)}
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 0
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def test_pedal_before_carcontrol_ramps(self):
    # a short press openpilot never sees (no override in CarControl): the pedal frames are 0, the release climbs from 0
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    assert set(self.scc_frames(10, 1.5)) == {(0, 0)}
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 0
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def assert_brakes_at_once(self, frames):
    # stock: the first SCC tick moves at most 0.1 from the previous request, the next one is the request itself
    assert frames[1:] == [(-350, -350)] * (len(frames) - 1), frames

  def test_braking_follows_the_request(self):
    assert self.drive(100, 2.0) == (200, 200)
    frames = self.scc_frames(20, -3.5)
    assert frames[0] == (190, -350), frames
    self.assert_brakes_at_once(frames)

  def test_stock_tracking_after_the_climb(self):
    # once the climb has reached the request, a higher request is followed as stock does: 0.1 on the first tick, then
    # the request itself (not another climb)
    assert self.drive(100, 0.5) == (50, 50)
    frames = self.scc_frames(6, 2.0)
    assert [v for v, _ in frames] == [60, 200, 200], frames

  def test_braking_during_the_climb(self):
    self.drive(100, 1.5)
    self.scc_frames(10, 1.5, enabled=False, long_active=False, lat_active=False)
    assert [v for v, _ in self.scc_frames(6, 1.5)] == [10, 20, 30]  # climbing back after the re-engage
    self.assert_brakes_at_once(self.scc_frames(20, -3.5))

  def test_reengage_ramps(self):
    self.drive(100, 1.5)
    assert set(self.scc_frames(10, 1.5, enabled=False, long_active=False, lat_active=False)) == {(0, 0)}
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def test_brake_on_this_frame(self):
    self.drive(100, -1.0)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    assert self.drive(4, -1.0) == (0, 0)
    assert not self.loop.lib.get_controls_allowed()

  def test_steers_with_openpilot_long(self):
    # no stock cruise state to wait for: openpilot's own long is on
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    self.drive(CarControllerParams.START_AGREE_FRAMES - 1, 0.5)  # openpilot asks for the measured 12.5: held, then steers
    assert lfa_alt_fields(only(self.loop.step(enabled=True, long_active=True, lat_active=True, angle=12.5), LFA_ALT)[2])['lvl2'] == 2

  def test_refused_accel_while_gas(self):
    # the harness sees a controller that ignores the pedal: the panda refuses its nonzero accel
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    self.loop.rx()
    self.loop.rx()
    _, dat, _ = self.loop.bench.pt.make_can_msg("SCC_CONTROL", E, {"ACCMode": 1, "aReqRaw": 1.5, "aReqValue": 1.5})
    assert not self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(SCC_CONTROL, E, dat))


class TestIoniq9Buttons(unittest.TestCase):
  """CANCEL and RES on CRUISE_BUTTONS (0x1CF) to the camera bus: the panda passes CANCEL only while the stock cruise is
  on and RES only while it allows controls."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(30):  # past the controller's 0.25 s between presses
      self.loop.step()

  def press(self, **kw):
    """Hold a request until the controller sends; returns [(button, bus, allowed)] of that frame."""
    for _ in range(20):
      buttons = [(dat[2] & 0x7, bus, allowed) for addr, bus, dat, allowed in self.loop.step(**kw) if addr == CRUISE_BUTTONS]
      if buttons:
        return buttons
    raise AssertionError('no CRUISE_BUTTONS sent')

  def test_cancel_while_cruise_engaged(self):
    self.loop.engage()
    assert set(self.press(enabled=True, cancel=True)) == {(Buttons.CANCEL, 2, True)}

  def test_cancel_at_startup_with_cruise_on(self):
    # openpilot restarted with the stock cruise on: controlsd cancels it, the panda lets the cancel through
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert not self.loop.lib.get_controls_allowed()
    assert set(self.press(cancel=True)) == {(Buttons.CANCEL, 2, True)}

  def test_cancel_refused_without_cruise(self):
    assert set(self.press(cancel=True)) == {(Buttons.CANCEL, 2, False)}

  def test_resume_while_engaged(self):
    self.loop.engage()
    assert set(self.press(enabled=True, resume=True)) == {(Buttons.RES_ACCEL, 2, True)}

  def test_resume_refused_without_controls(self):
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert set(self.press(resume=True)) == {(Buttons.RES_ACCEL, 2, False)}

  def test_no_buttons_with_openpilot_long(self):
    loop = Loop(alpha_long=True)
    loop.set_speed(10.)
    for _ in range(40):
      assert not [s for s in loop.step(cancel=True) if s[0] == CRUISE_BUTTONS]


class TestIoniq9Init(unittest.TestCase):
  def test_no_ecu_disable(self):
    # camera-SCC harness: the panda blocks the camera's SCC_CONTROL, nothing is switched off by diagnostics
    from unittest import mock
    from opendbc.car.hyundai.interface import CarInterface
    for alpha_long in (False, True):
      CP = Bench(alpha_long=alpha_long).CP
      can_send = mock.Mock()
      CarInterface.init(CP, mock.Mock(return_value=[]), can_send)
      CarInterface.deinit(CP, mock.Mock(return_value=[]), can_send)
      can_send.assert_not_called()


class TestIoniq9LowSpeedGate(unittest.TestCase):
  """No lateral below 12 km/h (minSteerSpeed), back only from 15 km/h; the wheel is handed back over the gain ramp.

  2026-12-17, route 07: in a garage at 8-12 km/h, with no lane lines, the model's path turned right and openpilot asked for
  -72 deg (the driver held the wheel). The excursion began at 12.3 km/h. Stock v1.0 steers down to 0.3 m/s."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(20 * KPH)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()  # past the start check, so the tests below ask for what they test

  def drive(self, kph, frames, angle=0., accel=2.8):
    """To kph at accel m/s^2 (a step would make vEgo's filter overshoot by ~1 km/h), then frames there, openpilot asking to
    steer to angle: [(LFA_ALT fields, low_speed_gate)] from the ramp's start, every frame allowed"""
    now = self.loop.bench.values['WHEEL_SPEEDS']['WHL_SpdFLVal']
    step = accel * 3.6 * DT_CTRL  # km/h a frame
    ramp = [now + (kph - now) * i / n for n in [max(1, math.ceil(abs(kph - now) / step))] for i in range(1, n + 1)]
    out = []
    for v in ramp + [kph] * frames:
      self.loop.set_speed(v * KPH)
      sends = self.loop.step(enabled=True, lat_active=True, angle=angle)
      assert all(allowed for *_, allowed in sends), (kph, sends)
      out.append((lfa_alt_fields(only(sends, LFA_ALT)[2]), self.loop.CI.CS.low_speed_gate))
    return out

  def test_car_params(self):
    # the Ioniq 9 only: every other Hyundai keeps upstream's minSteerSpeed
    assert abs(self.loop.CP.minSteerSpeed - 12 * KPH) < 1e-6
    for platform in CAR:
      if platform == CAR.HYUNDAI_IONIQ_9:
        continue
      CP = CarInterface.get_params(platform, gen_empty_fingerprint(), [], alpha_long=False, is_release=False, docs=False)
      expected = 32 * CV.MPH_TO_MS if CP.flags & HyundaiFlags.MIN_STEER_32_MPH else \
                 60 * CV.KPH_TO_MS if platform == CAR.HYUNDAI_GENESIS else 0.
      assert abs(CP.minSteerSpeed - expected) < 1e-6, platform

  def test_hysteresis(self):
    # off below 13 km/h (release from minSteerSpeed + 1), on again from 15 (minSteerSpeed + 3); the alert follows the gate
    for kph, gate in ((20, False), (13.4, False), (12.6, True), (14.6, True), (13.4, True), (15.4, False), (13.4, False)):
      self.drive(kph, 50)
      assert self.loop.CI.CS.low_speed_gate == gate == self.loop.cs.lowSpeedAlert, kph

  def test_release(self):
    # steering at 20 km/h, then slowing gently (0.5 m/s^2) below the gate while the model asks for more: the command goes to
    # the measured angle (the driver holds the wheel at -20) at the usual rate and the gain down 20 a frame to 25 (the lowest
    # the fork steered with), then level 1 with gain 0, the step every disengagement makes. Nothing after that.
    steady = self.drive(20, 100, angle=-30.)[-1][0]
    assert (steady['lvl2'], steady['gain'], steady['angle']) == (2, 250, -300)
    self.loop.follow_angle = False
    self.loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = -20.
    frames = self.drive(12.5, 100, angle=-60., accel=0.5)
    first = next(i for i, (_, gate) in enumerate(frames) if gate)
    before, gated = frames[first - 1][0], [f for f, _ in frames[first:]]
    assert all(gate for _, gate in frames[first:])
    assert (before['lvl2'], before['gain']) == (2, 250) and before['angle'] < -500  # above the gate it followed the model
    release = [f for f in gated if f['lvl2'] == 2]
    assert gated[:len(release)] == release and len(release) == 12, gated[:15]  # contiguous, from the gate's first frame
    gains = [before['gain']] + [f['gain'] for f in release]
    assert all(0 < a - b <= CarControllerParams.ANGLE_GAIN_STEP_DOWN for a, b in zip(gains, gains[1:], strict=False)), gains
    assert gains[-1] == CarControllerParams.ANGLE_GAIN_MIN == min(gains) and gated[len(release)]['gain'] == 0, gains
    angles = [before['angle']] + [f['angle'] for f in release]
    assert angles[-1] < -300  # still far from the measured -200 when the ramp ends: every release frame moved toward it
    assert all(10 <= b - a <= 11 for a, b in zip(angles, angles[1:], strict=False)), angles  # at the rate limit, not the model
    assert all((f['lvl2'], f['gain'], f['angle']) == (1, 0, -200) for f in gated[len(release):])
    assert steady['gain'] == 250

  def test_deceleration_through_the_floor(self):
    # review r1 B1/B4: slowing through 13 and 12 km/h at any rate, with latActive as controlsd sends it (from the previous
    # loop's vEgo, so a frame late): never level 2 at or below minSteerSpeed (12 km/h on this frame's vEgo), level 1 and gain 0
    # from the first such frame on. Up to 8 m/s^2 the release ends with the gain at 25, the step every disengagement makes;
    # each ramp step stays within 20 counts or what the speed ceiling asks for that frame's drop in vEgo (225 counts over
    # 0.7 km/h), never up.
    floor = self.loop.CP.minSteerSpeed
    for accel in (0.5, 1., 2., 3.5, 6., 8., 12.):
      self.setUp()
      self.drive(20, 100, angle=-30.)
      last = self.drive(13.2, 0, angle=-30., accel=accel)[-1][0]
      step = accel * 3.6 * DT_CTRL
      prev_v, frames = self.loop.cs.vEgo, []
      start_v, start_gain = prev_v, last['gain'] if last['lvl2'] == 2 else 0
      assert start_gain > CarControllerParams.ANGLE_GAIN_MIN, (accel, last)  # still steering at 13.2 km/h
      for i in range(1, int(4 / step) + 1):  # 13.2 -> 9.2 km/h
        self.loop.set_speed((13.2 - i * step) * KPH)
        sends = self.loop.step(enabled=True, lat_active=prev_v > floor, angle=-30.)  # controlsd: vEgo <= minSteerSpeed
        assert all(allowed for *_, allowed in sends), accel
        prev_v = self.loop.cs.vEgo
        frames.append((lfa_alt_fields(only(sends, LFA_ALT)[2]), self.loop.cs.vEgo))
      below = next(i for i, (_, v) in enumerate(frames) if v <= floor)
      assert all((f['lvl2'], f['gain']) == (1, 0) for f, _ in frames[below:]), (accel, frames[below])
      steering = [f['gain'] for f, _ in frames[:below] if f['lvl2'] == 2]
      assert steering and steering == sorted(steering, reverse=True) and min(steering) >= 25, (accel, steering)
      assert all(f['lvl2'] == 1 for f, _ in frames[len(steering):]), accel  # stopped once, never back
      vs = [start_v] + [v for _, v in frames[:len(steering)]]
      for k, (a, b) in enumerate(zip([start_gain] + steering, steering, strict=False)):
        ceiling_drop = (225 / 0.7) * (vs[k] - vs[k + 1]) / KPH
        assert a - b <= max(CarControllerParams.ANGLE_GAIN_STEP_DOWN, ceiling_drop + 1), (accel, k, steering)
      if accel <= 8.:
        assert steering[-1] == CarControllerParams.ANGLE_GAIN_MIN, (accel, steering)

  def test_speed_jumps_through_the_floor(self):
    # the speed reading drops past the gate and the floor in one frame (vEgo's filter resets on a jump over 2 m/s) while
    # controlsd's latActive, a loop late, still says steer: level 1 and gain 0 on that frame, also at exactly 12.0 km/h
    for kph in (12.0, 11.5):
      self.setUp()
      self.drive(20, 100, angle=-30.)
      self.loop.set_speed(kph * KPH)
      f = lfa_alt_fields(only(self.loop.step(enabled=True, lat_active=True, angle=-30.), LFA_ALT)[2])
      assert abs(self.loop.cs.vEgo - kph * KPH) < 1e-6 and self.loop.CI.CS.low_speed_gate, kph
      assert (f['lvl2'], f['gain']) == (1, 0), (kph, f)

  def test_engaged_below_the_gate(self):
    # engaged and crawling: openpilot asks to steer, the controller never does; the camera still gets its copies
    self.drive(10, 100)  # releases
    start = len(self.loop.camera)
    frames = self.drive(10, 300, angle=self.loop.measured())  # at the wheel: the gate and the floor hold it, not the start check
    assert {(f['lvl2'], f['gain']) for f, _ in frames} == {(1, 0)}
    assert self.loop.lib.get_controls_allowed()
    seen = self.loop.camera[start:]
    assert len(seen) == len(frames) and {kind for kind, _ in seen} == {'copy'} and {mdps_lv2(d) for _, d in seen} == {1}

  def test_no_chatter_at_a_crawl(self):
    # below the gate, speed between 12.5 and 14.6 km/h: no steering frame. From 15 km/h it starts as an engagement does.
    self.drive(12.5, 100)
    for _ in range(15):  # the request at the wheel: the gate alone holds it, not the start check
      for kph in (12.5, 14.6):
        assert {f['lvl2'] for f, _ in self.drive(kph, 20, angle=self.loop.measured())} == {1}, kph
    gains = [f['gain'] for f, _ in self.drive(15.5, 100, angle=self.loop.measured()) if f['lvl2'] == 2]
    assert gains[0] == CarControllerParams.ANGLE_GAIN_MIN and gains[-1] == CarControllerParams.ANGLE_GAIN_MAX, gains
    assert all(0 <= b - a <= CarControllerParams.ANGLE_GAIN_STEP_UP for a, b in zip(gains, gains[1:], strict=False)), gains

  def test_release_while_the_driver_steers(self):
    # the driver steering: the gain is already down at 25, so the wheel is handed back on the gate's first frame
    self.drive(20, 100, angle=-30.)
    self.loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    assert self.drive(20, 30, angle=-30.)[-1][0]['gain'] == CarControllerParams.ANGLE_GAIN_MIN
    gated = [f for f, gate in self.drive(12.5, 50, angle=-30.) if gate]
    assert [(f['lvl2'], f['gain']) for f in gated[:3]] == [(1, 0)] * 3

  def test_brake_during_release(self):
    # the brake mid-release: level 1 on that frame (the panda exits controls on it), not the rest of the ramp
    self.drive(20, 100, angle=-30.)
    self.drive(13.2, 0, angle=-30., accel=0.5)
    self.loop.set_speed(12.9 * KPH)
    gains = []
    for _ in range(100):
      f = lfa_alt_fields(only(self.loop.step(enabled=True, lat_active=True, angle=-30.), LFA_ALT)[2])
      if self.loop.CI.CS.low_speed_gate:
        gains.append(f['gain'])
      if len(gains) == 3:
        break
    assert gains == [230, 210, 190], gains
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    f = lfa_alt_fields(only(self.loop.step(enabled=True, lat_active=True, angle=-30.), LFA_ALT)[2])
    assert (f['lvl2'], f['gain']) == (1, 0)

  def test_start_inside_the_band(self):
    # openpilot (re)started at 14 km/h, between the two thresholds: the gate starts closed, so no steering until 15 km/h
    loop = Loop()
    loop.set_speed(14 * KPH)
    for _ in range(10):
      loop.step()
    loop.engage()
    self.loop = loop
    assert {f['lvl2'] for f, _ in self.drive(14, 200, angle=loop.measured())} == {1}  # in agreement: the gate alone holds it
    assert 2 in {f['lvl2'] for f, _ in self.drive(15.5, 50, angle=loop.measured())}

  def test_camera_across_the_gate(self):
    # through steering, the release, the crawl and steering again, the camera reads only copies with its own request (1):
    # the real MDPS (ACTIVE while openpilot steers) never reaches it, and no copy is missed
    start = len(self.loop.camera)
    n = 0
    for kph, frames in ((20, 100), (12.5, 100), (14, 100), (16, 100), (11, 100)):
      n += len(self.drive(kph, frames, angle=-30.))
    seen = self.loop.camera[start:]
    assert len(seen) == n and {kind for kind, _ in seen} == {'copy'} and {mdps_lv2(d) for _, d in seen} == {1}
    assert all((b[2] - a[2]) % 256 == 1 for (_, a), (_, b) in zip(seen, seen[1:], strict=False))


# route 08 (2026-12-17), openpilot's request (carControl.actuators.steeringAngleDeg) and the wheel speed from latActive on,
# 10 Hz: (km/h, request deg). 06:35:24.49, the wheel at +3.0: the port answered with -7.3 at gain 57 0.1 s later and drove
# the wheel to -9 against the driver.
ROUTE08_0635 = [
  (14.8, -6.2), (14.7, -78.4), (14.7, -72.8), (14.6, -74.9), (14.6, -70.7), (14.7, -68.5), (14.8, -62.8), (15.1, -64.2),
  (15.2, -61.5), (15.4, -61.0), (15.6, -56.7), (15.9, -55.9), (16.3, -50.0), (16.6, -49.9), (16.9, -48.1), (17.3, -46.6),
  (17.8, -43.4), (18.3, -41.6), (18.7, -41.0), (19.0, -38.9), (19.4, -39.0), (19.7, -38.4), (20.0, -38.3), (20.3, -35.5),
  (20.5, -33.4), (20.8, -31.8), (20.9, -30.9), (21.1, -31.3), (21.2, -29.9), (21.4, -27.3), (21.7, -23.1), (22.0, -21.7),
  (22.1, -21.8), (22.3, -21.1), (22.5, -17.1), (22.7, -14.0), (22.8, -11.6), (23.0, -11.5), (23.2, -8.8), (23.3, -6.8),
  (23.3, -2.7),
]
# 06:37:51.28, 20 Hz, the wheel held at +27.6: the port turned it to +70 in 0.45 s
ROUTE08_0637 = [
  (14.1, 57.2), (14.0, 105.8), (14.0, 100.5), (14.0, 105.0), (14.0, 92.9), (14.0, 91.4), (14.0, 90.0), (14.0, 82.9),
  (14.0, 77.1), (14.0, 74.3), (14.1, 71.9), (14.2, 74.0), (14.3, 69.2), (14.3, 64.0), (14.4, 57.4), (14.5, 54.7),
  (14.6, 50.8), (14.7, 47.8), (14.8, 46.6), (14.9, 43.8), (15.1, 42.6), (15.2, 41.3), (15.4, 37.0), (15.6, 33.0),
  (15.8, 29.2), (15.9, 26.3), (16.0, 23.3), (16.2, 19.3), (16.3, 21.4), (16.6, 19.9), (16.8, 21.4), (17.1, 20.1),
  (17.3, 19.9), (17.5, 17.8), (17.7, 15.2),
]


class TestIoniq9StartAgreement(unittest.TestCase):
  """Every start is held until openpilot's request agrees with the wheel (CarControllerParams.START_*).

  2026-12-17, route 08: at 06:35:24 openpilot engaged at 14.8 km/h asking for -78 deg with the wheel at +3, and at 06:37:51
  it asked for 100 with the wheel at +28 and turned it to +70 in 0.45 s. The port sent level 2 on the first frame of both."""

  # the PM's picks (2026-12-18), written out rather than read from CarControllerParams, so a changed constant fails here
  EXIT, ENTER, AGREE, WINDOW, HOLD_MAX = 15., 30., 20, 100, 300

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(20 * KPH)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.follow_angle = False  # the wheel stays where the test puts it (the driver holds it)
    self.wheel(0.)

  def wheel(self, deg):
    self.loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = deg

  def frame(self, request, kph=None, **kw):
    """One frame engaged, openpilot asking for request (deg): the LFA_ALT fields, every frame allowed"""
    if kph is not None:
      self.loop.set_speed(kph * KPH)
    args = dict(enabled=True, lat_active=True, angle=request) | kw
    sends = self.loop.step(**args)
    assert all(allowed for *_, allowed in sends), sends
    return lfa_alt_fields(only(sends, LFA_ALT)[2])

  def to_speed(self, kph, **kw):
    """Not engaged, to kph at 2.8 m/s^2 (vEgo's filter follows), then 50 frames there"""
    now = self.loop.bench.values['WHEEL_SPEEDS']['WHL_SpdFLVal']
    n = max(1, math.ceil(abs(kph - now) / (2.8 * 3.6 * DT_CTRL)))
    for v in [now + (kph - now) * i / n for i in range(1, n + 1)] + [kph] * 50:
      self.loop.set_speed(v * KPH)
      self.loop.step(**kw)

  def held(self, f, wheel):
    return (f['lvl2'], f['gain'], f['angle']) == (1, 0, round(wheel * 10))

  def replay(self, rows, frames_per_row, wheel, tail=0):
    """route 08 rows from latActive on, the wheel held where it was; then tail frames on the last request"""
    self.to_speed(rows[0][0])
    self.wheel(wheel)
    out = []
    for kph, request in rows + [rows[-1]] * tail:
      for _ in range(frames_per_row if len(out) < len(rows) * frames_per_row else 1):
        out.append((request, self.frame(request, kph)))
    return out

  def test_route08_0637(self):
    # the request runs to 105.8 with the wheel at +27.6: no level 2 frame, the command stays at the wheel, until the request
    # has been within 15 deg of it for 0.2 s; then it starts as an engagement does (gain 25, the usual rate)
    out = self.replay(ROUTE08_0637, 5, 27.6)
    first = next(i for i, (_, f) in enumerate(out) if f['lvl2'] == 2)
    assert all(self.held(f, 27.6) for _, f in out[:first]), out[:first]
    wheel = self.loop.cs.steeringAngleDeg  # +27.6 as the car port reads it
    agree = [abs(r - wheel) < self.EXIT for r, _ in out[:first + 1]]
    assert agree[-self.AGREE:] == [True] * self.AGREE and not agree[-self.AGREE - 1], (first, agree)
    assert max(abs(r - 27.6) for r, _ in out[:first]) > 78  # the excursion was held
    assert out[first][1]['gain'] == CarControllerParams.ANGLE_GAIN_MIN and abs(out[first][1]['angle'] - 276) <= 11
    assert {f['lvl2'] for _, f in out[first:]} == {2}  # then steers on, the request near the wheel

  def test_route08_0635(self):
    # the request at -78 with the wheel at +3.0 and coming back slowly: held for START_HOLD_MAX_FRAMES (3 s) with no level 2
    # frame, then it starts anyway, the command moving to the request by at most START_SLOW_RATE (0.1 deg) a frame
    out = self.replay(ROUTE08_0635, 10, 3.0, tail=100)
    first = next(i for i, (_, f) in enumerate(out) if f['lvl2'] == 2)
    assert first == self.HOLD_MAX - 1, first  # the 300th frame of the start
    assert all(self.held(f, 3.0) for _, f in out[:first]), out[:first]
    assert max(abs(r - 3.0) for r, _ in out[:first]) > 81 and abs(out[first][0] - 3.0) > self.EXIT
    angles = [30] + [f['angle'] for _, f in out[first:]]
    caught = next(i for i, (r, f) in enumerate(out[first:]) if abs(f['angle'] / 10 - r) < CarControllerParams.START_SLOW_CAUGHT)
    assert caught > 30 and all(abs(b - a) <= 1 for a, b in zip(angles[:caught + 1], angles[1:caught + 2], strict=False)), angles
    assert out[first + 49][1]['angle'] == 30 - 50  # 0.5 s in: 5 deg from where the wheel was
    assert {f['lvl2'] for _, f in out[first:]} == {2}

  def test_route08_gate_openings(self):
    # the low-speed gate opening at 15 km/h is a start. route 08's engaged openings: 10.2 deg (06:36:04.75, a curve the
    # driver led) and 13.0 (06:39:54.49) steer after 0.2 s; 28.7 (06:38:56.03) is held while it stays that far
    for wheel, request, steers in ((0.2, -10.0, True), (0.9, 13.9, True), (1.1, 29.8, False)):
      self.setUp()
      self.to_speed(12.5)
      assert self.loop.CI.CS.low_speed_gate
      self.wheel(wheel)
      frames = []
      for _ in range(200):
        f = self.frame(request, 15.5)
        frames.append((self.loop.CI.CS.low_speed_gate, f))  # the gate as this frame's controller saw it
      opened = next(i for i, (gate, _) in enumerate(frames) if not gate)
      lvl2 = [f['lvl2'] for _, f in frames]
      if steers:
        first = lvl2.index(2)
        assert all(self.held(f, wheel) for _, f in frames[:first]) and set(lvl2[first:]) == {2}, (wheel, lvl2)
        assert first - opened == self.AGREE - 1, (wheel, opened, first)
      else:
        assert set(lvl2) == {1}, (wheel, lvl2)

  def test_agreement_thresholds(self):
    # held at 16 deg, steers at 14 after 0.2 s; a request flicking between 14 and 16 every 10 frames never steers (the 0.2 s
    # are in a row); none of these reach the 3 s cap
    for pattern, steers_at in (([16.] * 250, None), ([14.] * 250, self.AGREE - 1), (([14.] * 10 + [16.] * 10) * 12, None)):
      self.setUp()
      lvl2 = [self.frame(r)['lvl2'] for r in pattern]
      assert (lvl2.index(2) if 2 in lvl2 else None) == steers_at, (pattern[:20], lvl2)

  def start(self, request=0.):
    for _ in range(self.AGREE - 1):
      assert self.held(self.frame(request), 0.)
    f = self.frame(request)
    assert (f['lvl2'], f['gain']) == (2, CarControllerParams.ANGLE_GAIN_MIN), f

  def test_window_rehold(self):
    # in the first second of steering the request jumps 31 deg from the wheel: handed back as the low-speed gate does (the
    # command to the wheel at the usual rate, the gain down 20 a frame to 25, then level 1), held until it agrees again for
    # 0.2 s, then a new start (gain 25). A jump of 29 does not hold it.
    self.start()
    for _ in range(60):
      self.frame(0.)
    out = [self.frame(29.) for _ in range(5)]
    assert all(f['lvl2'] == 2 for f in out) and all(b['gain'] >= a['gain'] for a, b in zip(out, out[1:], strict=False)), out
    before = self.frame(0.)
    out = [self.frame(31.) for _ in range(30)]
    release = [f for f in out if f['lvl2'] == 2]
    assert out[:len(release)] == release and release and all(self.held(f, 0.) for f in out[len(release):]), out
    gains = [before['gain']] + [f['gain'] for f in release]
    assert gains[0] > 200 and all(0 < a - b <= 20 for a, b in zip(gains, gains[1:], strict=False)) and gains[-1] == 25, gains
    assert all(abs(f['angle']) <= abs(before['angle']) for f in release)  # toward the wheel, never toward the request
    out = [self.frame(0.) for _ in range(self.AGREE + 5)]
    assert [f['lvl2'] for f in out].index(2) == self.AGREE - 1 and out[self.AGREE - 1]['gain'] == 25

  def test_window_ends(self):
    # the 100th frame after the start is the window's last: 60 deg off there holds it; one frame later it is steered to
    for steady, holds in ((self.WINDOW - 1, True), (self.WINDOW, False)):
      self.setUp()
      self.start()
      for _ in range(steady):
        self.frame(0.)
      out = [self.frame(60.) for _ in range(100)]
      if holds:
        assert out[-1]['lvl2'] == 1 and all(f['angle'] <= out[0]['angle'] for f in out), out
      else:
        assert {f['lvl2'] for f in out} == {2} and out[-1]['angle'] > out[0]['angle'] + 500, out

  def test_window_driver_holds_the_wheel(self):
    # in the first second the command follows a request that moves slowly away while the driver holds the wheel at 0: once
    # the request is more than 30 deg from the wheel (not from the command, which is near the request) it is handed back
    self.start()
    out = [(r, self.frame(r)) for r in (0.5 * k for k in range(1, 90))]
    held = next(i for i, (_, f) in enumerate(out) if f['gain'] < out[i - 1][1]['gain'])
    assert 30. < out[held][0] <= 31. and abs(out[held - 1][1]['angle'] / 10 - out[held - 1][0]) < 2, out[held - 1:held + 1]

  def test_cap(self):
    # the request 60 deg off for good: level 1 for 299 frames, then steering at 0.1 deg a frame until within 1 deg of the
    # request, then at the usual rate; no window check after a capped start (a jump of 40 does not hold it)
    out = [self.frame(60.) for _ in range(self.HOLD_MAX - 1)]
    assert all(self.held(f, 0.) for f in out)
    out = [self.frame(60.) for _ in range(700)]
    angles = [0] + [f['angle'] for f in out]
    assert {f['lvl2'] for f in out} == {2} and out[0]['gain'] == CarControllerParams.ANGLE_GAIN_MIN
    reached = angles.index(600)
    assert all(b - a == 1 for a, b in zip(angles[:reached - 1], angles[1:reached], strict=False)), angles[:reached]  # 0.1 deg/frame
    assert angles[reached - 1] >= 590 and set(angles[reached:]) == {600}  # within 1 deg: the usual rate (1.1 deg) to the request
    out = [self.frame(60. - 40.) for _ in range(30)]  # past the cap, a jump of 40: steered to at the usual 1.1 deg a frame
    assert {f['lvl2'] for f in out} == {2} and all(10 <= a['angle'] - b['angle'] <= 11 for a, b in zip(out, out[1:], strict=False))

  def test_clock_only_while_allowed(self):
    # 5 s engaged below the gate with the request 70 deg off: the clock does not run, so the gate opening is a fresh start
    # (held until the cap, not capped at once). Likewise a frame disengaged ends the start and its clock.
    self.to_speed(12.5)
    for _ in range(500):
      assert self.frame(70., 12.5)['lvl2'] == 1
    lvl2 = [self.frame(70., 15.5)['lvl2'] for _ in range(400)]
    assert lvl2.index(2) >= self.HOLD_MAX - 5, lvl2.index(2)
    self.setUp()
    for _ in range(200):
      self.frame(70.)
    self.frame(70., enabled=False)
    lvl2 = [self.frame(70.)['lvl2'] for _ in range(400)]
    assert lvl2.index(2) == self.HOLD_MAX - 1, lvl2.index(2)

  def test_one_clock_per_start(self):
    # agree -> steer -> the request jumps -> held again, over and over: the 3 s clock runs from the start, not from each hold,
    # so from the 300th frame on it steers and is never held again while it stays allowed
    lvl2 = []
    while len(lvl2) < 600:
      lvl2 += [self.frame(r)['lvl2'] for r in [0.] * 25 + [40.] * 25]
    rises = [i for i in range(1, len(lvl2)) if lvl2[i] == 2 and lvl2[i - 1] == 1]
    assert rises == [19, 69, 119, 169, 219, 269, self.HOLD_MAX - 1] and set(lvl2[self.HOLD_MAX - 1:]) == {2}, (rises, lvl2)

  def test_deadline_first(self):
    # review r1 B1: the deadline is checked before agreement and the window, every frame. The wheel at 0: 60 deg asked for
    # 279 frames then 0 for 20 (it agrees on the 299th frame and a window opens), or 280 then 0 for 20 (the 300th frame
    # would agree and open a new window); then 60 again. Never held from the 300th frame on: it steers on, the command
    # moving toward 60 at 0.1 deg a frame
    for at_60, first in ((279, self.HOLD_MAX - 2), (280, self.HOLD_MAX - 1)):
      self.setUp()
      out = [self.frame(r) for r in [60.] * at_60 + [0.] * 20]
      out += [self.frame(60.) for _ in range(150)]
      lvl2 = [f['lvl2'] for f in out]
      assert lvl2.index(2) == first and set(lvl2[first:]) == {2}, (at_60, lvl2[first - 2:first + 10])
      assert all(self.held(f, 0.) for f in out[:first])
      angles = [f['angle'] for f in out[at_60 + 20 - 1:]]
      assert all(b - a == 1 for a, b in zip(angles, angles[1:], strict=False)), (at_60, angles)

  def test_late_window_outlives_the_deadline(self):
    # review r2: the late agreement's window goes on past the deadline frame itself. The wheel at 0: 60 deg asked for 279
    # frames then 0 for 21 (it agrees on the 299th frame, the 300th is the deadline still at 0), then 60 from the 301st:
    # the window is not over, so the command moves 0.1 deg a frame toward 60 with level 2 on, not at the usual rate
    out = [self.frame(r) for r in [60.] * 279 + [0.] * 21 + [60.] * 10]
    assert [f['lvl2'] for f in out[self.HOLD_MAX - 2:]] == [2] * 12 and out[self.HOLD_MAX - 1]['angle'] == 0
    angles = [f['angle'] for f in out[self.HOLD_MAX - 1:]]
    assert all(b - a == 1 for a, b in zip(angles, angles[1:], strict=False)), angles

  def assert_fresh_start(self, out, restored):
    """out from the frame steering is allowed again: held for HOLD_MAX - 1 frames at 60 deg off, started by the deadline"""
    lvl2 = [f['lvl2'] for f in out]
    assert lvl2.index(2) == self.HOLD_MAX - 1 and all(self.held(f, 0.) for f in out[:self.HOLD_MAX - 1]), \
      (restored, lvl2.index(2) if 2 in lvl2 else None)

  def test_brake_restarts_the_deadline(self):
    # review r1 B4: CarControl stays enabled with lateral active throughout. 200 frames held at 60 deg off, the brake for 10
    # frames (the panda exits), released, SET: the start begins again from the release, a full 300 frames to the deadline.
    # With openpilot long (no stock cruise state to toggle) the panda takes SET back, so only the brake ends the start.
    # The engaged SCC_CONTROL frames between the brake and SET are refused (openpilot itself disengages on the brake).
    loop = self.loop = Loop(alpha_long=True)
    loop.set_speed(20 * KPH)
    for _ in range(10):
      loop.step()
    loop.engage()
    loop.follow_angle = False
    self.wheel(0.)

    def frame():
      sends = loop.step(enabled=True, lat_active=True, angle=60.)
      assert all(allowed or addr == SCC_CONTROL for addr, _, _, allowed in sends), sends
      return lfa_alt_fields(only(sends, LFA_ALT)[2])
    assert all(self.held(frame(), 0.) for _ in range(200))
    loop.bench.values['TCS']['DriverBraking'] = 1
    assert all(self.held(frame(), 0.) for _ in range(10)) and not loop.lib.get_controls_allowed()
    loop.bench.values['TCS']['DriverBraking'] = 0
    out = []
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      out.append(frame())
    assert loop.lib.get_controls_allowed()
    out += [frame() for _ in range(self.HOLD_MAX)]
    self.assert_fresh_start(out, 'brake')

  def test_cruise_off_restarts_the_deadline(self):
    # review r1 B4: as above with the stock cruise going off for 10 frames, then SET and the stock cruise on again: the
    # start begins again from the frame the cruise is on
    for _ in range(200):
      assert self.held(self.frame(60.), 0.)
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    for _ in range(10):
      assert self.held(self.frame(60.), 0.)
    assert not self.loop.lib.get_controls_allowed()
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      self.loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      assert self.held(self.frame(60.), 0.)
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    out = [self.frame(60.) for _ in range(self.HOLD_MAX + 10)]
    assert self.loop.lib.get_controls_allowed()
    self.assert_fresh_start(out, 'cruise')

  def test_hard_floor_and_gate_while_held(self):
    # held, then slowing below the gate and the floor: level 1 throughout (nothing to release), and back above 15 km/h a
    # fresh start, held 0.2 s even with the request at the wheel
    for _ in range(50):
      assert self.held(self.frame(50.), 0.)
    for kph in np.linspace(20, 10, 150).tolist() + [10.] * 50:
      assert self.held(self.frame(50., kph), 0.)
    assert self.loop.cs.vEgo < self.loop.CP.minSteerSpeed
    out = []
    for kph in np.linspace(10, 16, 150).tolist() + [16.] * 100:
      f = self.frame(0., kph)
      out.append((self.loop.CI.CS.low_speed_gate, f))
    lvl2 = [f['lvl2'] for _, f in out]
    first, opened = lvl2.index(2), next(i for i, (gate, _) in enumerate(out) if not gate)
    assert set(lvl2[:first]) == {1} and first - opened == self.AGREE - 1, (first, opened)

  def test_capped_steering_through_the_gate(self):
    # steering on a capped start, slowing below the gate: the gate's release (ramp down, never level 2 at 12 km/h)
    for _ in range(self.HOLD_MAX + 100):
      self.frame(60.)
    out = []
    for kph in np.linspace(20, 11, 330).tolist():
      f = self.frame(60., kph)
      out.append((self.loop.cs.vEgo, self.loop.CI.CS.low_speed_gate, f))
    steering = [f for _, _, f in out if f['lvl2'] == 2]
    assert [f for _, _, f in out[:len(steering)]] == steering  # contiguous, then level 1 for good
    assert all(v > self.loop.CP.minSteerSpeed for v, _, _ in out[:len(steering)])
    gated = [f['gain'] for _, gate, f in out[:len(steering)] if gate]
    before = [f['gain'] for _, gate, f in out[:len(steering)] if not gate][-1]
    assert before == CarControllerParams.ANGLE_GAIN_MAX and gated[-1] == CarControllerParams.ANGLE_GAIN_MIN, gated
    assert all(0 < a - b <= 20 for a, b in zip([before] + gated, gated, strict=False)), gated

  def test_brake_while_held(self):
    # the brake while held: level 1 as before (the panda exits on it); nothing carries over
    for _ in range(100):
      self.frame(50.)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    assert self.held(self.frame(50.), 0.)
    assert not self.loop.lib.get_controls_allowed()

  def test_camera_while_held(self):
    # a held start sends the same frames as not steering: the camera reads only copies with its own request (1)
    start = len(self.loop.camera)
    for r in [70.] * 150 + [0.] * 10:
      assert self.held(self.frame(r), 0.)
    seen = self.loop.camera[start:]
    assert len(seen) == 160 and {kind for kind, _ in seen} == {'copy'} and {mdps_lv2(d) for _, d in seen} == {1}


class TestIoniq9MdpsCopy(unittest.TestCase):
  """The camera reads the MDPS from openpilot: the real frame, with MDPS_ADASAciActvSta_Lv2 its own LFA_ALT request.

  On 2026-12-17 the camera saw the real MDPS report angle control ACTIVE for openpilot's request while it requested none,
  and latched FCA / LCA / DAS faults 0.54 s later. The oniqpilot fork showed it its own request instead (no fault in 389
  segments)."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()

  def camera_lv2(self, value):
    self.loop.bench.cam_values['LFA_ALT']['ADAS_ActvACILvl2Sta'] = value

  def test_copy_every_frame(self):
    # one copy a frame, allowed: the latest real frame, its own counter, a valid checksum, the camera's own request
    copies = []
    for _ in range(300):
      sends = self.loop.step()
      real = self.loop.bench.CI.CS.mdps_dat
      _, bus, dat, allowed = only(sends, MDPS)
      assert (bus, len(dat), allowed) == (CAM, 24, True)
      assert dat[3:18] + bytes([dat[18] & 0xF0]) + dat[19:] == real[3:18] + bytes([real[18] & 0xF0]) + real[19:]
      assert int.from_bytes(dat[0:2], 'little') == hkg_can_fd_checksum(MDPS, None, bytearray(dat))
      assert mdps_lv2(dat) == 1
      copies.append(dat)
    assert all((b[2] - a[2]) % 256 == 1 for a, b in zip(copies, copies[1:], strict=False))
    assert {kind for kind, _ in self.loop.camera} == {'copy'}  # while copies flow, the real MDPS never interleaves at the camera

  def test_no_copy_when_the_mdps_frame_is_late(self):
    # a real MDPS frame late by a frame: there is no new frame to mirror, so no copy that frame (not a repeat of the stale
    # frame). The copy always carries the real frame's own counter, so when the MDPS resumes the camera picks up the real
    # counter sequence — the late frame shows as a dropped frame, exactly as it would on a real MDPS bus.
    def copy_and_real():
      dat = only(self.loop.step(), MDPS)[2]
      return dat[2], self.loop.bench.CI.CS.mdps_dat[2]
    seen = [copy_and_real() for _ in range(3)]
    frames = self.loop.bench.frames
    self.loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS]
    assert not [s for s in self.loop.step() if s[0] == MDPS]  # no new MDPS frame: nothing to mirror
    self.loop.bench.frames = frames
    seen += [copy_and_real() for _ in range(3)]
    assert all(c == r for c, r in seen)  # every copy carries the real MDPS counter
    cs = [c for c, _ in seen]
    assert all((b - a) % 256 >= 1 for a, b in zip(cs, cs[1:], strict=False)), cs  # strictly forward, never a repeat

  def test_camera_only_update_does_not_re_mirror(self):
    # review r6: idle with no camera request, so the panda forwards the real MDPS and the camera has counter N. The MDPS
    # stops for 100 ms, then the camera's first LFA_ALT arrives before the MDPS resumes: that update carries no new MDPS
    # frame, so openpilot must not copy the cached frame N (the camera would get N again with stale steering data). Only
    # the next real MDPS frame is mirrored.
    loop = Loop()
    loop.set_speed(10.)
    cam_values = loop.bench.cam_values.pop('LFA_ALT')
    for _ in range(20):
      assert not [s for s in loop.step() if s[0] == MDPS]
    kind, last = loop.camera[-1]
    assert kind == 'real'
    frames = loop.bench.frames
    loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS]
    for _ in range(10):
      assert not [s for s in loop.step() if s[0] == MDPS]   # the MDPS has stopped, no camera request yet
    loop.bench.cam_values['LFA_ALT'] = cam_values
    assert not [s for s in loop.step() if s[0] == MDPS]     # camera-only update: the cached MDPS frame is not new
    assert loop.camera[-1] == ('real', last)                  # the camera got nothing after N
    loop.bench.frames = frames
    _, bus, dat, allowed = only(loop.step(), MDPS)           # the MDPS resumes: its new frame is mirrored
    assert allowed and dat[2] == loop.bench.CI.CS.mdps_dat[2] != last[2]

  def test_second_apply_without_update_sends_no_copy(self):
    # review r7 #1: the controller runs again before a new real MDPS frame arrives (no CarState update between). The pending
    # frame was taken by the first apply, so the second sends no copy: the camera would see the same counter twice (the
    # panda allows up to 3 copies per real frame, so it would pass).
    assert only(self.loop.step(), MDPS)[3]       # the copy of the new real frame
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)
    assert not [a for a, _, _ in sends if a == MDPS]
    # nor does a fresh controller (restart) re-send the frame its predecessor already copied: the flag lives in CarState
    dbc_names = {bus: cp.dbc_name for bus, cp in self.loop.CI.can_parsers.items()}
    self.loop.CI.CC = self.loop.CI.CarController(dbc_names, self.loop.CP)
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)
    assert not [a for a, _, _ in sends if a == MDPS]

  def test_update_without_apply_keeps_the_copy_pending(self):
    # review r7 #2: card can skip apply (carControl not alive) on an update that brought real frame N; the panda blocks N
    # (copies were flowing). The next update may carry no MDPS. The copy of N must still be sent then, or the camera loses N.
    # Also across a controller restart in between: the pending frame lives in CarState, so a fresh controller sends it.
    for restart in (False, True):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      for _ in range(3):
        assert only(loop.step(), MDPS)[3]          # mirroring steadily
      loop.rx()                                    # update with real N, no apply; the panda blocks N from the camera
      n = loop.bench.CI.CS.mdps_dat
      assert loop.camera[-1][0] == 'copy'
      if restart:
        dbc_names = {bus: cp.dbc_name for bus, cp in loop.CI.can_parsers.items()}
        loop.CI.CC = loop.CI.CarController(dbc_names, loop.CP)
      frames = loop.bench.frames
      loop.bench.frames = lambda frames=frames: [f for f in frames() if f.address != MDPS]
      _, bus, dat, allowed = only(loop.step(), MDPS)  # a batch without MDPS: the pending copy of N goes out now
      loop.bench.frames = frames
      assert allowed and dat[2] == n[2], restart
      cs = [d[2] for _, d in loop.camera[-12:]]
      assert all((b - a) % 256 == 1 for a, b in zip(cs, cs[1:], strict=False)), (restart, cs)  # N reached the camera

  def test_camera_never_sees_openpilot_steering(self):
    # steering: the real MDPS reports ACTIVE (2), the camera requests nothing (1) and reads 1, from its first copy on
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(300):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    assert self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2
    seen = self.loop.camera[start:]
    assert {kind for kind, _ in seen} == {'copy'}
    assert {mdps_lv2(dat) for _, dat in seen} == {1}

  def test_camera_reads_its_own_request(self):
    # the camera's LFA on (2) while openpilot does not steer: it reads 2, as when the MDPS followed it
    self.camera_lv2(2)
    for _ in range(5):
      self.loop.step()
    assert self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 1
    assert mdps_lv2(self.loop.camera[-1][1]) == 2 and self.loop.camera[-1][0] == 'copy'

  def test_camera_gets_a_gap_when_openpilot_stops_mid_steer(self):
    # openpilot stalls mid-steer: the real MDPS is still ACTIVE (2) — the fault frame — so the panda keeps it from the camera,
    # a gap, never the ACTIVE frame. On the car the EPS then releases angle control and the MDPS falls back to 1, after which
    # the panda forwards it (test_real_mdps_returns_when_openpilot_stops); this bench holds the MDPS at its last value, so the
    # gap does not end here. The gap length in the car is bounded by that decay time, which is unmeasured (report section 8).
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    start = len(self.loop.camera)
    for _ in range(20):
      self.loop.rx()
    assert self.loop.camera[start:] == []  # no real frame reaches the camera while it is ACTIVE

  def test_real_mdps_returns_when_openpilot_stops(self):
    # openpilot stops and the EPS releases angle control (Lv2 back to 1): with the copies gone and the MDPS benign, the panda
    # forwards the real MDPS again — a bounded gap, not the permanent one a whole-mode block would give on a controller crash
    # (pandad, not the controller, sends the panda heartbeat, so a crash alone keeps the panda in angle mode).
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # the MDPS drops angle control once openpilot stops steering
    start = len(self.loop.camera)
    for _ in range(15):
      self.loop.rx()
    seen = self.loop.camera[start:]
    assert seen and {kind for kind, _ in seen} == {'real'}   # real frames return (no permanent gap)
    assert {mdps_lv2(dat) for _, dat in seen} == {1}         # only benign frames reach the camera, matching the request

  def test_stale_camera_request(self):
    # the camera's LFA_ALT stops while openpilot is not steering. openpilot keeps mirroring its last request; the panda accepts
    # the copies while that request is fresh (10 real MDPS frames), then refuses them, and as the MDPS is benign it forwards the
    # real one after the un-block delay. The camera gets copies, a bounded gap, then real frames — never stuck without 0xEA.
    for _ in range(5):
      assert only(self.loop.step(), MDPS)[3]
    start = len(self.loop.camera)
    del self.loop.bench.cam_values['LFA_ALT']
    allowed = []
    for _ in range(30):
      allowed += [s[3] for s in self.loop.step() if s[0] == MDPS]
    kinds = [kind for kind, _ in self.loop.camera[start:]]
    assert allowed == [True] * 9 + [False] * 21, allowed  # the panda alone decides when the request is stale
    assert 'copy' in kinds and 'real' in kinds        # copies while fresh, then the real MDPS after the gap
    assert max(i for i, k in enumerate(kinds) if k == 'copy') < kinds.index('real')  # all copies before any real
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)

  def test_no_copy_before_the_camera(self):
    # the camera's request unknown since start: no copy. openpilot is not steering and the real MDPS is benign, so the panda
    # forwards it after the un-block delay — the camera is never left without 0xEA.
    loop = Loop()
    del loop.bench.cam_values['LFA_ALT']
    for _ in range(20):
      assert not [s for s in loop.step() if s[0] == MDPS]   # no copy without a camera request
    assert loop.camera and {kind for kind, _ in loop.camera} == {'real'}   # the real MDPS reaches the camera
    assert all(mdps_lv2(dat) == 1 for _, dat in loop.camera)               # benign (matches the absent/default request)

  def test_brief_camera_dropout_keeps_copies(self):
    # review r4 #1: a dropout of the camera's LFA_ALT must not blank the camera while the panda would still accept a copy and is
    # blocking the real MDPS. openpilot mirrors every tick; the panda accepts the copies for its whole freshness window (9 real
    # MDPS frames after the last camera request) and refuses the rest, which never reach the camera.
    for dropout in range(8, 13):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      start = len(loop.camera)
      del loop.bench.cam_values['LFA_ALT']
      allowed = [only(loop.step(), MDPS)[3] for _ in range(dropout)]  # a copy every tick
      assert allowed == [i < 9 for i in range(dropout)], (dropout, allowed)
      assert [kind for kind, _ in loop.camera[start:]] == ['copy'] * min(dropout, 9), dropout  # no gap inside the window

  def test_copies_follow_the_panda_freshness_with_slow_mdps(self):
    # review r5 #1: the panda counts real MDPS frames, not time. With the camera's request gone and the MDPS 11.2 ms apart,
    # the ninth copy is 100.8 ms after the request yet still fresh for the panda, which is blocking the real MDPS: openpilot
    # must send it (a time-based controller gate dropped it, leaving the camera with neither frame).
    for _ in range(3):
      assert only(self.loop.step(), MDPS)[3]
    start = len(self.loop.camera)
    del self.loop.bench.cam_values['LFA_ALT']
    allowed = [only(self.loop.step(dt=11_200_000), MDPS)[3] for _ in range(9)]
    assert all(allowed), allowed
    assert [kind for kind, _ in self.loop.camera[start:]] == ['copy'] * 9

  def test_copies_when_the_camera_request_arrives_in_a_later_batch(self):
    # review r5 #1: the camera's LFA_ALT reaches openpilot in its own batch 1 ms after the MDPS, both before the controller
    # runs. The request is fresh for the panda, so every frame must still be mirrored (a timestamp-order gate dropped them all).
    start = len(self.loop.camera)
    allowed = [only(self.loop.step(cam_delay=1_000_000), MDPS)[3] for _ in range(20)]
    assert all(allowed), allowed
    assert [kind for kind, _ in self.loop.camera[start:]] == ['copy'] * 20

  def test_short_mdps_frame_is_not_mirrored(self):
    # the parser stores an MDPS payload shorter than the DBC length when its checksum and counter pass; the mirror must
    # not index past it (IndexError at byte 18) nor emit a malformed copy
    frames = self.loop.bench.frames

    def short_mdps():
      out = []
      for f in frames():
        if f.address == MDPS:
          dat = bytearray(f.dat[:16])  # 16 of 24 bytes
          dat[0:2] = hkg_can_fd_checksum(MDPS, None, dat).to_bytes(2, 'little')  # valid over the short frame
          f = CanData(MDPS, bytes(dat), f.src)
        out.append(f)
      return out

    self.loop.bench.frames = short_mdps
    self.loop.rx()
    self.loop.bench.frames = frames
    assert len(self.loop.bench.CI.CS.mdps_dat) == 16 and self.loop.bench.CI.CS.camera_lfa_alt_dat  # parser took it
    # apply directly on the short-frame state (step() would re-run rx() and overwrite it with a full frame)
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)  # must not raise
    assert not [addr for addr, _, _ in sends if addr == MDPS]

  def cam_counters(self, start=0):
    # the 0xEA counter stream the camera receives (copies and un-blocked real frames alike carry the real MDPS counter)
    return [dat[2] for _, dat in self.loop.camera[start:]]

  @staticmethod
  def never_backward(counters):
    # no backward step or alias in the camera's 0xEA counter. Continuity is best effort: a forward jump is a gap (frames the
    # camera did not get), and a single repeat can occur where copies resume after the panda forwarded the real frame.
    return all((b - a) % 256 < 128 for a, b in zip(counters, counters[1:], strict=False))

  @staticmethod
  def steps(counters):
    # the counter steps the camera sees that are not +1: [(index, step)]
    return [(i, (b - a) % 256) for i, (a, b) in enumerate(zip(counters, counters[1:], strict=False)) if (b - a) % 256 != 1]

  def test_counter_through_a_long_stall(self):
    # review r3 #1: a long stall (258 real frames, past the mod-256 wrap) must not alias the counter. openpilot stops steering
    # (the MDPS is benign), the panda forwards the real MDPS through the stall, and the camera sees the real counter — a clean
    # +1 per frame across the wrap, never a repeat. (In the old free-running model the stall length drove the step; 258 mod
    # 256 = 2 could land on step 0.)
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1
    start = len(self.loop.camera)
    for _ in range(258):
      self.loop.rx()
    seen = self.loop.camera[start:]
    assert {kind for kind, _ in seen} == {'real'} and len(seen) >= 250  # the stall reached the camera as real frames
    cs = self.cam_counters(start)
    assert all((b - a) % 256 == 1 for a, b in zip(cs, cs[1:], strict=False)), cs  # clean +1 across the 256 wrap, no alias

  def test_counter_across_a_stale_request_while_steering(self):
    # review r3 #2 / r5 #2: the camera's request goes stale while openpilot keeps steering. The real MDPS is ACTIVE, so the
    # panda neither forwards it (it would be the fault frame) nor accepts stale copies — the camera gets a gap, never an ACTIVE
    # real. When the request returns, copies resume on the real counter. The gap shows as one forward jump of +22 (21 frames
    # the camera did not get, 220 ms between its frames): the documented residual (report section 8), never a backward step.
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(50):
      assert only(self.loop.step(enabled=True, lat_active=True, angle=5.), MDPS)[3]
    cam_values = self.loop.bench.cam_values['LFA_ALT']
    del self.loop.bench.cam_values['LFA_ALT']           # the camera's request goes stale
    for _ in range(30):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    gap = len(self.loop.camera)
    self.loop.bench.cam_values['LFA_ALT'] = cam_values  # the request returns
    for _ in range(20):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    seen = self.loop.camera[start:]
    assert not [1 for kind, dat in seen if kind == 'real' and mdps_lv2(dat) == 2]  # the ACTIVE fault frame never reaches it
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)
    assert [step for _, step in self.steps(self.cam_counters(start))] == [22], self.steps(self.cam_counters(start))
    assert gap < len(self.loop.camera)  # copies resumed after the request returned

  def test_counter_across_controller_restart(self):
    # review r4 #2 / r5 #2: the controller is recreated while the panda stays in angle mode. The copy carries the real MDPS
    # counter (no seed), so a fresh controller continues the real sequence. Best effort, documented (report section 8): the
    # panda keeps the real MDPS blocked for 5 frames after the last copy, so the camera sees one forward jump of +6 (60 ms
    # between its frames), then one repeat where the fresh controller copies the frame the panda just forwarded. Never a
    # backward step.
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(10):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # the controller is about to crash; the MDPS releases control
    for _ in range(10):
      self.loop.rx()                       # the controller is gone: RX only; the panda forwards the benign real MDPS
    assert any(kind == 'real' for kind, _ in self.loop.camera[start:])  # the camera was fed during the controller gap
    dbc_names = {bus: cp.dbc_name for bus, cp in self.loop.CI.can_parsers.items()}
    self.loop.CI.CC = self.loop.CI.CarController(dbc_names, self.loop.CP)  # a fresh controller, no counter state
    self.loop.step()                       # resume: the fresh controller mirrors the current real frame
    assert self.loop.camera[-1][0] == 'copy'                            # mirroring resumed
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)
    assert [step for _, step in self.steps(self.cam_counters(start))] == [6, 0], self.steps(self.cam_counters(start))

  def test_recovery_duplicate_is_bounded_and_safe(self):
    # when copies resume after an un-block, the panda forwards the real frame that tick and openpilot also copies it, both on
    # the real counter: the camera sees that one counter twice. It is a single repeat at the recovery edge (never backward,
    # never sustained), and neither frame shows ACTIVE (2) against a camera request of 1 (documented; report section 8).
    for request in (1, 2):
      loop = Loop()
      loop.set_speed(10.)
      loop.engage()
      for _ in range(10):
        loop.step(enabled=True, lat_active=True, angle=5.)
      loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1   # openpilot stopped steering: the MDPS is benign
      loop.bench.cam_values['LFA_ALT']['ADAS_ActvACILvl2Sta'] = request
      start = len(loop.camera)
      for _ in range(10):
        loop.rx()                          # un-block: the camera gets benign real frames
      assert {kind for kind, _ in loop.camera[start:]} == {'real'}
      for _ in range(5):
        loop.step()                        # resume mirroring (not steering: the MDPS stays benign)
      counters = [dat[2] for _, dat in loop.camera[start:]]
      repeats = [i for i in range(1, len(counters)) if counters[i] == counters[i - 1]]
      assert len(repeats) == 1, (request, counters)          # exactly one repeat, at the recovery edge
      assert all((b - a) % 256 < 128 for a, b in zip(counters, counters[1:], strict=False)), (request, counters)
      if request == 1:  # a request of 1 (the fault condition) must never see an ACTIVE frame
        assert all(mdps_lv2(dat) != 2 for _, dat in loop.camera[start:]), [(k, mdps_lv2(d)) for k, d in loop.camera[start:]]

  def test_recovery_with_the_controller_a_frame_late(self):
    # review r5 #3 tradeoff: openpilot's frames reach the panda one real MDPS frame late, steadily. After the real MDPS was
    # forwarded (no camera request at start), the first late copy is of a frame older than the one just forwarded. The panda
    # accepts it (a recent real frame), so mirroring resumes at once while idle; the camera sees one backward step, once.
    # (Refusing such copies would refuse every late copy, and the camera would read the real MDPS until openpilot steers.)
    # Steering afterwards never shows the camera an ACTIVE real frame.
    held = []

    def late_step(**kw):
      self.loop.rx()
      for addr, dat, bus in held:
        ok = bool(self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        if addr == LFA_ALT and ok:
          self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = lfa_alt_fields(dat)['lvl2']
        if (addr, bus) == (MDPS, CAM) and ok:
          self.loop.camera.append(('copy', bytes(dat)))
      CC = structs.CarControl()
      CC.enabled = CC.latActive = kw.get('steer', False)
      CC.actuators.steeringAngleDeg = 5. if kw.get('steer') else 0.
      held[:] = self.loop.CI.apply(CC.as_reader(), self.loop.bench.t)[1]

    loop = self.loop = Loop()
    loop.set_speed(10.)
    cam_values = loop.bench.cam_values.pop('LFA_ALT')
    for _ in range(20):
      late_step()
    assert loop.camera[-1][0] == 'real'      # forwarded: no camera request to mirror
    start = len(loop.camera)
    loop.bench.cam_values['LFA_ALT'] = cam_values
    for _ in range(30):
      late_step()
    seen = loop.camera[start:]
    assert [kind for kind, _ in seen[-25:]] == ['copy'] * 25, [kind for kind, _ in seen]  # mirroring resumed while idle
    assert [step for _, step in self.steps(self.cam_counters(start)) if step >= 128] == [255]  # one step back, once
    loop.engage()
    for _ in range(50):
      late_step(steer=True)
    assert loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2
    assert not [1 for kind, dat in loop.camera if kind == 'real' and mdps_lv2(dat) == 2]

  def test_steering_without_a_camera_request_never_leaks_active(self):
    # the op_lfa gate in isolation (review r4): openpilot steers while the camera sends no request to mirror, so no copy
    # flows and rx_since_copy is long past the un-block cap (the camera is being fed real frames). The MDPS then goes 1 -> 2;
    # at the transition frame the last stored real Lv2 is still 1, so only openpilot's own steer request (op_lfa_active) keeps
    # the panda from forwarding that first ACTIVE frame. (Removing the op_lfa term lets exactly that frame leak.)
    loop = Loop()
    loop.set_speed(10.)
    del loop.bench.cam_values['LFA_ALT']
    for _ in range(20):
      loop.step()
    assert loop.camera and loop.camera[-1][0] == 'real'  # un-blocked: no camera request to mirror, the MDPS is benign
    loop.engage()
    for _ in range(50):
      loop.step(enabled=True, lat_active=True, angle=5.)
    assert loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2  # openpilot's steering drove the real MDPS ACTIVE
    assert not [1 for kind, dat in loop.camera if kind == 'real' and mdps_lv2(dat) == 2]  # the ACTIVE frame never leaked


class TestIoniq9CameraFaultReplay(unittest.TestCase):
  """The 08:59 fault (2026-12-17, segment 11, 57.9-58.9 s): the real MDPS and camera LFA_ALT frames through the panda, with
  openpilot's copy after each real MDPS frame. The camera's own request was 1 throughout; openpilot engaged at 0.26 s."""

  @classmethod
  def setUpClass(cls):
    with open(os.path.join(os.path.dirname(__file__), 'data', 'ioniq9_camera_fault_20261217.json')) as f:
      cls.frames = [(t, addr, src, bytes.fromhex(dat)) for t, addr, src, dat in json.load(f)['frames']]

  def replay(self, copies: bool):
    # openpilot's own logged frames (src 128) are skipped: the logged frames hold only 0xEA and the two 0xCB streams, no wheel
    # speeds, so the panda refuses the logged steer commands (its speed filter never fills). The real MDPS already reacts to
    # them. The op_lfa gate is therefore exercised with full context in the controller and safety suites, not here; this
    # replay drives the real-frame history and the Lv2 gate on the actual fault data.
    lib = libsafety_py.libsafety
    param = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    assert lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, int(param)) == 0
    lib.init_tests()
    camera_dat, seen, refused = None, [], 0
    for t, addr, src, dat in self.frames:
      lib.set_timer(t)
      if src == 128:
        continue
      if (addr, src) == (MDPS, E) and lib.safety_fwd_hook(E, MDPS) == CAM:
        seen.append((t, 'real', mdps_lv2(dat), camera_dat[3] >> 4 if camera_dat else None))
      lib.safety_rx_hook(libsafety_py.make_CANPacket(addr, src, dat))
      if src == CAM:
        camera_dat = dat
      elif copies and camera_dat is not None:
        addr_c, copy, bus = create_mdps_copy(CanBus(None, {0: {}, 1: {}, 2: {}}), dat, camera_dat[3] >> 4)
        if lib.safety_tx_hook(libsafety_py.make_CANPacket(addr_c, bus, copy)):
          seen.append((t, 'copy', mdps_lv2(copy), camera_dat[3] >> 4))
        else:
          refused += 1
    return seen, refused

  def test_fixture(self):
    real = [(t, mdps_lv2(d)) for t, a, s, d in self.frames if (a, s) == (MDPS, E)]
    camera = {d[3] >> 4 for t, a, s, d in self.frames if (a, s) == (LFA_ALT, CAM)}
    assert camera == {1}
    assert real[0][1] == 1 and real[-1][1] == 2 and len(real) > 90
    # the op_lfa gate's premise on car data: openpilot requests the steer (its 0xCB lvl2==2) before the real MDPS reports
    # ACTIVE, so on the car the panda has the request in hand and blocks the 1->2 transition frame. Record the lead in frames.
    order = [(a, s, mdps_lv2(d) if a == MDPS else d[3] >> 4) for t, a, s, d in self.frames]
    first_op_active = next(i for i, (a, s, v) in enumerate(order) if (a, s) == (LFA_ALT, 128) and v == 2)
    first_mdps_active = next(i for i, (a, s, v) in enumerate(order) if (a, s) == (MDPS, E) and v == 2)
    assert first_op_active < first_mdps_active, (first_op_active, first_mdps_active)

  def test_without_copies_forwards_only_the_lv2_transition(self):
    # with no copies and no steer context in the logged frames (so op_lfa cannot be set), the panda's Lv2 gate alone keeps every
    # sustained-ACTIVE frame from the camera: of the real frames it forwards, exactly one is ACTIVE — the 1->2 transition,
    # where the stored real Lv2 still lags at 1 (the leak the op_lfa gate closes on the car; see test_fixture). This replay
    # does NOT prove the leak closed — it pins the Lv2 gate in isolation; op_lfa is proven in the closed-loop suites.
    seen, _ = self.replay(copies=False)
    reals = [x for x in seen if x[1] == 'real']
    active = [x for x in reals if x[2] == 2]
    assert len(active) == 1                       # only the transition frame, never the sustained ACTIVE run
    assert active[0] is reals[-1]                 # and it is the last real frame forwarded (the 1->2 edge)

  def test_with_copies_the_camera_sees_its_own_request(self):
    # the deployed fix on the real fault data: openpilot mirrors every real MDPS frame, so the camera sees only copies carrying
    # its own request (1) — never an ACTIVE frame, and no copy the panda refuses
    seen, refused = self.replay(copies=True)
    assert refused == 0
    copies = [x for x in seen if x[1] == 'copy']
    assert copies and all(lv2 == own for _, _, lv2, own in copies)   # every copy shows the camera's own request
    assert not [x for x in seen if x[1] == 'real']                   # the real MDPS never reaches the camera while mirroring


class TestIoniq9AngleSteeringRefused(unittest.TestCase):
  """The harness can see a bad controller: each of these is refused by the panda."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()

  def refused_lfa_alt(self, **kw):
    return not only(self.loop.step(**kw), LFA_ALT)[3]

  def test_steering_without_panda_controls(self):
    # the stock cruise is on but no driver button came first (openpilot restarted with it on): the panda allows nothing.
    # openpilot does not engage then (selfdrived sees no rising edge); if it did, every steering frame would be refused.
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert not self.loop.lib.get_controls_allowed()
    for _ in range(CarControllerParams.START_AGREE_FRAMES - 1):  # held by the start check: not steering, allowed
      assert not self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)
    assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)

  def test_unlimited_command(self):
    self.loop.engage()
    self.loop.start_steering()
    original = CarControllerParams.ANGLE_LIMITS
    try:
      CarControllerParams.ANGLE_LIMITS = type(original)(1000., MAX_LATERAL_ACCEL=100., MAX_LATERAL_JERK=1000.)
      assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=90.)
    finally:
      CarControllerParams.ANGLE_LIMITS = original

  def test_gain_above_the_ceiling(self):
    self.loop.engage()
    self.loop.start_steering(window=False)
    original = CarControllerParams.ANGLE_GAIN_MAX, CarControllerParams.ANGLE_GAIN_MIN
    try:
      CarControllerParams.ANGLE_GAIN_MAX = CarControllerParams.ANGLE_GAIN_MIN = 251
      assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)
    finally:
      CarControllerParams.ANGLE_GAIN_MAX, CarControllerParams.ANGLE_GAIN_MIN = original

  def test_inactive_away_from_measured(self):
    # not steering, the frame carries the measured angle; one that kept the last command is refused
    self.loop.engage()
    for _ in range(20):
      self.loop.step(enabled=True, lat_active=True, angle=12.5)
    self.loop.bench.values["MDPS"]["MDPS_EstStrAnglVal"] = 30
    for _ in range(7):  # the panda keeps the last 6 measurements
      sends = self.loop.step(enabled=True)
    assert only(sends, LFA_ALT)[3] and lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == 300
    dat = bytearray(only(sends, LFA_ALT)[2])
    dat[4:6] = (int.from_bytes(dat[4:6], 'little') & ~0x3FFF | 125).to_bytes(2, 'little')
    assert not self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(LFA_ALT, E, bytes(dat)))


class TestIoniq9AngleVehicleModel(unittest.TestCase):
  def test_safety_cp_is_the_panda_model(self):
    # the controller limits with the same vehicle model as the panda (test_integration_contract pins the C constants)
    CP = get_safety_CP()
    assert math.isclose(CP.wheelbase, 3.13, rel_tol=1e-6) and math.isclose(CP.steerRatio, 16.02, rel_tol=1e-6)
    assert np.isclose(CP.centerToFront, 0.4 * CP.wheelbase)


class TestOtherCameraSccCarsKeepTheAebOffFrame(unittest.TestCase):
  """Only the angle (Ioniq 9) mode forwards the camera's ADRV_0x160: other CAN-FD camera-SCC cars keep upstream's frame."""

  def test_aeb_off_frame_sent_and_allowed(self):
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    fingerprint = {b: {} for b in range(8)}
    fingerprint[0], fingerprint[2] = {0x1cf: 8, 0x130: 32}, {0x1a0: 32}
    CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], True, False, False)
    assert CP.openpilotLongitudinalControl and CP.flags & HyundaiFlags.CANFD_CAMERA_SCC and not CP.flags & HyundaiFlags.ANGLE_CONTROL
    lib = libsafety_py.libsafety
    assert lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, CP.safetyConfigs[-1].safetyParam) == 0
    _, sends = CarInterface(CP).apply(structs.CarControl().as_reader(), 0)
    fca = [s for s in sends if s[0] == ADRV_0x160]
    assert len(fca) == 1 and lib.safety_tx_hook(libsafety_py.make_CANPacket(fca[0][0], fca[0][2], fca[0][1]))
    assert lib.safety_fwd_hook(2, ADRV_0x160) == -1


if __name__ == "__main__":
  unittest.main()
