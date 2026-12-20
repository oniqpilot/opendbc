from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.hyundaicanfd import CLUSTER_CARS_ADDR, create_cluster_cars, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

ADDRESS = CLUSTER_CARS_ADDR
MODE = CarParams.SafetyModel.hyundaiCanfd
ANGLE = HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
FEATURE = HyundaiSafetyFlags.CANFD_CLUSTER_CARS
BUS = SimpleNamespace(ECAN=0)


def with_crc(dat):
  dat = bytearray(dat)
  dat[:2] = hkg_can_fd_checksum(ADDRESS, None, dat).to_bytes(2, "little")
  return bytes(dat)


def camera_frame(counter=7):
  dat = bytearray(32)
  dat[2] = counter
  dat[8] = 2
  dat[14] = 1                 # LF box at zero distance
  dat[18] = 3                 # RF hidden with distance
  dat[20:22] = bytes([6, 25])  # LR distance and unrelated low bits
  dat[25] = 0xE1              # RR distance and unrelated high bits
  dat[27:32] = b"\xde\xbe\xef\x80\x77"  # fault bits, including FCA
  return with_crc(dat)


def host_copy(cam):
  return create_cluster_cars(BUS, cam).dat


def packet(dat, bus):
  return libsafety_py.make_CANPacket(ADDRESS, bus, dat)


def camera_rx(safety, dat, bus=2):
  rx = packet(dat, bus)
  out = libsafety_py.ffi.new("CANPacket_t *")
  destination = safety.safety_fwd_hook(bus, ADDRESS)
  assert safety.safety_rx_hook(rx)
  replaced = safety.safety_rx_tx_hook(rx, out)
  if replaced:
    assert out.bus == destination == 0
    return bytes(out.data[0:32]), True
  return dat, False


@pytest.fixture
def safety():
  libsafety = libsafety_py.libsafety
  assert libsafety.set_safety_hooks(MODE, ANGLE | FEATURE) == 0
  libsafety.set_timer(10)
  return libsafety


def test_glyphs_and_safety_fallback(safety):
  cam = camera_frame()
  copy = host_copy(cam)
  expected = bytearray(cam)
  expected[8], expected[14], expected[17], expected[20], expected[24] = 4, 3, 3, 30, 3
  assert copy == with_crc(expected)

  assert not safety.safety_tx_hook(packet(copy, 0))
  assert camera_rx(safety, cam) == (cam, False)
  assert safety.safety_tx_hook(packet(copy, 0))
  assert safety.safety_tx_held(packet(copy, 0))
  assert not safety.safety_tx_hook(packet(copy, 0))  # at most one authorization per camera frame

  latest = bytearray(camera_frame(8))
  latest[8] = 1
  latest[14] = 0  # the car in LF disappeared
  latest[27] ^= 1  # new FCA fault
  latest = with_crc(latest)
  safety.set_timer(150_009)
  assert camera_rx(safety, latest) == (host_copy(latest), True)
  safety.set_timer(150_010)
  assert camera_rx(safety, latest) == (latest, False)


@pytest.mark.parametrize("param", [ANGLE, FEATURE, FEATURE | HyundaiSafetyFlags.CAMERA_SCC])
def test_requires_feature_and_angle_mode(safety, param):
  assert safety.set_safety_hooks(MODE, param) == 0
  cam = camera_frame()
  assert camera_rx(safety, cam) == (cam, False)
  assert not safety.safety_tx_hook(packet(host_copy(cam), 0))


def test_rejects_wrong_bus_length_crc_counter_and_changed_fault(safety):
  cam = camera_frame()
  copy = host_copy(cam)
  assert camera_rx(safety, cam) == (cam, False)
  for bus in (1, 2):
    assert not safety.safety_tx_hook(packet(copy, bus))
  assert not safety.safety_tx_hook(packet(copy[:24], 0))
  changed = bytearray(copy)
  for index in (0, 2, 8, 27, 31):
    changed[:] = copy
    changed[index] ^= 1
    candidate = bytes(changed) if index == 0 else with_crc(changed)
    assert not safety.safety_tx_hook(packet(candidate, 0))
  extended = packet(copy, 0)
  extended.extended = 1
  assert not safety.safety_tx_hook(extended)
  safety.set_timer(100_010)
  assert not safety.safety_tx_hook(packet(copy, 0))


def test_camera_error_and_mode_reset_restore_passthrough(safety):
  cam = camera_frame()
  assert camera_rx(safety, cam) == (cam, False)
  assert safety.safety_tx_hook(packet(host_copy(cam), 0))
  bad = cam[:-1] + bytes([cam[-1] ^ 1])
  assert camera_rx(safety, bad) == (bad, False)
  assert camera_rx(safety, cam) == (cam, False)
  assert safety.safety_tx_hook(packet(host_copy(cam), 0))
  assert camera_rx(safety, cam) == (host_copy(cam), True)
  assert safety.set_safety_hooks(MODE, ANGLE | FEATURE) == 0
  assert camera_rx(safety, cam) == (cam, False)
