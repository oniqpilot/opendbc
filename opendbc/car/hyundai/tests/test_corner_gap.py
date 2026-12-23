from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.hyundaicanfd import create_ccnc_copy, create_corner_radar_activation, hkg_can_fd_checksum

CAN = SimpleNamespace(CAM=2, ECAN=0)


def test_historical_activation_sequence():
  sends = [(frame, msg) for frame in range(1000)
           for msg in create_corner_radar_activation(CAN, frame, bytes(16), True)]
  assert [frame for frame, _ in sends] == [10, 20, 30, 40, 50, 60, 510, 520, 530, 540, 550, 560]
  assert [msg.dat for _, msg in sends] == ([bytes.fromhex('00 00 80 8a 32 30 01 00')] * 3 + [b'\xff' * 8] * 3) * 2
  assert all(msg.address == 0x4B9 and msg.src == 2 for _, msg in sends)


@pytest.mark.parametrize('state', [1, 2, 3])
def test_activation_hda_gate(state):
  dat = bytearray(16)
  dat[3] = state << 6
  assert not create_corner_radar_activation(CAN, 10, bytes(dat), True)


@pytest.mark.parametrize('dat,fresh', [(bytes(16), False), (b'', True), (bytes(15), True), (bytes(17), True)])
def test_activation_missing_or_stale(dat, fresh):
  assert not create_corner_radar_activation(CAN, 10, dat, fresh)


@pytest.mark.parametrize('bars', [1, 2, 3])
@pytest.mark.parametrize('engaged,main_on', [(False, True), (True, True)])
def test_gap_byte_and_checksum(bars, engaged, main_on):
  dat = bytes(range(32))
  baseline = create_ccnc_copy(CAN, dat, engaged, main_on, None, False)
  result = create_ccnc_copy(CAN, dat, engaged, main_on, None, False, gap_bars=bars)
  assert result.dat[24] == (bars << 4) | 3
  assert all(a == b for i, (a, b) in enumerate(zip(baseline.dat, result.dat, strict=True)) if i not in (0, 1, 24))
  assert int.from_bytes(result.dat[:2], 'little') == hkg_can_fd_checksum(0x161, None, bytearray(result.dat))


@pytest.mark.parametrize('bars', [None, 0, 4, 15, -1])
@pytest.mark.parametrize('scc_display', [False, True])
def test_invalid_gap_preserves_camera(bars, scc_display):
  dat = bytes(range(32))
  assert create_ccnc_copy(CAN, dat, False, True, None, False, scc_display=scc_display, gap_bars=bars).dat[24] == dat[24]


def test_stock_long_keeps_gap():
  dat = bytes(range(32))
  assert create_ccnc_copy(CAN, dat, False, True, None, False, scc_display=False, gap_bars=3).dat[24] == dat[24]


@pytest.mark.parametrize('bars', [1, 2, 3])
@pytest.mark.parametrize('camera_gap', [0, 0x40, 0x5A])
def test_main_off_is_the_camera_frame(bars, camera_gap):
  # 1.0.23 wrote the gap whatever MAIN was: a mark on the cluster before the driver turned the cruise on (2026-12-23)
  dat = bytearray(range(32))
  dat[24], dat[28] = camera_gap, dat[28] & 0xF8
  dat[:2] = hkg_can_fd_checksum(0x161, None, dat).to_bytes(2, 'little')
  assert create_ccnc_copy(CAN, bytes(dat), False, False, 60, False, gap_bars=bars).dat == bytes(dat)


def test_main_off_on_the_panda():
  # MAIN off, on, off through the controller and the real safety: no copy refused; MAIN off gives the camera's whole frame
  from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop
  loop = Loop(alpha_long=True)
  loop.cluster_values = {"DISTANCE": 0, "DISTANCE_SPACING": 0, "DISTANCE_CAR": 0, "ALERTS_3": 12, "FCA_ICON": 1}
  scc = loop.bench.cam_values['SCC_CONTROL']
  copies, mains = [], []
  for frame in range(330):
    scc.update(MainMode_ACC=int(110 <= frame < 220), ACCMode=0)
    sent, cams = len(loop.cluster), len(loop.cam_cluster)
    loop.step(gap_bars=3)
    new = [dat for kind, dat in loop.cluster[sent:] if kind == 'copy']
    assert len(new) == len(loop.cam_cluster) - cams  # one copy per camera frame, the frames at the switch too
    for dat, cam in zip(new, loop.cam_cluster[cams:], strict=True):
      main = loop.cs.cruiseState.available
      copies.append(dat)
      mains.append(main)
      assert dat[24] == (0x33 if main else 0), frame
      assert main or dat == cam, frame
  assert len(copies) == 66 and [m for i, m in enumerate(mains) if i == 0 or m != mains[i - 1]] == [False, True, False]
  assert not loop.refused


@pytest.mark.parametrize('param', [0x040d, 0x640d, 0x8c0d, 0xec0d])
def test_controller_to_panda(param):
  from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop
  loop = Loop(alpha_long=True)
  cfg = loop.CP.safetyConfigs[-1]
  cfg.safetyParam = param
  assert loop.lib.set_safety_hooks(cfg.safetyModel.raw, param) == 0
  loop.cluster_values = {"DISTANCE": 4, "DISTANCE_SPACING": 3}
  burst, gaps = [], []
  for frame in range(65):
    if frame == 11:
      loop.bench.cam_values['LFAHDA_CLUSTER'] = {}
    if frame == 30:
      loop.bench.cam_values['LFAHDA_CLUSTER']['HDA_ICON'] = 1
    if frame == 31:
      loop.bench.cam_values['LFAHDA_CLUSTER']['HDA_ICON'] = 0
    if frame == 39:
      del loop.bench.cam_values['LFAHDA_CLUSTER']
    for addr, bus, data, allowed in loop.step(gap_bars=1 + frame // 25):
      if addr == 0x4B9:
        assert bus == 2 and allowed
        burst.append(frame)
      if addr == 0x161:
        assert bus == 0 and allowed
        assert data[24] == ((1 + frame // 25) << 4) | 3
        gaps.append(data[24])
  assert set(gaps) == {0x13, 0x23, 0x33}
  assert burst == ([20, 40, 50] if param in (0x8c0d, 0xec0d) else [])
