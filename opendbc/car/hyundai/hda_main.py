"""When openpilot asks the panda to press the camera's MAIN on, so that the stock HDA comes on beside it (Ioniq 9, openpilot longitudinal).

The camera's HDA needs its MAIN. The driver engages openpilot with SET / RES while that MAIN is off (standstill_engage.py), openpilot asks a
second later, and the panda puts one press into the car's own button frames on their way to the camera (hyundai_canfd.h,
HYUNDAI_CANFD_HDA_MAIN). Turning it off again, and the LFA that came with it, is the panda's own doing: openpilot has no say in it and may
be gone. Here is only seen whether it came to pass.

Never more than one ask at a time and three in an engagement. Once the camera's MAIN has been on in an engagement there is no further one in
it: when the camera ends its HDA because it felt no hands, that stays so. The panda has the same limits."""
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import CarState

ADDRESS = 0x1CF
REQUEST = bytes.fromhex("5c00082000000000")  # the car's own frame with MAIN, which the panda keeps to itself

LFAHDA_LEN = 16

ENGAGED_FRAMES = 100  # 100 Hz
BETWEEN_FRAMES = 500
MAX_ASKS = 3
MIN_SPEED = 15 * CV.KPH_TO_MS
QUIET_FRAMES = 50     # since the driver's last button: the panda waits 0.3 s
STUCK_FRAMES = 300    # the camera's MAIN on without openpilot: the panda's three presses take about 1.3 s, and then about 2 s for its LFA
MAIN_SILENT_FRAMES = 10  # the camera's 0x1A0 comes every 20 ms. After this long the panda takes its MAIN for unknown too
LFA_SILENT_FRAMES = 20  # the camera's 0x1E0 comes every 50 ms. After this long the panda takes its LFA for unknown too
LFA_LEAD_FRAMES = 10  # the camera's LFA coming on this soon before its MAIN came on with it, as in the panda


class HdaMain:
  def __init__(self):
    self.enabled = False  # card, with the panda's opt-in
    self.road = False     # card: on a road where it is wanted
    self.asks = 0         # in this engagement
    self.was_on = False   # the camera's MAIN, in this engagement
    self._engaged = 0     # frames
    self._since_ask = BETWEEN_FRAMES
    self._quiet = 0
    self._alone = 0       # frames with MAIN seen on, without openpilot
    self._main_waits = False  # the panda is to turn MAIN off now
    self._main_ts = 0     # the camera's last 0x1A0
    self._main_silent = 0  # frames since
    self._lfa_with_main = False  # the camera's LFA came on with its MAIN, and the driver has not pressed LFA since
    self._lfa_waits = False  # the panda is to turn that LFA off now
    self._lfa_on = LFA_LEAD_FRAMES + 1  # frames; on from the start is not with MAIN
    self._lfa_alone = 0   # frames with LFA seen on, without openpilot and MAIN
    self._lfa_ts = 0      # the camera's last 0x1E0
    self._lfa_silent = 0  # frames since
    self._main = False

  @property
  def stuck(self) -> bool:
    """The camera's MAIN stays on without openpilot: the panda could not turn it off."""
    return self._alone >= STUCK_FRAMES

  @property
  def main_unknown(self) -> bool:
    """The camera's MAIN was on without openpilot, and the camera no longer says whether it still is."""
    return self._main_waits and self._main_silent > MAIN_SILENT_FRAMES

  @property
  def lfa_stuck(self) -> bool:
    """The camera's MAIN went off without openpilot, but the LFA that came with it stays on."""
    return self._lfa_alone >= STUCK_FRAMES

  @property
  def lfa_unknown(self) -> bool:
    """The same, but the camera no longer says whether that LFA is on."""
    return self._lfa_waits and self._lfa_silent > LFA_SILENT_FRAMES

  def _follow_main(self, CC, CS) -> None:
    self._main_silent = 0 if CS.camera_main_ts != self._main_ts else self._main_silent + 1
    self._main_ts = CS.camera_main_ts
    self._main_waits = CS.camera_main and not CC.enabled
    self._alone = self._alone + 1 if self._main_waits and self._main_silent <= MAIN_SILENT_FRAMES else 0

  def _follow_lfa(self, CC, CS) -> None:
    dat = CS.lfahda_dat
    lfa = len(dat) == LFAHDA_LEN and (dat[5] >> 7 | (dat[6] & 1) << 1) != 0  # LFA_ICON
    self._lfa_silent = 0 if CS.lfahda_ts != self._lfa_ts else self._lfa_silent + 1
    self._lfa_ts = CS.lfahda_ts
    seen = self._lfa_silent <= LFA_SILENT_FRAMES
    self._lfa_on = self._lfa_on + 1 if lfa else 0
    if CS.lda_button:
      self._lfa_with_main = False
    elif CS.camera_main and not self._main and self._lfa_on <= LFA_LEAD_FRAMES:
      self._lfa_with_main = True
    self._main = CS.camera_main

    alone = not (CC.enabled or CS.camera_main)
    if alone and seen and not lfa:
      self._lfa_with_main = False  # it went off
    self._lfa_waits = alone and self._lfa_with_main
    self._lfa_alone = self._lfa_alone + 1 if self._lfa_waits and seen else 0

  def update(self, CC, CS, can) -> list[CanData]:
    """Once per frame, before the frame is sent"""
    if not self.enabled:
      return []
    self._follow_main(CC, CS)
    self._follow_lfa(CC, CS)
    main = CS.camera_main
    pressed = CS.cruise_buttons[-1] != Buttons.NONE or CS.main_buttons[-1] or CS.lda_button
    self._quiet = 0 if pressed else self._quiet + 1
    self._since_ask += 1
    if not CC.enabled:
      self._engaged, self.asks, self.was_on, self._since_ask = 0, 0, False, BETWEEN_FRAMES
      return []
    self._engaged += 1
    self.was_on = self.was_on or main

    out = CS.out
    ready = self.road and out.canValid and out.gearShifter == CarState.GearShifter.drive and out.vEgoRaw >= MIN_SPEED and \
      not (out.brakePressed or out.gasPressed or out.steerFaultTemporary or out.steerFaultPermanent)
    if self.was_on or not ready or self._engaged < ENGAGED_FRAMES or self._quiet < QUIET_FRAMES or \
       self.asks >= MAX_ASKS or self._since_ask < BETWEEN_FRAMES:
      return []
    self.asks += 1
    self._since_ask = 0
    return [CanData(ADDRESS, REQUEST, can.ECAN)]
