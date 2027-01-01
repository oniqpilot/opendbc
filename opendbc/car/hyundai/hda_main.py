"""When openpilot asks the panda to press the camera's MAIN on, so that the stock HDA comes on beside it (Ioniq 9, openpilot longitudinal).

The camera's HDA needs its MAIN. The driver engages openpilot with SET / RES while that MAIN is off (standstill_engage.py), openpilot asks a
second later, and the panda puts one press into the car's own button frames on their way to the camera (hyundai_canfd.h,
HYUNDAI_CANFD_HDA_MAIN). Turning it off again is the panda's own doing: openpilot has no say in it and may be gone.

Never more than one ask at a time and three in an engagement. Once the camera's MAIN has been on in an engagement there is no further one in
it: when the camera ends its HDA because it felt no hands, that stays so. The panda has the same limits."""
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import CarState

ADDRESS = 0x1CF
REQUEST = bytes.fromhex("5c00082000000000")  # the car's own frame with MAIN, which the panda keeps to itself

ENGAGED_FRAMES = 100  # 100 Hz
BETWEEN_FRAMES = 500
MAX_ASKS = 3
MIN_SPEED = 15 * CV.KPH_TO_MS
QUIET_FRAMES = 50     # since the driver's last button: the panda waits 0.3 s
STUCK_FRAMES = 300    # the camera's MAIN on without openpilot: the panda's three presses take about 1.3 s


class HdaMain:
  def __init__(self):
    self.enabled = False  # card, with the panda's opt-in
    self.road = False     # card: on a road where it is wanted
    self.asks = 0         # in this engagement
    self.was_on = False   # the camera's MAIN, in this engagement
    self._engaged = 0     # frames
    self._since_ask = BETWEEN_FRAMES
    self._quiet = 0
    self._alone = 0

  @property
  def stuck(self) -> bool:
    """The camera's MAIN stays on without openpilot: the panda could not turn it off."""
    return self._alone >= STUCK_FRAMES

  def update(self, CC, CS, can) -> list[CanData]:
    """Once per frame, before the frame is sent"""
    if not self.enabled:
      return []
    main = CS.camera_main
    pressed = CS.cruise_buttons[-1] != Buttons.NONE or CS.main_buttons[-1] or CS.lda_button
    self._quiet = 0 if pressed else self._quiet + 1
    self._since_ask += 1
    if not CC.enabled:
      self._alone = self._alone + 1 if main else 0
      self._engaged, self.asks, self.was_on, self._since_ask = 0, 0, False, BETWEEN_FRAMES
      return []
    self._alone = 0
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
