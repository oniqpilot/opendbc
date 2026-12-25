"""The ccNC cluster's cruise icon while openpilot is engaged on a SET / RES press with the camera's MAIN off (standstill_engage.py):
the own car, and the car ahead beside the gap bars. The camera hides them then. Colors as the camera's own with its MAIN on: the
car white while engaged and gray while the brake is held at a stop, the car ahead white, gray while the driver's gas overrides.

The car ahead is openpilot's lead, which comes and goes for a fraction of a second at a time: a new one shows after SHOW_FRAMES
and a lost one goes after HOLD_FRAMES, the times of the panda's own smoothing (hyundai_canfd.h). Display only."""
GRAY, WHITE = 1, 2
SHOW_FRAMES = 50   # controller frames, 100 Hz
HOLD_FRAMES = 100


class CruiseIcon:
  def __init__(self):
    self._on = False
    self._lead = False
    self._frames = 0  # in a row with the lead other than shown

  def update(self, on: bool, engaged: bool, override: bool, lead: bool) -> tuple[int, int] | None:
    """Every controller frame. (DISTANCE_CAR, DISTANCE_LEAD), None: the camera's"""
    if not on:
      self._on = False
      return None
    self._frames = self._frames + 1 if lead != self._lead else 0
    if not self._on or self._frames >= (SHOW_FRAMES if lead else HOLD_FRAMES):
      self._on, self._lead, self._frames = True, lead, 0
    return WHITE if engaged else GRAY, 0 if not self._lead else WHITE if engaged and not override else GRAY
