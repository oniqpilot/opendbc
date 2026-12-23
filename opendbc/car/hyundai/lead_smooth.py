"""Host side of the panda's lead display smoothing (hyundai_canfd.h): the lead code the cluster's 0x161 copy should show.

The panda smooths the car ahead in its own 0x162 replacement and takes DISTANCE_LEAD of the 0x161 copy as the camera's own
code or its smoothed one. This follows the same camera frames with two bounds, since openpilot reads them later, in batches
and on another clock: the panda may show the lead, or surely shows it. The copy carries the lead when the panda surely shows
it, none when the panda cannot be showing one, and in between stays the camera's own, which the panda always takes. So a
copy is not refused for its lead, but for one frame beside a corrupt 0x162, which only the panda sees. Pure logic, no CAN, for tests.
"""
MS = 1_000_000
MAY_SHOW_NS = 420 * MS   # after a lead's first frame; the panda's is 500 ms
SURE_SHOW_NS = 580 * MS
MAY_HOLD_NS = 1080 * MS  # after its last frame; the panda's is 1 s
SURE_HOLD_NS = 920 * MS
MAX_GAP_NS = 75 * MS     # between camera frames (50 ms). The panda's is 150 ms, but it also starts over on a corrupt one, missing here


class LeadSmooth:
  def __init__(self, enabled: bool = False):
    self.enabled = enabled
    self.code: int | None = None  # for the 0x161 copy; None: the camera's own
    self._may = False
    self._sure = False
    self._present = False
    self._first_ns = 0  # the current lead's first frame
    self._sure_ns = 0   # or the last one since that may have started the panda's time over
    self._seen_ns = 0
    self._last = 0
    self._last_ns = 0
    self._warning_prev = True

  def update(self, codes: list, distances: list, times_ns: list, v_ego: float, warning: bool, cluster_ns: int) -> None:
    """One carState update: the camera's 0x162 frames since the last one. warning: the camera's newest 0x161 (received at
    cluster_ns) or 0x162 warns. Only the newest is known, so frames that come together count as a warning."""
    if not self.enabled:
      return
    warning = warning or len(codes) > 1
    for code, distance, t in zip(codes, distances, times_ns, strict=True):
      # the panda may show the camera's lead as it is on this frame, and drop a held one
      raw = warning or self._warning_prev or max(t - self._last_ns, t - cluster_ns) > MAX_GAP_NS
      self._last_ns = t
      self._warning_prev = warning
      if code:
        if not self._present:
          self._first_ns = t
        if raw or not self._present:
          self._sure_ns = t
        self._seen_ns = t
        self._last = int(code)
        self._may = self._may or raw or t - self._first_ns >= MAY_SHOW_NS or distance < max(16., 1.1 * v_ego + 1.)
        self._sure = self._sure or t - self._sure_ns >= SURE_SHOW_NS or distance < 14.5
      else:
        self._may = self._may and t - self._seen_ns < MAY_HOLD_NS
        self._sure = self._sure and not raw and t - self._seen_ns < SURE_HOLD_NS
      self._present = bool(code)
      self.code = self._last if self._sure else None if self._may else 0
    self._warning_prev = self._warning_prev or warning
    if warning or cluster_ns - self._last_ns > MAX_GAP_NS:
      self.code = None  # at once, before the next 0x162
