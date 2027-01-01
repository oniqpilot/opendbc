# constants from can.h
DLC_TO_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
LEN_TO_DLC = {length: dlc for (dlc, length) in enumerate(DLC_TO_LEN)}


class ALTERNATIVE_EXPERIENCE:
  DEFAULT = 0
  RAISE_LONGITUDINAL_LIMITS_TO_ISO_MAX = 8
  ALLOW_AEB = 16
  HYUNDAI_CANFD_BIG_LEAD = 128  # the cluster draws the car ahead with the camera's MAIN off too, needs CANFD_CLUSTER_CARS
  HYUNDAI_CANFD_STANDSTILL_ENGAGE = 256  # SET / RES enters controls with the camera's MAIN off, at any speed (hyundai_canfd.h)
  HYUNDAI_CANFD_LEAD_SMOOTH = 512  # the cluster's lead does not blink when the camera drops it for a moment, needs CANFD_CLUSTER_CARS
  HYUNDAI_CANFD_LCA_ICON = 1024  # openpilot sets the cluster's lane change icons (gray or green), needs CANFD_ANGLE_STEERING
  HYUNDAI_CANFD_WATCHED_CHIME = 2048  # openpilot's driver monitoring is on and judges when the car's bare hands-off chime may go, needs CANFD_ANGLE_STEERING
  HYUNDAI_CANFD_HDA_MAIN = 4096  # the panda presses the camera's MAIN on for openpilot and off without it, needs HYUNDAI_CANFD_STANDSTILL_ENGAGE
  HYUNDAI_CANFD_HIDE_HDA_OFF = 8192  # openpilot's cluster copy may hide the camera's HDA off message while openpilot steers
  HYUNDAI_CANFD_HIDE_PRESS_OK = 16384  # and its text asking for OK before the stock lane change
