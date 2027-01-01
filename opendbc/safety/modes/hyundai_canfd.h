#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                  \
           {0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                 \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},               \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// angle steering: the camera's own LFA_ALT, the request it believes the MDPS acts on (mirrored in the MDPS copy)
#define HYUNDAI_CANFD_CAMERA_LFA_ALT_CHECK                                                                         \
  {.msg = {{0xcb, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

// Angle steering, MDPS copy to the camera. The camera checks the MDPS's ADASAciActvSta_Lv2 against its own LFA_ALT request:
// seeing "ACTIVE" for an angle request it never sent (openpilot's), it latched FCA / LCA / DAS faults within 0.54 s (Ioniq 9,
// 2026-12-17). openpilot sends it the real MDPS frame with only that nibble set to the camera's own request, as the oniqpilot
// fork did on the car. The copy keeps the real frame's own counter (byte 2), so the camera's 0xEA counter is the real MDPS
// counter whether it reads a copy or the real frame (best effort: a gap skips counters; when copies resume after the real
// frame was forwarded, the camera may see one counter repeat, or step back once if openpilot's copy lags a frame). The panda
// blocks the real 0xEA from the camera while openpilot is mirroring (hyundai_canfd_mdps_blocked), so during steering the
// camera sees only copies (Lv2 = its own request, not openpilot's). The block holds, and the real MDPS is forwarded again,
// only when it is safe to show the camera a real frame:
//   - openpilot's copies have stopped for HYUNDAI_MDPS_FWD_UNBLOCK_FRAMES real frames (controller stall / crash), AND
//   - the last real MDPS was not ACTIVE (2) — a controller crash mid-steer keeps the block until the EPS releases angle
//     control and the MDPS falls back to 1 (so the fault frame is never forwarded; the gap is bounded by that decay), AND
//   - openpilot has not requested a steer (LFA_ALT lvl2==2) within HYUNDAI_OP_LFA_ACTIVE_FRAMES real frames — this closes
//     the one-frame leak where the MDPS is about to go ACTIVE but the last stored real Lv2 is still 1 (steering without a
//     fresh camera request to mirror). Only real MDPS frames age the request out: a later inactive request does not clear
//     it, since the EPS may still answer the earlier steer request. A crash cannot hold the block on it.
// A crash that leaves pandad alive keeps the panda in angle mode (pandad sends the heartbeat every loop, independent of the
// controller), so this fallback — not the relay — is what prevents a permanent MDPS gap at the camera. Counts are in real
// MDPS frames (100 Hz).
#define HYUNDAI_MDPS_MAX_COPIES_PER_RX 3U      // copies between two real frames: openpilot catches up after a lag (logs)
#define HYUNDAI_CAMERA_LV2_FRESH_FRAMES 10U    // ~100 ms without the camera's LFA_ALT: its request is unknown
#define HYUNDAI_MDPS_FWD_UNBLOCK_FRAMES 5U     // real frames with no accepted copy before the real MDPS may be forwarded
#define HYUNDAI_OP_LFA_ACTIVE_FRAMES 5U        // real frames openpilot's last steer request (lvl2==2) keeps the real blocked
// the cluster copy may hide the camera's LFA cancel message for so long after a steer request or a stop (see the cluster copy)
#define HYUNDAI_LFA_CANCEL_STEER_FRAMES 50U      // real MDPS frames (100 Hz) after a steer request
#define HYUNDAI_LFA_CANCEL_STOP_FRAMES 60U       // and after a stop
// vehicle_speed.max, mm/s. openpilot counts as stopped from 0.3 m/s on the newest wheel speeds; the maximum of the last 6 samples
// (60 ms) then still reads up to 0.48 m/s in a 3 m/s^2 stop, and a copy refused there would cost the cluster its frame
#define HYUNDAI_LFA_CANCEL_STOPPED 500
#define HYUNDAI_MDPS_LV2_ACTIVE 2U             // MDPS_ADASAciActvSta_Lv2 "ACTIVE": the fault value, never forwarded

// Angle steering with openpilot longitudinal: the camera keeps its own SCC and its MAIN (SCC_CONTROL MainMode_ACC on bus 2,
// 50 Hz) while openpilot's SCC_CONTROL drives the car. The camera boots with MAIN off and turns it on only at the driver's
// MAIN press (Ioniq 9, 2026-12-17); it stays on through the camera's own brake exit (ACCMode 4). openpilot controls are
// allowed only while the camera's MAIN is on (the one exception is the standstill engage below): SET / RES enter controls
// only then, and MAIN off, a stale camera SCC_CONTROL or an invalid one (checksum / counter, RX check) exits them. Staleness is counted in real MDPS frames (100 Hz), like the
// MDPS copy, so the two safety copies agree: two per camera frame, at most 4 in the logs. It is also bounded by the clock,
// so MAIN expires when the MDPS frames stop too. A MAIN that is stale or comes from an invalid check is unknown, which is off.
#define HYUNDAI_CAMERA_MAIN_FRESH_FRAMES 10U        // ~100 ms without the camera's SCC_CONTROL: its MAIN is unknown
#define HYUNDAI_CAMERA_MAIN_MAX_AGE_US 100000U      // the same ~100 ms by the clock, independent of the MDPS frames

// Standstill engage (safety_setup.hyundai_canfd_standstill_engage, opt-in): the camera refuses its own MAIN at a standstill
// without a lead, at a crawl and with the brake held, so one physical SET or RES press and release enters controls without it
// (driver_main), at a standstill or at any speed, as SET / RES do with its MAIN on. Only while the camera is known to say MAIN
// off (a fresh, valid SCC_CONTROL) and only when press and release are both on the car's own button frames (0x1CF, bus 0): the
// press must follow a frame with no button, and the camera's MAIN, another button or a missing button frame drops it. No
// openpilot frame ever enters controls. exit_controls() clears driver_main and the press, so every exit (brake, cancel,
// heartbeat, RX checks, stale camera) ends both, and so does an invalid frame of any checked message, even between two button
// frames. A brake held at a standstill does not exit, as with the camera's MAIN; held while moving it does, on the same frame.
// A MAIN press ends it too, and the camera's own MAIN coming on, which is the gate again from then on.
#define HYUNDAI_STANDSTILL_NOT_READY 0U
#define HYUNDAI_STANDSTILL_MAX_COUNTER 14U
#define HYUNDAI_STANDSTILL_IDLE 8U                  // the last button frame had no button; HYUNDAI_BTN_*: that button is held
#define HYUNDAI_STANDSTILL_MAX_GAP_US 100000U       // between button frames (50 Hz)

// The 1 Hz safety tick count covers a silence long enough for the microsecond timer to wrap (more than one tick apart is far
// past any window used here)
static bool hyundai_canfd_spas_expired(uint32_t ts, uint32_t tick, uint32_t window_us) {
  return (safety_get_ts_elapsed(safety_ts, ts) >= window_us) || ((safety.safety_mode_cnt - tick) > 1U);
}

// MAIN as the controls gate sees it: the camera's, or the driver's own SET / RES press while its controls last
static bool hyundai_canfd_main_on(void) {
  return safety.acc_main_on || safety.hyundai_driver_main;
}

static void hyundai_canfd_camera_main_unknown(void) {
  safety.acc_main_on = false;
  safety.hyundai_camera_main_known = false;
  exit_controls();
}

// true while the real MDPS 0xEA is kept from the camera (see above). The fwd hook sees no payload and runs before the RX hook,
// so a frame is forwarded on the state its predecessors left; the Lv2 and op-LFA terms cover that one-frame lag.
static bool hyundai_canfd_mdps_blocked(void) {
  return (safety.hyundai_mdps_rx_since_copy < HYUNDAI_MDPS_FWD_UNBLOCK_FRAMES) ||
         (safety.hyundai_mdps_last_lv2 == HYUNDAI_MDPS_LV2_ACTIVE) ||
         (safety.hyundai_op_lfa_active > 0U);
}

static void hyundai_canfd_mdps_rx(const CANPacket_t *msg) {
  for (uint32_t i = 0U; i < HYUNDAI_MDPS_LEN; i++) {
    safety.hyundai_mdps_rx[safety.hyundai_mdps_rx_next][i] = msg->data[i];
  }
  safety.hyundai_mdps_rx_next = (uint8_t)((safety.hyundai_mdps_rx_next + 1U) % HYUNDAI_MDPS_RX_HISTORY);
  safety.hyundai_mdps_rx_count = safety_min_uint8(safety.hyundai_mdps_rx_count + 1U, (uint8_t)HYUNDAI_MDPS_RX_HISTORY);
  safety.hyundai_mdps_tx_since_rx = 0U;
  safety.hyundai_mdps_rx_since_copy = safety_min_uint8(safety.hyundai_mdps_rx_since_copy + 1U, 255U);
  safety.hyundai_mdps_last_lv2 = msg->data[18] & 0xFU;  // ADASAciActvSta_Lv2: gates the fallback (never forward ACTIVE)
  if (safety.hyundai_camera_lv2_fresh > 0U) {
    safety.hyundai_camera_lv2_fresh--;
  }
  if (safety.hyundai_lfa_cancel_fresh > 0U) {
    safety.hyundai_lfa_cancel_fresh--;
  }
  if (safety.hyundai_hda_off_fresh > 0U) {
    safety.hyundai_hda_off_fresh--;
  }
  if (safety.hyundai_op_lfa_active > 0U) {
    safety.hyundai_op_lfa_active--;  // openpilot's steer request ages out in real MDPS frames (a crash cannot hold the block)
  }
  if (safety_setup.hyundai_camera_main_gate) {
    if (safety.hyundai_camera_main_fresh > 0U) {
      safety.hyundai_camera_main_fresh--;
    }
    if (safety.hyundai_camera_main_fresh == 0U) {
      hyundai_canfd_camera_main_unknown();  // no controls until a fresh frame shows the camera's MAIN
    }
  }
}

// Runs on every valid RX frame first, before any refresh or use of MAIN: the camera's MAIN stands only while its SCC_CONTROL
// check is valid (an invalid frame does not reach the RX hook, so it cannot clear MAIN itself) and its last valid frame is
// recent. The camera's own frame is checked against the previous one's time, so a gap exits controls whichever frame ends it.
static void hyundai_canfd_camera_main_check(void) {
  bool check_valid = false;
  const safety_config *cfg = &safety_setup.current_safety_config;
  for (int i = 0; i < cfg->rx_checks_len; i++) {
    const CanMsgCheck *m = &cfg->rx_checks[i].msg[0];
    if ((m->addr == 0x1a0U) && (m->bus == 2U)) {
      check_valid = safety.rx_status[i].msg_seen && is_msg_valid(i);
    }
  }
  bool recent = safety_get_ts_elapsed(safety_ts, safety.hyundai_camera_main_ts) <= HYUNDAI_CAMERA_MAIN_MAX_AGE_US;
  if (!check_valid || !recent) {
    hyundai_canfd_camera_main_unknown();
  }
}

static void hyundai_canfd_camera_main_rx(const CANPacket_t *msg) {
  safety.acc_main_on = GET_BIT(msg, 66U);  // MainMode_ACC
  safety.hyundai_camera_main_fresh = HYUNDAI_CAMERA_MAIN_FRESH_FRAMES;
  safety.hyundai_camera_main_ts = safety_ts;
  safety.hyundai_camera_main_known = true;
  if (safety.acc_main_on) {
    safety.hyundai_driver_main = false;  // the camera's own MAIN is the gate again
    safety.hyundai_standstill_button = HYUNDAI_STANDSTILL_NOT_READY;
  }
  if (!hyundai_canfd_main_on() && safety.controls_allowed) {  // else nothing to exit, and a press on its way stays
    exit_controls();
  }
}

// The camera's MAIN for the stock HDA (safety_setup.hyundai_canfd_hda_main, opt-in, with the standstill engage only). The stock
// HDA is on only while the camera's MAIN is, and with its MAIN on the camera would drive the car by itself once the relay
// closes. So the camera's MAIN is to be on only while openpilot drives: openpilot asks for it, and the panda takes it back.
// A press is one bit set in the car's own button frame (0x1CF) on its way to the camera, with its checksum redone: no frame is
// added, and the car never sees it. One press goes into frames in a row, ends when the camera has answered, and is followed by
// a look (HYUNDAI_PRESS_*_US from its first frame) before the next, so the camera never takes one press for two.
//   - MAIN on: openpilot asks with one exact frame (HYUNDAI_MAIN_REQUEST, held, never queued). Only with controls allowed, no
//     pedal and the camera's MAIN known to be off, in every frame of the press, and not on before in this engagement,
//     HYUNDAI_PRESS_TRIES times at most.
//   - MAIN off: controls gone for HYUNDAI_PRESS_QUIET_US and the camera's MAIN on, whoever turned it on. HYUNDAI_PRESS_TRIES
//     times, then not again until the camera's MAIN is off or controls are back. No controls while one waits for its answer.
//   - LFA off after it: the camera turns its LFA on with its MAIN and leaves it on without. Only if it was off before, and not
//     once the driver has pressed LFA.
// A button of the driver's ends a press on that frame and keeps the next away for HYUNDAI_PRESS_QUIET_US. So does a button frame
// that is missing, repeated or invalid. An unknown MAIN is not off: no press then, and what was ours before is ours after it.
// The camera may take the driver's MAIN and ours for one press, so his ends controls by itself, whatever the camera's MAIN does:
// on a frame that follows the last one, not on an old one that comes again.
// HYUNDAI_HEARTBEAT_LOST heartbeat checks (1 Hz) without a heartbeat end controls, and the take-back starts without the first
// wait: the panda closes the relay at 5.
#define HYUNDAI_BUTTONS_ADDR 0x1CFU
#define HYUNDAI_BUTTONS_LEN 8U
#define HYUNDAI_BUTTONS_CRC_XOR 0x97U
#define HYUNDAI_BUTTONS_MAIN 0x08U                 // byte 2
#define HYUNDAI_BUTTONS_LFA 0x80U
#define HYUNDAI_BUTTONS_OTHER 0xA8U                // MAIN, normal MAIN and LFA: never beside openpilot's RES / CANCEL
#define HYUNDAI_BUTTONS_ANY 0xAFU                  // those and CRUISE_BUTTONS
#define HYUNDAI_MAIN_REQUEST 0x000000002008005CULL  // the car's own frame with MAIN, counter 0
#define HYUNDAI_PRESS_NONE 0U
#define HYUNDAI_PRESS_MAIN_ON 1U
#define HYUNDAI_PRESS_MAIN_OFF 2U
#define HYUNDAI_PRESS_LFA 3U
#define HYUNDAI_PRESS_TRIES 3U
#define HYUNDAI_PRESS_MAIN_FRAMES 5U               // the camera answers 39 - 81 ms after a press begins
#define HYUNDAI_PRESS_LFA_FRAMES 8U                // LFA is answered 0.19 - 0.23 s after the release of a press of 0.14 s and more
#define HYUNDAI_PRESS_MAIN_US 300000U
#define HYUNDAI_PRESS_LFA_US 600000U
#define HYUNDAI_PRESS_QUIET_US 300000U
#define HYUNDAI_BUTTONS_MAX_GAP_US 50000U          // between button frames (50 Hz)
#define HYUNDAI_CAMERA_LFA_ADDR 0x1E0U
#define HYUNDAI_CAMERA_LFA_LEN 16U
#define HYUNDAI_CAMERA_LFA_MAX_GAP_US 200000U      // 20 Hz
#define HYUNDAI_CAMERA_LFA_LEAD_US 100000U         // LFA coming on this soon before MAIN came on with it

// byte 0 of the car's 8 byte frames: CRC-8 (polynomial 0x1D, a final XOR of their own) of bytes 1-7
static uint8_t hyundai_canfd_crc8(const CANPacket_t *msg, uint8_t final_xor) {
  uint8_t crc = 0U;
  for (uint32_t i = 1U; i < 8U; i++) {
    crc = crc8_update(crc, msg->data[i], 0x1DU);
  }
  return crc ^ final_xor;
}

static bool hyundai_canfd_openpilot_gone(void) {
  return !safety.controls_allowed || (safety.heartbeat_missed >= HYUNDAI_HEARTBEAT_LOST);
}

static bool hyundai_canfd_camera_lfa_fresh(void) {
  return safety.hyundai_camera_lfa_seen &&
         !hyundai_canfd_spas_expired(safety.hyundai_camera_lfa_ts, safety.hyundai_camera_lfa_tick, HYUNDAI_CAMERA_LFA_MAX_GAP_US);
}

static bool hyundai_canfd_camera_main_off(void) {
  return safety.hyundai_camera_main_known && !safety.acc_main_on;
}

// what the camera and openpilot must be like for this press to begin and to go on
static bool hyundai_canfd_press_wanted(uint8_t press) {
  const bool gone = hyundai_canfd_openpilot_gone();
  bool wanted = false;
  if (press == HYUNDAI_PRESS_MAIN_ON) {
    wanted = !gone && hyundai_canfd_camera_main_off() && !safety.gas_pressed && !safety.brake_pressed;
  } else if (press == HYUNDAI_PRESS_MAIN_OFF) {
    wanted = gone && safety.acc_main_on;
  } else {
    wanted = gone && hyundai_canfd_camera_main_off() && safety.hyundai_camera_lfa_with_main &&
             ((safety.hyundai_camera_lfa == 1U) || (safety.hyundai_camera_lfa == 2U)) && hyundai_canfd_camera_lfa_fresh();
  }
  return wanted;
}

// a MAIN off press the camera has not answered: SET / RES would engage on a MAIN that is about to go off, and end at once
static bool hyundai_canfd_taking_main(void) {
  return (safety.hyundai_press == HYUNDAI_PRESS_MAIN_OFF) && safety.acc_main_on;
}

static void hyundai_canfd_press_begin(uint8_t press) {
  safety.hyundai_press = press;
  safety.hyundai_press_frames = (press == HYUNDAI_PRESS_LFA) ? HYUNDAI_PRESS_LFA_FRAMES : HYUNDAI_PRESS_MAIN_FRAMES;
  safety.hyundai_press_ts = safety_ts;
  safety.hyundai_press_tick = safety.safety_mode_cnt;
}

// the driver's hands are off the buttons, the button frames run and the last press has been looked at
static bool hyundai_canfd_press_ready(void) {
  return (safety.hyundai_press == HYUNDAI_PRESS_NONE) &&
         !hyundai_canfd_spas_expired(safety.hyundai_press_rx_ts, safety.hyundai_press_rx_tick, HYUNDAI_BUTTONS_MAX_GAP_US) &&
         hyundai_canfd_spas_expired(safety.hyundai_press_driver_ts, safety.hyundai_press_driver_tick, HYUNDAI_PRESS_QUIET_US);
}

// openpilot's request for the camera's MAIN (0x1CF on bus 0)
static bool hyundai_canfd_main_request(const CANPacket_t *msg) {
  const bool ok = safety_setup.hyundai_canfd_hda_main && (msg->extended == 0U) &&
                  (GET_BYTES_64_LE(msg, 0, 8) == HYUNDAI_MAIN_REQUEST) && hyundai_canfd_press_ready() &&
                  hyundai_canfd_press_wanted(HYUNDAI_PRESS_MAIN_ON) && !safety.hyundai_press_main_seen &&
                  (safety.hyundai_press_ons < HYUNDAI_PRESS_TRIES);
  if (ok) {
    safety.hyundai_press_ons++;
    hyundai_canfd_press_begin(HYUNDAI_PRESS_MAIN_ON);
  }
  return ok;
}

// the camera's own 0x1E0 (bus 2), for its LFA
static void hyundai_canfd_camera_lfa_rx(const CANPacket_t *msg) {
  if ((GET_LEN(msg) == HYUNDAI_CAMERA_LFA_LEN) && (hyundai_common_canfd_compute_checksum(msg) == hyundai_canfd_get_checksum(msg))) {
    const uint8_t lfa = (msg->data[5] >> 7) | ((msg->data[6] & 0x1U) << 1);
    if (!hyundai_canfd_camera_lfa_fresh()) {
      safety.hyundai_camera_lfa_before = lfa;
    } else if (lfa != safety.hyundai_camera_lfa) {
      safety.hyundai_camera_lfa_before = safety.hyundai_camera_lfa;
      safety.hyundai_camera_lfa_change_ts = safety_ts;
      safety.hyundai_camera_lfa_change_tick = safety.safety_mode_cnt;
    } else {
      // no change
    }
    safety.hyundai_camera_lfa_seen = true;
    safety.hyundai_camera_lfa = lfa;
    safety.hyundai_camera_lfa_ts = safety_ts;
    safety.hyundai_camera_lfa_tick = safety.safety_mode_cnt;
  }
}

// the car's button counter runs 0-14 (never 15), so after 14 comes 0
static bool hyundai_canfd_button_next(uint8_t counter, uint8_t last) {
  return counter == ((last < HYUNDAI_STANDSTILL_MAX_COUNTER) ? (last + 1U) : 0U);
}

// the counts and times above, on every button frame
static void hyundai_canfd_press_follow(bool valid, bool driver, uint8_t counter) {
  if (safety.acc_main_on && !safety.hyundai_press_main_prev) {
    const bool just_on = (safety.hyundai_camera_lfa_before == 0U) &&
                         !hyundai_canfd_spas_expired(safety.hyundai_camera_lfa_change_ts, safety.hyundai_camera_lfa_change_tick,
                                                     HYUNDAI_CAMERA_LFA_LEAD_US);
    safety.hyundai_camera_lfa_with_main = safety.hyundai_camera_lfa_with_main ||
                                          (hyundai_canfd_camera_lfa_fresh() && ((safety.hyundai_camera_lfa == 0U) || just_on));
    safety.hyundai_press_lfas = 0U;
  }
  if (safety.hyundai_camera_main_known) {
    safety.hyundai_press_main_prev = safety.acc_main_on;
  }

  if (safety.controls_allowed) {
    safety.hyundai_press_controls_ts = safety_ts;
    safety.hyundai_press_controls_tick = safety.safety_mode_cnt;
    safety.hyundai_press_main_seen = safety.hyundai_press_main_seen || safety.acc_main_on;
  } else {
    safety.hyundai_press_main_seen = false;
    safety.hyundai_press_ons = 0U;
  }
  if (!hyundai_canfd_openpilot_gone() || hyundai_canfd_camera_main_off()) {
    safety.hyundai_press_offs = 0U;
  }

  const bool gap = !hyundai_canfd_button_next(counter, safety.hyundai_press_counter) ||
                   hyundai_canfd_spas_expired(safety.hyundai_press_rx_ts, safety.hyundai_press_rx_tick, HYUNDAI_BUTTONS_MAX_GAP_US);
  if (!valid || gap || driver || !hyundai_canfd_press_wanted(safety.hyundai_press)) {
    safety.hyundai_press_frames = 0U;
  }
  if (driver || !valid || gap) {
    safety.hyundai_press_driver_ts = safety_ts;
    safety.hyundai_press_driver_tick = safety.safety_mode_cnt;
  }
  safety.hyundai_press_counter = counter;
  safety.hyundai_press_rx_ts = safety_ts;
  safety.hyundai_press_rx_tick = safety.safety_mode_cnt;
}

// the car's own button frame on its way to the camera: with the press, if there is one
static bool hyundai_canfd_press_rx(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool valid = (GET_LEN(msg) == HYUNDAI_BUTTONS_LEN) && (msg->extended == 0U);
  if (valid) {
    valid = hyundai_canfd_crc8(msg, HYUNDAI_BUTTONS_CRC_XOR) == msg->data[0];
  }
  const bool driver = (msg->data[2] & HYUNDAI_BUTTONS_ANY) != 0U;
  if (valid && ((msg->data[2] & HYUNDAI_BUTTONS_LFA) != 0U)) {
    safety.hyundai_camera_lfa_with_main = false;
  }

  const uint32_t look = (safety.hyundai_press == HYUNDAI_PRESS_LFA) ? HYUNDAI_PRESS_LFA_US : HYUNDAI_PRESS_MAIN_US;
  if (hyundai_canfd_spas_expired(safety.hyundai_press_ts, safety.hyundai_press_tick, look)) {
    safety.hyundai_press = HYUNDAI_PRESS_NONE;
    safety.hyundai_press_frames = 0U;
  }
  hyundai_canfd_press_follow(valid, driver, hyundai_canfd_get_counter(msg));

  const bool waited = (safety.heartbeat_missed >= HYUNDAI_HEARTBEAT_LOST) ||
                      hyundai_canfd_spas_expired(safety.hyundai_press_controls_ts, safety.hyundai_press_controls_tick, HYUNDAI_PRESS_QUIET_US);
  if (waited && hyundai_canfd_press_ready()) {
    if (hyundai_canfd_press_wanted(HYUNDAI_PRESS_MAIN_OFF) && (safety.hyundai_press_offs < HYUNDAI_PRESS_TRIES)) {
      safety.hyundai_press_offs++;
      hyundai_canfd_press_begin(HYUNDAI_PRESS_MAIN_OFF);
    } else if (hyundai_canfd_press_wanted(HYUNDAI_PRESS_LFA) && (safety.hyundai_press_lfas < HYUNDAI_PRESS_TRIES)) {
      safety.hyundai_press_lfas++;
      hyundai_canfd_press_begin(HYUNDAI_PRESS_LFA);
    } else {
      // nothing to take back
    }
  }

  const bool send = safety.hyundai_press_frames > 0U;
  if (send) {
    safety.hyundai_press_frames--;
    *to_send = *msg;
    to_send->bus = 2U;
    to_send->data[2] |= (safety.hyundai_press == HYUNDAI_PRESS_LFA) ? HYUNDAI_BUTTONS_LFA : HYUNDAI_BUTTONS_MAIN;
    to_send->data[0] = hyundai_canfd_crc8(to_send, HYUNDAI_BUTTONS_CRC_XOR);
  }
  return send;
}

// one button frame (0x1CF, bus 0) with the standstill engage on, after the common button check (which the camera's MAIN gates)
static void hyundai_canfd_standstill_buttons(uint8_t cruise_button, bool main_button, uint8_t counter) {
  const bool gap = !hyundai_canfd_button_next(counter, safety.hyundai_standstill_counter) ||
                   hyundai_canfd_spas_expired(safety.hyundai_standstill_ts, safety.hyundai_standstill_tick, HYUNDAI_STANDSTILL_MAX_GAP_US);
  const uint8_t before = gap ? HYUNDAI_STANDSTILL_NOT_READY : safety.hyundai_standstill_button;
  const bool ready = safety.hyundai_camera_main_known && !safety.acc_main_on;
  const bool enable_button = (cruise_button == HYUNDAI_BTN_RESUME) || (cruise_button == HYUNDAI_BTN_SET);

  uint8_t now = HYUNDAI_STANDSTILL_NOT_READY;
  if (main_button) {
    if (safety_setup.hyundai_canfd_hda_main ? !gap : safety.hyundai_driver_main) {
      exit_controls();
    }
  } else if (cruise_button == 0U) {
    now = HYUNDAI_STANDSTILL_IDLE;
    if (ready && ((before == HYUNDAI_BTN_RESUME) || (before == HYUNDAI_BTN_SET))) {
      safety.hyundai_driver_main = true;
      enter_controls();
    }
  } else if (enable_button && ready && ((before == HYUNDAI_STANDSTILL_IDLE) || (before == cruise_button))) {
    now = cruise_button;
  } else {
    // another button, or a press that did not start here: not ready until a frame with no button
  }
  safety.hyundai_standstill_button = now;
  safety.hyundai_standstill_counter = counter;
  safety.hyundai_standstill_ts = safety_ts;
  safety.hyundai_standstill_tick = safety.safety_mode_cnt;
}

static void hyundai_canfd_camera_lfa_alt_rx(const CANPacket_t *msg) {
  // After a lapse (>= HYUNDAI_CAMERA_LV2_FRESH_FRAMES real MDPS frames with no camera request) the stored requests have
  // expired. Drop them before adding this one, so an expired request cannot be revived by this frame and then wrongly
  // accept a controller copy that is still carrying it.
  if (safety.hyundai_camera_lv2_fresh == 0U) {
    safety.hyundai_camera_lv2_count = 0U;
    safety.hyundai_camera_lv2_next = 0U;
  }
  safety.hyundai_camera_lv2[safety.hyundai_camera_lv2_next] = msg->data[3] >> 4;  // ADAS_ActvACILvl2Sta, bits 28-31
  safety.hyundai_camera_lv2_next = (uint8_t)((safety.hyundai_camera_lv2_next + 1U) % HYUNDAI_CAMERA_LV2_HISTORY);
  safety.hyundai_camera_lv2_count = safety_min_uint8(safety.hyundai_camera_lv2_count + 1U, (uint8_t)HYUNDAI_CAMERA_LV2_HISTORY);
  safety.hyundai_camera_lv2_fresh = HYUNDAI_CAMERA_LV2_FRESH_FRAMES;
}

// The copy is a recent real MDPS frame (the last few, fresh), its counter included, with a valid checksum, and in byte 18
// bits 0-3 (MDPS_ADASAciActvSta_Lv2) one of the camera's last requests. Anything else would show the camera an MDPS that is not there.
static bool hyundai_canfd_mdps_copy_violation(const CANPacket_t *msg) {
  bool violation = (safety.hyundai_mdps_rx_count == 0U) || (safety.hyundai_mdps_tx_since_rx >= HYUNDAI_MDPS_MAX_COPIES_PER_RX) ||
                   (safety.hyundai_camera_lv2_count == 0U) || (safety.hyundai_camera_lv2_fresh == 0U) ||
                   (hyundai_common_canfd_compute_checksum(msg) != hyundai_canfd_get_checksum(msg));

  if (!violation) {
    const uint8_t lv2 = msg->data[18] & 0xFU;
    bool camera_request = false;
    for (uint32_t i = 0U; i < safety.hyundai_camera_lv2_count; i++) {
      camera_request = camera_request || (safety.hyundai_camera_lv2[i] == lv2);
    }

    bool real_frame = false;
    for (uint32_t j = 0U; j < safety.hyundai_mdps_rx_count; j++) {
      bool same = true;
      for (uint32_t i = 2U; i < HYUNDAI_MDPS_LEN; i++) {
        const uint8_t mask = (i == 18U) ? 0xF0U : 0xFFU;
        same = same && ((msg->data[i] & mask) == (safety.hyundai_mdps_rx[j][i] & mask));
      }
      real_frame = real_frame || same;
    }
    violation = !camera_request || !real_frame;
  }
  return violation;
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  const unsigned pt_bus = safety_setup.hyundai_canfd_lka_steer_msg ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  // the check first, on every frame against the MAIN the frames before left (the camera's SCC_CONTROL too: after a gap its
  // late frame must not refresh MAIN before the check sees the gap), then the camera's frame may re-arm MAIN, not controls
  if (safety_setup.hyundai_camera_main_gate) {
    hyundai_canfd_camera_main_check();
    if (msg_matches(msg, 0x1a0U, 2U)) {
      hyundai_canfd_camera_main_rx(msg);
    }
  }

  // driver torque
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);

    // MDPS_EstStrAnglVal, 0.1 deg, the same sign and scale as the LFA_ALT angle command
    if (safety_setup.hyundai_canfd_angle_steering) {
      update_sample(&safety.angle_meas, to_signed(GET_BYTES_LE(msg, 16, 2), 16));
      hyundai_canfd_mdps_rx(msg);
    }
  }

  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0xcbU, 2U)) {
    hyundai_canfd_camera_lfa_alt_rx(msg);
  }

  // cruise buttons
  const unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    uint8_t cruise_button = 0U;
    if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
    }
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
    if (safety_setup.hyundai_canfd_standstill_engage) {
      hyundai_canfd_standstill_buttons(cruise_button, main_button, hyundai_canfd_get_counter(msg));
    }
    if (hyundai_canfd_taking_main()) {
      exit_controls();
    }
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
  }
  if (msg_matches(msg, 0x100U, pt_bus) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = GET_BIT(msg, 176U);
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
  }

  // vehicle moving
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                     (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    // the angle limits depend on speed: average wheel speed, 0.03125 kph
    if (safety_setup.hyundai_canfd_angle_steering) {
      const float wheel_speed_sum = (float)fl + (float)fr + (float)rl + (float)rr;
      UPDATE_VEHICLE_SPEED((wheel_speed_sum / 4.0f) * 0.03125f * KPH_TO_MS);
      safety.hyundai_canfd_speed_samples = safety_min_uint8(safety.hyundai_canfd_speed_samples + 1U, (uint8_t)MAX_SAMPLE_VALS);
      if (safety.vehicle_speed.max <= HYUNDAI_LFA_CANCEL_STOPPED) {
        safety.hyundai_lfa_cancel_fresh = HYUNDAI_LFA_CANCEL_STOP_FRAMES;
      }
    }
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
  }
}

// LFA_ALT (0xCB): the Ioniq 9 MDPS steers by angle. ADAS_StrAnglReqVal is a 14-bit signed angle at bit 32, 0.1 deg,
// ADAS_ActvACILvl2Sta (byte 3 upper nibble) is 2 while steering. The other control fields (level 1 interface, the torque
// reduction gain, emergency steering and its torque boost) are never requested by openpilot.
static bool hyundai_canfd_lfa_alt_violation(const CANPacket_t *msg) {
  const AngleSteeringLimits HYUNDAI_CANFD_ANGLE_LIMITS = {
    .max_angle = 1750,  // 175.0 deg: the fork's clamp, held on the car without fault; 119.9 is the OEM camera's own cap
    .angle_deg_to_can = 10.0f,
    .frequency = 100U,
  };

  // HYUNDAI_IONIQ_9: VehicleModel slip factor, steerRatio and wheelbase
  const AngleSteeringParams HYUNDAI_CANFD_ANGLE_PARAMS = {
    .slip_factor = -0.0005358729078821586f,  // calc_slip_factor(VM)
    .steer_ratio = 16.02f,
    .wheelbase = 3.13f,
  };

  const bool steer_req = (msg->data[3] >> 4) == 2U;
  const int desired_angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
  const uint8_t gain = msg->data[6];  // ADAS_ACIAnglTqRedcGainVal, 251-255 reserved

  // checked first: such a frame is never sent, so it must not move the angle baseline or the message count
  const bool unrequested = ((msg->data[3] & 0xFU) != 0U) || ((msg->data[7] & 0x3U) != 0U) || (msg->data[8] != 0U);
  const bool bad_gain = (gain > 250U) || (!steer_req && (gain != 0U));

  bool violation = unrequested || bad_gain;
  if (!violation) {
    violation = steer_angle_cmd_checks_vm(desired_angle, steer_req, HYUNDAI_CANFD_ANGLE_LIMITS, HYUNDAI_CANFD_ANGLE_PARAMS);

    // the lateral accel limit allows more than the MDPS at low speed, the absolute limit applies always.
    // until the speed filter holds MAX_SAMPLE_VALS frames its minimum is the zero of init, which would allow the 1 m/s limits
    const bool speed_unknown = steer_req && (safety.hyundai_canfd_speed_samples < (uint8_t)MAX_SAMPLE_VALS);
    if (speed_unknown || safety_max_limit_check(desired_angle, HYUNDAI_CANFD_ANGLE_LIMITS.max_angle, -HYUNDAI_CANFD_ANGLE_LIMITS.max_angle)) {
      violation = true;
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -HYUNDAI_CANFD_ANGLE_LIMITS.max_angle,
                                                   HYUNDAI_CANFD_ANGLE_LIMITS.max_angle);
    }
  }
  return violation;
}

// SPAS2 blinker piggyback (HYUNDAI_PARAM_CANFD_SPAS_PIGGYBACK, angle steering on the camera-SCC harness only). SPAS2
// (0x16A, bus 0) BLINKER_CONTROL (byte 16 bits 5-7: 3 left, 4 right) lights a turn lamp, but the car's parking ECU sends
// its own SPAS2 at 50 Hz on bus 0 and never stops (Ioniq 9 E0, 2026-12-17: max gap 47 ms). A frame with the same id
// queued at any moment can start together with the stock one, and the two then collide on the steering bus (Ioniq 5 PE,
// Carrot: error frames in 78 of 111 tries, bus-off in 33). So openpilot's SPAS2 is never queued: the tx hook keeps its
// BLINKER_CONTROL as a request (CanMsg.held), and the rx_tx hook sends one frame right behind the next stock SPAS2, when
// the parking ECU has nothing pending for 20 ms. That frame is the stock frame itself (the parking ECU changes other bytes
// with the park assist and between boots) with only BLINKER_CONTROL set, the stock counter + 1 (the next stock frame then
// repeats a counter: Carrot found the lamp ignored a frame on its own counter) and the checksum redone.
// Fail closed: nothing is sent without a running stock stream, the stock stream is seen only by the rx_tx hook (a panda
// that never calls it takes no request), a request is used at most once and within HYUNDAI_SPAS_REQUEST_US, and a stock
// frame showing an active parking function or its own lamp request is never followed. Both windows are enforced on every
// frame either hook sees (hyundai_canfd_spas_expire), so a silence ends the stock run and the request whatever the
// counter or the 32-bit timer does afterwards.
#define HYUNDAI_SPAS2_ADDR 0x16AU
#define HYUNDAI_SPAS2_LEN 32U
#define HYUNDAI_SPAS_STOCK_RUN 10U             // valid stock frames in a row (advancing counter) before a request is taken
#define HYUNDAI_SPAS_STOCK_FRESH_US 100000U    // a request is taken only this soon after the last valid stock frame
#define HYUNDAI_SPAS_REQUEST_US 50000U         // a request older than this is dropped, not sent
#define HYUNDAI_SPAS_BLINK_LEFT 3U
#define HYUNDAI_SPAS_BLINK_RIGHT 4U

static uint8_t hyundai_canfd_spas_blinker(const CANPacket_t *msg) {
  return msg->data[16] >> 5;
}

static bool hyundai_canfd_spas_checksum_valid(const CANPacket_t *msg) {
  return hyundai_common_canfd_compute_checksum(msg) == hyundai_canfd_get_checksum(msg);
}

// the stock run ends HYUNDAI_SPAS_STOCK_FRESH_US after the last valid stock frame, a request HYUNDAI_SPAS_REQUEST_US after
// it was taken; called for every frame both hooks see
static void hyundai_canfd_spas_expire(void) {
  if (hyundai_canfd_spas_expired(safety.hyundai_spas_stock_ts, safety.hyundai_spas_stock_tick, HYUNDAI_SPAS_STOCK_FRESH_US)) {
    safety.hyundai_spas_stock_run = 0U;
  }
  if (hyundai_canfd_spas_expired(safety.hyundai_spas_request_ts, safety.hyundai_spas_request_tick, HYUNDAI_SPAS_REQUEST_US)) {
    safety.hyundai_spas_request = 0U;
  }
}

// openpilot's SPAS2: zero apart from checksum, counter and BLINKER_CONTROL 0 (cancel), 3 or 4, taken only while the
// stock stream runs (hyundai_canfd_spas_expire ran first)
static bool hyundai_canfd_spas_request_violation(const CANPacket_t *msg) {
  bool violation = !hyundai_canfd_spas_checksum_valid(msg);
  for (uint32_t i = 3U; i < HYUNDAI_SPAS2_LEN; i++) {
    const uint8_t allowed = (i == 16U) ? (msg->data[16] & 0xE0U) : 0U;
    violation = violation || (msg->data[i] != allowed);
  }

  const uint8_t blink = hyundai_canfd_spas_blinker(msg);
  violation = violation || ((blink != 0U) && (blink != HYUNDAI_SPAS_BLINK_LEFT) && (blink != HYUNDAI_SPAS_BLINK_RIGHT));
  violation = violation || (safety.hyundai_spas_stock_run < HYUNDAI_SPAS_STOCK_RUN);
  return violation;
}

// Cluster display copy (angle steering, safety_setup.hyundai_canfd_cluster_copy). The ccNC
// cluster draws the set speed, its color and the LFA icon from the camera's CCNC_0x161 (bus 2, 20 Hz), which also carries
// every OEM warning, pop-up and chime of the ADAS camera (FCA / BCA / LCA, ALERTS_*, SOUNDS_*). The camera runs its own SCC
// under openpilot longitudinal, so the cluster showed the camera's set speed (never below 30) and LFA state, not openpilot's.
// openpilot sends one copy of each camera frame on bus 0 that differs from it only in:
//   - SETSPEED_SPEED (byte 25): the set speed, only while the copy shows openpilot's cruise state (SETSPEED 1 or 3, below);
//   - SETSPEED (byte 26 bits 0-3) and SETSPEED_HUD (byte 22 bits 5-7): the camera's value, 1 GRAY (standby) while the
//     MAIN is on (hyundai_canfd_main_on, the panda's controls gate), or 3 WHITE (engaged) while controls are allowed;
//   - LFA_ICON (byte 28 bits 0-2; bit 3 stays the camera's): the camera's value, 1 GRAY while MAIN is on, or 2 GREEN while
//     controls are allowed;
//   - LCA_LEFT_ICON (byte 28 bits 4-6) and LCA_RIGHT_ICON (byte 29 bits 0-2), with the opt-in hyundai_canfd_lca_icon only:
//     the camera's value, or 1 GRAY / 2 GREEN while controls are allowed and the camera's bit above the icon (231, 235) is 0;
//   - DISTANCE_CAR (byte 23 bits 5-7) and DISTANCE_LEAD (byte 23 bits 0-4), the car of the cruise icon and the car ahead beside
//     the gap: the camera hides both while its own MAIN is off, so 1 GRAY or 2 WHITE in place of its 0, and only while
//     controls last on the driver's SET / RES press (hyundai_driver_main). DISTANCE_LEAD also has the smoothing below;
//   - its checksum. The counter is the camera frame's own.
// Without openpilot longitudinal the camera's SCC is real: its set speed and colors stay the camera's, and LFA_ICON may only
// be the camera's or 2 GREEN while controls are allowed (the camera's own LFA is idle while openpilot steers, LFA_ICON 0).
// There is then nothing to show while controls are not allowed, so a copy is refused then (except a blocked frame's, below):
// disengaged, no copy blocks the camera's frame and the cluster gets the camera's own frames, as without the copy.
// openpilot sends a copy for every camera frame (changed or not) while the stock cruise is on, so while engaged every
// camera frame is blocked and replaced; these controls exit on the same SCC_CONTROL ACCMode openpilot reads after the
// panda, so its last copy (for the frame the copy before blocked) comes after the exit and gets the one-frame grace below,
// which blocks nothing.
// In both modes the copy may also hide, while controls are allowed, the camera's prompts about its own LFA and SCC, which
// openpilot replaces (its driver monitoring, its longitudinal): only 0 in place of the camera's value, never another value:
//   - ALERTS_2 1 / 2 (keep hands on the steering wheel, red): the camera judges the LFA it believes it runs;
//   - SOUNDS_4 2 (double chime): the chime of the camera's pausing LFA, only in a frame with no other alert (ALERTS_1, 3, 4, 5 0
//     and ALERTS_2 0, 1 or 2) and none of the signs of a lane departure or a collision (hyundai_canfd_cluster_pause_chime), so a
//     chime that belongs to any warning always stays. LKA_ICON is one of them: a lane departure's chime starts 0.1 - 0.2 s before
//     the line turns orange, with the icon green instead of gray from its first frame;
//   - ALERTS_5 5 (use the switch or pedal to accelerate), openpilot longitudinal only: the camera's stalled SCC hold;
//   - ALERTS_5 4 (smart cruise control conditions not met), openpilot longitudinal only: the camera's SCC refused the button
//     press that openpilot took. No other field changes beside it: the hands-off chimes stay the camera's in that frame;
//   - ALERTS_2 3 (lane following assist deactivated) with its fast beep SOUNDS_2 6, and that double chime if it is there: the camera
//     cancelled its own LFA because it saw no hands, while openpilot goes on steering. All together or none, only in a frame
//     with no other alert, sound or collision icon, and only while hyundai_lfa_cancel_fresh runs: real MDPS frames, 50 from the
//     last accepted steer request (LFA_ALT lvl2==2), 60 from the last wheel speeds at or below HYUNDAI_LFA_CANCEL_STOPPED
//     (openpilot does not steer at a stop, nor in the first 0.2 s after it). Wider than openpilot's own rule (25, 40 frames,
//     0.3 m/s), so that a copy is not refused for it: the cluster would lose the frame;
//   - ALERTS_2 4 (highway driving assist deactivated) in the same way, with the opt-in hyundai_canfd_hide_hda_off: only after an
//     accepted steer request (hyundai_hda_off_fresh, 50 real MDPS frames), not at a stop, where openpilot does not steer, and
//     never in a frame with a double chime. ALERTS_5 1 (no grasp, speed will be limited) comes 0.2 s after it each time, may
//     stand beside it and stays;
//   - ALERTS_2 6 (press OK to enable lane change assist), with the opt-in hyundai_canfd_hide_press_ok: under the same steering
//     rule, only in a frame with no other alert, sound or collision icon. Nothing presses OK, so the camera's lane change stays off;
//   - SOUNDS_2 3 with ALERTS_2 0: the camera takes its red prompt down and lets that prompt's chime sound on without a text (up to
//     26 s seen, whatever the hands do). Only in an unbroken run of such frames straight after a red one, at most
//     HYUNDAI_CHIME_TAIL_FRAMES long, each with no other alert, sound or collision icon, so a warning ends the run at its first
//     frame. In a frame with a lane departure (an orange line, SOUNDS_4) SOUNDS_2 stays the camera's, and the run goes on after
//     it; SOUNDS_4 2 itself goes by its own rule above. And only while the wheel's own touch sensor
//     reads a hand (hyundai_canfd_hand_rx), which the panda sees for itself, or with the opt-in hyundai_canfd_watched_chime:
//     openpilot's driver monitoring is on and openpilot alone answers for the driver looking ahead, the panda cannot see that.
// Collision warnings (ALERTS_1, FCA / BCA / LCA), every other ALERTS_2 value (take control immediately, ...), SOUNDS_1 and
// SOUNDS_3 are always the camera's, SOUNDS_2 but for the red hands-off chime, with its text and after it, and the beep above.
// Every other bit is the camera's latest frame, which must be valid (32 bytes, checksum), recent and not yet copied, so a
// warning, chime or fault reaches the cluster in the copy as in the camera's own frame. The camera's own 0x161 is kept from
// the car (hyundai_canfd_fwd_hook) only for HYUNDAI_CLUSTER_UNBLOCK_FRAMES camera frame after an accepted copy: when the
// copies stop or fall a frame behind, the camera's next frame reaches the cluster unchanged. A blocked frame's copy is the
// only version of it the cluster gets (a new warning may be in it), so it may still show the state the last accepted copy was
// checked under: openpilot built it before it saw a change the panda saw first (the camera's MAIN off, a brake, a cancel).
// That grace covers one frame only: a copy accepted by it does not block the camera's next frame, and the state it showed
// is not kept. A copy can follow a camera frame
// that was forwarded (the first copy, or the first after a lapse): the cluster then gets that counter twice, the camera's
// frame and the copy, once per restart. The frame is captured by the rx_tx hook, which sees every received frame, not by an
// RX check: a missing or invalid cluster frame must not exit controls. A panda that never calls the rx_tx hook captures
// nothing, refuses every copy and forwards the camera's frame as before.
#define HYUNDAI_CLUSTER_ADDR 0x161U
#define HYUNDAI_CLUSTER_COPY_MAX_AGE_US 100000U  // a copy this long after its camera frame (two camera periods) is refused
#define HYUNDAI_CLUSTER_UNBLOCK_FRAMES 1U        // camera frames kept from the car per accepted copy: a stall loses one
#define HYUNDAI_CLUSTER_STANDBY 1U               // SETSPEED / SETSPEED_HUD / LFA_ICON GRAY
#define HYUNDAI_CLUSTER_ENGAGED 3U               // SETSPEED / SETSPEED_HUD WHITE
#define HYUNDAI_CLUSTER_LFA_ACTIVE 2U            // LFA_ICON GREEN
#define HYUNDAI_CLUSTER_ICON_GRAY 1U             // DISTANCE_CAR / DISTANCE_LEAD GRAY
#define HYUNDAI_CLUSTER_ICON_WHITE 2U            // DISTANCE_CAR / DISTANCE_LEAD WHITE
#define HYUNDAI_CLUSTER_LCA_GRAY 1U              // LCA_LEFT_ICON / LCA_RIGHT_ICON GRAY
#define HYUNDAI_CLUSTER_LCA_GREEN 2U             // LCA_LEFT_ICON / LCA_RIGHT_ICON GREEN
#define HYUNDAI_CLUSTER_HANDS_OFF 1U             // ALERTS_2 KEEP_HANDS_ON_STEERING_WHEEL
#define HYUNDAI_CLUSTER_HANDS_OFF_RED 2U         // ALERTS_2 KEEP_HANDS_ON_STEERING_WHEEL_RED
#define HYUNDAI_CLUSTER_LFA_CANCEL 3U            // ALERTS_2 LANE_FOLLOWING_ASSIST_DEACTIVATED
#define HYUNDAI_CLUSTER_LFA_CANCEL_BEEP 6U       // SOUNDS_2 FAST BEEP
#define HYUNDAI_CLUSTER_HDA_OFF 4U               // ALERTS_2 HIGHWAY_DRIVING_ASSIST_DEACTIVATED
#define HYUNDAI_CLUSTER_PRESS_OK 6U              // ALERTS_2 PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST
#define HYUNDAI_CLUSTER_HANDS_OFF_CHIME 2U       // SOUNDS_4 DOUBLE CHIME
#define HYUNDAI_CLUSTER_RED_CHIME 3U             // SOUNDS_2 of the red prompt
#define HYUNDAI_CLUSTER_LANE_DEPARTURE 4U        // LANELINE_LEFT / LANELINE_RIGHT orange
#define HYUNDAI_CLUSTER_LKA_GRAY 3U              // LKA_ICON
#define HYUNDAI_CHIME_TAIL_FRAMES 600U           // camera frames (30 s) that chime may be silenced for after the text is gone
#define HYUNDAI_CHIME_MAX_GAP_US 200000U         // between camera frames, for the run not to end
#define HYUNDAI_CLUSTER_NO_GRASP_PROMPT 1U       // ALERTS_5 DRIVERS_GRASP_NOT_DETECTED_DRIVING_SPEED_WILL_BE_LIMITED
#define HYUNDAI_CLUSTER_SCC_REFUSED_PROMPT 4U    // ALERTS_5 SMART_CRUISE_CONTROL_CONDITIONS_NOT_MET
#define HYUNDAI_CLUSTER_SCC_HOLD_PROMPT 5U       // ALERTS_5 USE_SWITCH_OR_PEDAL_TO_ACCELERATE

// The wheel's touch sensor, HOD_FD_01_100ms (bus 0, 10 Hz): byte 0 CRC-8 (polynomial 0x1D, final XOR) of bytes 1-7, byte 1 bits 4-7
// a counter 0-14, byte 2 bits 0-2 HOD_Dir_Status: 0 no hand, 1-4 touch or grip, soft or strong. Read only, never sent.
#define HYUNDAI_HAND_ADDR 0x2AFU
#define HYUNDAI_HAND_LEN 8U
#define HYUNDAI_HAND_CRC_XOR 0x32U
#define HYUNDAI_HAND_MAX_COUNTER 14U
#define HYUNDAI_HAND_MAX_STATE 4U
#define HYUNDAI_HAND_FRAMES 3U                   // with a hand, in a row, before it counts
#define HYUNDAI_HAND_HOLD_FRAMES 5U              // without one before it is gone: a hand at rest drops out for a moment again and again
#define HYUNDAI_HAND_MAX_GAP_US 300000U          // three frames

static bool hyundai_canfd_cluster_blocked(void) {
  return safety.hyundai_cluster_copy_fresh > 0U;
}

static bool hyundai_canfd_hand_fresh(void) {
  return safety.hyundai_hand_started &&
         !hyundai_canfd_spas_expired(safety.hyundai_hand_ts, safety.hyundai_hand_tick, HYUNDAI_HAND_MAX_GAP_US);
}

// A bad frame, a counter that does not follow or a silence takes the hand away at once. Seen by the rx_tx hook as the camera's
// 0x161 is, not by an RX check: a missing or invalid sensor must not exit controls
static void hyundai_canfd_hand_rx(const CANPacket_t *msg) {
  const uint8_t counter = msg->data[1] >> 4;
  bool valid = GET_LEN(msg) == HYUNDAI_HAND_LEN;
  if (valid) {
    valid = hyundai_canfd_crc8(msg, HYUNDAI_HAND_CRC_XOR) == msg->data[0];
  }
  const uint8_t next = (safety.hyundai_hand_counter == HYUNDAI_HAND_MAX_COUNTER) ? 0U : (safety.hyundai_hand_counter + 1U);
  const bool follows = valid && hyundai_canfd_hand_fresh() && (counter == next);
  const uint8_t state = msg->data[2] & 0x7U;
  if (!follows) {
    safety.hyundai_hand = false;
    safety.hyundai_hand_run = 0U;
  }
  if ((state >= 1U) && (state <= HYUNDAI_HAND_MAX_STATE)) {
    safety.hyundai_hand_run = safety_min_uint8(safety.hyundai_hand_run + 1U, HYUNDAI_HAND_FRAMES);
    safety.hyundai_hand_off = 0U;
    safety.hyundai_hand = safety.hyundai_hand || (safety.hyundai_hand_run >= HYUNDAI_HAND_FRAMES);
  } else {
    safety.hyundai_hand_run = 0U;
    safety.hyundai_hand_off = safety_min_uint8(safety.hyundai_hand_off + 1U, HYUNDAI_HAND_HOLD_FRAMES + 1U);
    safety.hyundai_hand = safety.hyundai_hand && (safety.hyundai_hand_off <= HYUNDAI_HAND_HOLD_FRAMES);
  }
  safety.hyundai_hand_started = valid;
  safety.hyundai_hand_counter = counter;
  safety.hyundai_hand_ts = safety_ts;
  safety.hyundai_hand_tick = safety.safety_mode_cnt;
}

// a CCNC_0x161 field of up to 8 bits: DBC little-endian start bit, mask of its width (0x1F: 5 bits)
static uint8_t hyundai_canfd_cluster_field(const uint8_t *dat, uint32_t start, uint32_t mask) {
  const uint32_t byte = start / 8U;
  const uint32_t shift = start % 8U;
  uint32_t value = (uint32_t)dat[byte] >> shift;
  if ((shift > 0U) && (byte < (HYUNDAI_CLUSTER_LEN - 1U))) {
    value |= (uint32_t)dat[byte + 1U] << (8U - shift);
  }
  return (uint8_t)(value & mask);
}

// no collision icon or arrow (FCA, BCA, LCA) in a CCNC_0x161
static bool hyundai_canfd_cluster_collision_clear(const uint8_t *cam) {
  return (hyundai_canfd_cluster_field(cam, 24U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 27U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 42U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 51U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 54U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 57U, 0x7U) == 0U) &&
         (hyundai_canfd_cluster_field(cam, 60U, 0x7U) == 0U);
}

// an orange lane line in a CCNC_0x161
static bool hyundai_canfd_cluster_line_orange(const uint8_t *cam) {
  return (hyundai_canfd_cluster_field(cam, 80U, 0xFU) == HYUNDAI_CLUSTER_LANE_DEPARTURE) ||
         (hyundai_canfd_cluster_field(cam, 90U, 0xFU) == HYUNDAI_CLUSTER_LANE_DEPARTURE);
}

// the double chime as the camera's pausing LFA plays it: LKA_ICON gray, no orange line, no collision icon
static bool hyundai_canfd_cluster_pause_chime(const uint8_t *cam) {
  return (hyundai_canfd_cluster_field(cam, 172U, 0x7U) == HYUNDAI_CLUSTER_HANDS_OFF_CHIME) &&
         (hyundai_canfd_cluster_field(cam, 30U, 0x7U) == HYUNDAI_CLUSTER_LKA_GRAY) &&
         !hyundai_canfd_cluster_line_orange(cam) && hyundai_canfd_cluster_collision_clear(cam);
}

// the camera's latest 0x161 (gap: long after the one before): is it in the run of bare chimes straight after a red prompt
static void hyundai_canfd_chime_tail(bool gap) {
  const uint8_t *cam = safety.hyundai_cluster_cam;
  const uint8_t alerts_2 = hyundai_canfd_cluster_field(cam, 134U, 0x1FU);
  const uint8_t alerts_5 = hyundai_canfd_cluster_field(cam, 152U, 0x1FU);
  const uint8_t sounds_4 = hyundai_canfd_cluster_field(cam, 172U, 0x7U);
  const bool chime_alone = safety.hyundai_cluster_cam_valid && (hyundai_canfd_cluster_field(cam, 164U, 0xFU) == HYUNDAI_CLUSTER_RED_CHIME) &&
                           (hyundai_canfd_cluster_field(cam, 128U, 0x3FU) == 0U) && (hyundai_canfd_cluster_field(cam, 139U, 0x1FU) == 0U) &&
                           (hyundai_canfd_cluster_field(cam, 144U, 0xFFU) == 0U) &&
                           ((alerts_5 == 0U) || (alerts_5 == HYUNDAI_CLUSTER_SCC_HOLD_PROMPT)) &&
                           (hyundai_canfd_cluster_field(cam, 160U, 0xFU) == 0U) && (hyundai_canfd_cluster_field(cam, 168U, 0xFU) == 0U) &&
                           ((sounds_4 == 0U) || (sounds_4 == HYUNDAI_CLUSTER_HANDS_OFF_CHIME)) && hyundai_canfd_cluster_collision_clear(cam);
  const bool lane_departure = (sounds_4 != 0U) || hyundai_canfd_cluster_line_orange(cam);
  const bool tail = chime_alone && !gap && (alerts_2 == 0U) && (safety.hyundai_chime_frames > 0U);
  safety.hyundai_chime_tail = tail && !lane_departure;
  if (chime_alone && (alerts_2 == HYUNDAI_CLUSTER_HANDS_OFF_RED)) {
    safety.hyundai_chime_frames = HYUNDAI_CHIME_TAIL_FRAMES;
  } else if (tail) {
    safety.hyundai_chime_frames--;
  } else {
    safety.hyundai_chime_frames = 0U;
  }
}

// the camera's own 0x161 (bus 2). The fwd hook has already decided it on the state the frames before left
static void hyundai_canfd_cluster_rx(const CANPacket_t *msg) {
  const bool gap = hyundai_canfd_spas_expired(safety.hyundai_cluster_cam_ts, safety.hyundai_cluster_cam_tick, HYUNDAI_CHIME_MAX_GAP_US);
  safety.hyundai_cluster_cam_blocked = hyundai_canfd_cluster_blocked();
  if (safety.hyundai_cluster_copy_fresh > 0U) {
    safety.hyundai_cluster_copy_fresh--;
  }
  const bool valid = (GET_LEN(msg) == HYUNDAI_CLUSTER_LEN) &&
                     (hyundai_common_canfd_compute_checksum(msg) == hyundai_canfd_get_checksum(msg));
  for (uint32_t i = 0U; i < HYUNDAI_CLUSTER_LEN; i++) {
    safety.hyundai_cluster_cam[i] = msg->data[i];
  }
  safety.hyundai_cluster_cam_valid = valid;
  safety.hyundai_cluster_cam_copied = false;
  safety.hyundai_cluster_cam_ts = safety_ts;
  safety.hyundai_cluster_cam_tick = safety.safety_mode_cnt;
  hyundai_canfd_chime_tail(gap);
}

// a color the copy may show: the camera's own, standby while MAIN is on, engaged while controls are allowed (main_on and
// controls: the state the copy is checked under)
static bool hyundai_canfd_cluster_color_ok(uint8_t value, uint8_t camera, uint8_t engaged, bool main_on, bool controls) {
  return (value == camera) || ((value == HYUNDAI_CLUSTER_STANDBY) && main_on) || ((value == engaged) && controls);
}

// the prompts a copy may hide (0 in place of the camera's value, controls allowed; see the cluster copy above)
static bool hyundai_canfd_cluster_prompts_violation(const uint8_t *dat, const uint8_t *cam, bool controls) {
  const uint8_t alerts_1 = hyundai_canfd_cluster_field(cam, 128U, 0x3FU);
  const uint8_t alerts_2 = hyundai_canfd_cluster_field(dat, 134U, 0x1FU);
  const uint8_t cam_alerts_2 = hyundai_canfd_cluster_field(cam, 134U, 0x1FU);
  const uint8_t alerts_3 = hyundai_canfd_cluster_field(cam, 139U, 0x1FU);
  const uint8_t alerts_4 = hyundai_canfd_cluster_field(cam, 144U, 0xFFU);
  const uint8_t alerts_5 = hyundai_canfd_cluster_field(dat, 152U, 0x1FU);
  const uint8_t cam_alerts_5 = hyundai_canfd_cluster_field(cam, 152U, 0x1FU);
  const uint8_t sounds_2 = hyundai_canfd_cluster_field(dat, 164U, 0xFU);
  const uint8_t cam_sounds_2 = hyundai_canfd_cluster_field(cam, 164U, 0xFU);
  const uint8_t sounds_4 = hyundai_canfd_cluster_field(dat, 172U, 0x7U);
  const uint8_t cam_sounds_4 = hyundai_canfd_cluster_field(cam, 172U, 0x7U);

  const bool hands_off = (cam_alerts_2 == HYUNDAI_CLUSTER_HANDS_OFF) || (cam_alerts_2 == HYUNDAI_CLUSTER_HANDS_OFF_RED);
  const bool alerts_2_hidden = controls && hands_off && (alerts_2 == 0U);
  const bool only_hands_off = (alerts_1 == 0U) && (alerts_3 == 0U) && (alerts_4 == 0U) && (cam_alerts_5 == 0U) &&
                              ((cam_alerts_2 == 0U) || hands_off);
  const bool pause_chime = hyundai_canfd_cluster_pause_chime(cam);
  const bool sounds_4_hidden = controls && only_hands_off && pause_chime && (sounds_4 == 0U);
  const uint8_t sounds_1 = hyundai_canfd_cluster_field(cam, 160U, 0xFU);
  const uint8_t sounds_3 = hyundai_canfd_cluster_field(cam, 168U, 0xFU);
  const bool collision_clear = hyundai_canfd_cluster_collision_clear(cam);
  const bool alerts_5_cleared = controls && safety_setup.hyundai_longitudinal && (alerts_5 == 0U);
  const bool scc_hold_hidden = alerts_5_cleared && (cam_alerts_5 == HYUNDAI_CLUSTER_SCC_HOLD_PROMPT);
  const bool scc_refused_hidden = alerts_5_cleared && (cam_alerts_5 == HYUNDAI_CLUSTER_SCC_REFUSED_PROMPT);
  const bool other_alerts_clear = (alerts_1 == 0U) && (alerts_3 == 0U) && (alerts_4 == 0U);
  const bool red_chime_only = other_alerts_clear && ((cam_alerts_5 == 0U) || scc_hold_hidden);
  const bool sounds_2_hidden = alerts_2_hidden && (cam_alerts_2 == HYUNDAI_CLUSTER_HANDS_OFF_RED) &&
                               red_chime_only && collision_clear && (cam_sounds_2 == HYUNDAI_CLUSTER_RED_CHIME) && (sounds_2 == 0U);
  // the same chime after its text: hyundai_chime_tail knows the frame, a hold prompt in it has to go too
  const bool hand = safety.hyundai_hand && hyundai_canfd_hand_fresh();
  const bool chime_tail_hidden = controls && safety.hyundai_chime_tail && ((cam_alerts_5 == 0U) || scc_hold_hidden) &&
                                 (hand || safety_setup.hyundai_canfd_watched_chime) && (sounds_2 == 0U);

  // the camera's LFA cancel or HDA off: its text and beep are gone from the copy, and the frame says nothing else. A double chime
  // goes with the first only
  const bool lfa_cancel = (cam_alerts_2 == HYUNDAI_CLUSTER_LFA_CANCEL) && (safety.hyundai_lfa_cancel_fresh > 0U);
  const bool hda_off = safety_setup.hyundai_canfd_hide_hda_off && (cam_alerts_2 == HYUNDAI_CLUSTER_HDA_OFF) &&
                       (safety.hyundai_hda_off_fresh > 0U);
  const bool alerts_5_beside = (cam_alerts_5 == 0U) || scc_hold_hidden ||
                               (hda_off && (cam_alerts_5 == HYUNDAI_CLUSTER_NO_GRASP_PROMPT));
  const bool nothing_else = (sounds_1 == 0U) && (sounds_3 == 0U) && other_alerts_clear && alerts_5_beside && collision_clear;
  const bool lfa_cancel_hidden = controls && (lfa_cancel || hda_off) && nothing_else &&
                                 (cam_sounds_2 == HYUNDAI_CLUSTER_LFA_CANCEL_BEEP) &&
                                 ((cam_sounds_4 == 0U) || (lfa_cancel && pause_chime)) && (alerts_2 == 0U) && (sounds_2 == 0U) && (sounds_4 == 0U);
  const bool press_ok_hidden = controls && safety_setup.hyundai_canfd_hide_press_ok && (cam_alerts_2 == HYUNDAI_CLUSTER_PRESS_OK) &&
                               (safety.hyundai_hda_off_fresh > 0U) && nothing_else && (cam_sounds_2 == 0U) &&
                               (cam_sounds_4 == 0U) && (alerts_2 == 0U);

  return ((sounds_2 != cam_sounds_2) && !sounds_2_hidden && !chime_tail_hidden && !lfa_cancel_hidden) ||
         ((alerts_2 != cam_alerts_2) && !alerts_2_hidden && !lfa_cancel_hidden && !press_ok_hidden) ||
         ((sounds_4 != cam_sounds_4) && !sounds_4_hidden && !lfa_cancel_hidden) ||
         ((alerts_5 != cam_alerts_5) && !scc_hold_hidden && !scc_refused_hidden);
}

// Lead display smoothing (safety_setup.hyundai_canfd_lead_smooth, opt-in, with the 0x162 replacement below). The camera drops
// and picks up a lead for a fraction of a second at a time, and the car ahead blinks on the cluster. With it the panda's own
// 0x162 replacement shows a new lead once it has been there for HYUNDAI_LEAD_SHOW_US and keeps a lost one, where it was
// last seen, for less than HYUNDAI_LEAD_HOLD_US; if it is back on the next frame it just stays. It is display only: nothing that drives the car reads these frames. A lead nearer
// than HYUNDAI_LEAD_NEAR_DM or one second of travel shows at once. While the camera warns of anything, reports a fault, or
// its frames stop, both cluster frames show the camera's lead as it is, at once, and the times start over.
// 0x161 carries the same lead (DISTANCE_LEAD, the camera's LEAD code) beside the gap: its copy may show the camera's own or
// the one 0x162 shows now or showed a frame ago: openpilot builds the copy from the frames it has read so far, and a refused
// copy would cost the cluster the whole frame. So this one icon can follow a near lead or a fault in 0x162 one 0x162 frame
// (normally 50 ms) late; the car ahead itself is in 0x162. A warning in the copied 0x161 allows only the camera's own
// (and the cruise icon's 1 or 2 over its 0).
#define HYUNDAI_LEAD_SHOW_US 500000U
#define HYUNDAI_LEAD_HOLD_US 1000000U
#define HYUNDAI_LEAD_NEAR_DM 150U       // 15 m
#define HYUNDAI_LEAD_MAX_GAP_US 150000U  // between camera frames (three periods)
#define HYUNDAI_LEAD_NO_DISTANCE 2046U  // LEAD_DISTANCE as the camera sends it without a lead

// a prompt, warning, chime or collision icon in the camera's 0x161. Two are not: ALERTS_2 1 (keep hands on the wheel) and
// ALERTS_5 5 (use the switch or pedal to accelerate) are about the camera's own LFA and SCC, last for minutes under openpilot
// and are the ones its copy may hide
static bool hyundai_canfd_lead_warning(const uint8_t *cam) {
  const uint8_t alerts_2 = hyundai_canfd_cluster_field(cam, 134U, 0x1FU);
  const uint8_t alerts_5 = hyundai_canfd_cluster_field(cam, 152U, 0x1FU);
  bool warning = ((alerts_2 != 0U) && (alerts_2 != HYUNDAI_CLUSTER_HANDS_OFF)) ||
                 ((alerts_5 != 0U) && (alerts_5 != HYUNDAI_CLUSTER_SCC_HOLD_PROMPT));
  // FCA_ICON, FCA_ALT_ICON, FCA_IMAGE, BCA_LEFT, BCA_RIGHT, LCA_LEFT_ARROW, LCA_RIGHT_ARROW, ALERTS_1, ALERTS_3, ALERTS_4, SOUNDS_1 - SOUNDS_4, DAW_ICON
  static const uint8_t starts[] = {24U, 27U, 42U, 51U, 54U, 57U, 60U, 128U, 139U, 144U, 160U, 164U, 168U, 172U, 240U};
  static const uint8_t masks[] = {0x7U, 0x7U, 0x7U, 0x7U, 0x7U, 0x7U, 0x7U, 0x3FU, 0x1FU, 0xFFU, 0xFU, 0xFU, 0xFU, 0x7U, 0x7U};
  for (uint32_t i = 0U; i < sizeof(starts); i++) {
    warning = warning || (hyundai_canfd_cluster_field(cam, starts[i], masks[i]) != 0U);
  }
  return warning;
}

// the camera's 0x162 shake (VIBRATE) or a fault (FAULT_FSS - FAULT_ESS, bits 213-251)
static bool hyundai_canfd_lead_fault(const uint8_t *dat) {
  return ((dat[6] & 0x70U) != 0U) || ((dat[26] & 0xE0U) != 0U) || (dat[27] != 0U) || (dat[28] != 0U) || (dat[29] != 0U) ||
         (dat[30] != 0U) || ((dat[31] & 0xFU) != 0U);
}

// one valid 0x162 of the camera (cam, as received): what the cluster shows of its lead, written to dat, its replacement with
// the glyphs converted. Called before the time of the last one (hyundai_cluster_cars_rx_ts) moves on
static void hyundai_canfd_lead_smooth(const uint8_t *cam, uint8_t *dat) {
  const uint8_t code = cam[8] & 0x1FU;
  const bool lead = code != 0U;
  const uint32_t distance = ((uint32_t)cam[8] >> 5) | ((uint32_t)cam[9] << 3);  // 0.1 m
  const bool gap = !safety.hyundai_lead_started ||
                   hyundai_canfd_spas_expired(safety.hyundai_cluster_cars_rx_ts, safety.hyundai_cluster_cars_rx_tick, HYUNDAI_LEAD_MAX_GAP_US);
  const bool cluster_ok = safety.hyundai_cluster_cam_valid &&
                          !hyundai_canfd_spas_expired(safety.hyundai_cluster_cam_ts, safety.hyundai_cluster_cam_tick, HYUNDAI_LEAD_MAX_GAP_US);
  const bool raw = gap || !cluster_ok || hyundai_canfd_lead_warning(safety.hyundai_cluster_cam) || hyundai_canfd_lead_fault(cam);

  safety.hyundai_lead_started = true;
  if (lead) {
    // speed in mm/s, distance in 0.1 m: within one second of travel
    const bool near = (distance < HYUNDAI_LEAD_NEAR_DM) || (((int)distance * 100) < safety.vehicle_speed.max);
    if (raw || !safety.hyundai_lead_present) {
      safety.hyundai_lead_first_ts = safety_ts;
      safety.hyundai_lead_first_tick = safety.safety_mode_cnt;
    }
    safety.hyundai_lead_seen_ts = safety_ts;
    safety.hyundai_lead_seen_tick = safety.safety_mode_cnt;
    safety.hyundai_lead_shown = safety.hyundai_lead_shown || near ||
                                hyundai_canfd_spas_expired(safety.hyundai_lead_first_ts, safety.hyundai_lead_first_tick, HYUNDAI_LEAD_SHOW_US);
  } else {
    safety.hyundai_lead_shown = safety.hyundai_lead_shown &&
                                !hyundai_canfd_spas_expired(safety.hyundai_lead_seen_ts, safety.hyundai_lead_seen_tick, HYUNDAI_LEAD_HOLD_US);
  }
  safety.hyundai_lead_present = lead;
  if (raw) {
    safety.hyundai_lead_shown = lead;
  }

  uint8_t shown_code = 0U;
  if (lead) {
    shown_code = safety.hyundai_lead_shown ? code : 0U;
    for (uint32_t i = 0U; i < sizeof(safety.hyundai_lead_last); i++) {
      safety.hyundai_lead_last[i] = dat[8U + i];
    }
    if (!safety.hyundai_lead_shown) {
      dat[8] = (uint8_t)((HYUNDAI_LEAD_NO_DISTANCE & 0x7U) << 5);
      dat[9] = (uint8_t)(HYUNDAI_LEAD_NO_DISTANCE >> 3);
      dat[10] &= 0x80U;  // LEAD_LATERAL 0
    }
  } else if (safety.hyundai_lead_shown) {
    shown_code = safety.hyundai_lead_code;
    dat[8] = safety.hyundai_lead_last[0];
    dat[9] = safety.hyundai_lead_last[1];
    dat[10] = (dat[10] & 0x80U) | (safety.hyundai_lead_last[2] & 0x7FU);
  } else {
    // no lead and none held: the camera's frame as it is
  }
  safety.hyundai_lead_code_prev = safety.hyundai_lead_code;
  safety.hyundai_lead_code = shown_code;
}

// DISTANCE_LEAD of a 0x161 copy: the camera's, or the smoothed lead while the camera shows no warning and its 0x162 is recent
static bool hyundai_canfd_lead_code_ok(uint8_t value, uint8_t camera) {
  const bool smoothed = safety_setup.hyundai_canfd_lead_smooth && safety.hyundai_lead_started &&
                        ((value == safety.hyundai_lead_code) || (value == safety.hyundai_lead_code_prev)) &&
                        !hyundai_canfd_spas_expired(safety.hyundai_cluster_cars_rx_ts, safety.hyundai_cluster_cars_rx_tick,
                                                    HYUNDAI_LEAD_MAX_GAP_US) &&
                        !hyundai_canfd_lead_warning(safety.hyundai_cluster_cam);
  return (value == camera) || smoothed;
}

// LCA_LEFT_ICON / LCA_RIGHT_ICON of a 0x161 copy: the camera's, or with the lane change icon opt-in and controls allowed 1 GRAY
// or 2 GREEN. Checked with the bit above each icon, which stays the camera's: while the camera sets it that side stays the
// camera's too, so no copy makes a 9 or 10 of it. Its lane change arrows, alerts and sounds are other fields and stay the camera's.
static bool hyundai_canfd_lca_icon_ok(uint8_t value, uint8_t camera, bool controls) {
  return (value == camera) || (safety_setup.hyundai_canfd_lca_icon && controls &&
                               ((value == HYUNDAI_CLUSTER_LCA_GRAY) || (value == HYUNDAI_CLUSTER_LCA_GREEN)));
}

// DISTANCE_CAR / DISTANCE_LEAD of a 0x161 copy, which the camera hides while its MAIN is off: shown in place of its 0 only
static bool hyundai_canfd_cruise_icon_ok(uint8_t value, uint8_t camera, bool driver_main) {
  return (value == camera) || (driver_main && (camera == 0U) &&
                               ((value == HYUNDAI_CLUSTER_ICON_GRAY) || (value == HYUNDAI_CLUSTER_ICON_WHITE)));
}

// main_on, controls and driver_main: the state the copy is checked under
static bool hyundai_canfd_cluster_copy_violation(const CANPacket_t *msg, bool main_on, bool controls, bool driver_main) {
  const uint8_t *cam = safety.hyundai_cluster_cam;
  bool violation = !safety.hyundai_cluster_cam_valid || safety.hyundai_cluster_cam_copied ||
                   hyundai_canfd_spas_expired(safety.hyundai_cluster_cam_ts, safety.hyundai_cluster_cam_tick,
                                              HYUNDAI_CLUSTER_COPY_MAX_AGE_US) ||
                   (hyundai_common_canfd_compute_checksum(msg) != hyundai_canfd_get_checksum(msg));

  // bits that stay the camera's, by byte: all but the checksum (bytes 0-1), the prompts checked below (ALERTS_2: byte 16 bits
  // 6-7 and byte 17 bits 0-2; ALERTS_5: byte 19 bits 0-4; SOUNDS_2: byte 20 bits 4-7; SOUNDS_4: byte 21 bits 4-6), LFA_ICON (byte 28 bits 0-2; bit 3,
  // 227, stays the camera's), LCA_LEFT_ICON (byte 28 bits 4-6), LCA_RIGHT_ICON (byte 29 bits 0-2), DISTANCE_LEAD (byte 23
  // bits 0-4) and, with openpilot longitudinal only, DISTANCE_CAR (byte 23 bits 5-7), SETSPEED_HUD (byte 22 bits 5-7), SETSPEED_SPEED (byte
  // 25), DISTANCE and DISTANCE_SPACING (byte 24, constrained below) and SETSPEED (byte 26 bits 0-3)
  static const uint8_t keep_long[HYUNDAI_CLUSTER_LEN] = {
    0x00U, 0x00U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0x3FU, 0xF8U, 0xFFU, 0xE0U, 0x0FU, 0x8FU, 0x1FU, 0x00U, 0x00U, 0x00U, 0xF0U, 0xFFU, 0x88U, 0xF8U, 0xFFU, 0xFFU,
  };
  static const uint8_t keep_stock_long[HYUNDAI_CLUSTER_LEN] = {
    0x00U, 0x00U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0x3FU, 0xF8U, 0xFFU, 0xE0U, 0x0FU, 0x8FU, 0xFFU, 0xE0U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x88U, 0xF8U, 0xFFU, 0xFFU,
  };
  const uint8_t *keep = safety_setup.hyundai_longitudinal ? keep_long : keep_stock_long;
  for (uint32_t i = 0U; i < HYUNDAI_CLUSTER_LEN; i++) {
    violation = violation || ((msg->data[i] & keep[i]) != (cam[i] & keep[i]));
  }
  // The original byte is always valid. Only allow 1-3 HUD bars with ccNC spacing 3.
  const uint8_t gap = msg->data[24];
  violation = violation || ((gap != cam[24]) && (gap != 0x13U) && (gap != 0x23U) && (gap != 0x33U));
  violation = violation || hyundai_canfd_cluster_prompts_violation(msg->data, cam, controls);
  const uint8_t lead = msg->data[23] & 0x1FU;
  const uint8_t cam_lead = cam[23] & 0x1FU;
  violation = violation || !(hyundai_canfd_lead_code_ok(lead, cam_lead) || hyundai_canfd_cruise_icon_ok(lead, cam_lead, driver_main));
  violation = violation || !hyundai_canfd_cruise_icon_ok(msg->data[23] >> 5, cam[23] >> 5, driver_main);
  violation = violation || !hyundai_canfd_lca_icon_ok(msg->data[28] >> 4, cam[28] >> 4, controls);
  violation = violation || !hyundai_canfd_lca_icon_ok(msg->data[29] & 0xFU, cam[29] & 0xFU, controls);
  // stock longitudinal: only while controls are allowed (see the cluster copy above)
  violation = violation || (!safety_setup.hyundai_longitudinal && !controls);

  // with the stock SCC set speed and colors are masked above (equal to the camera's, so the checks below pass for them),
  // and LFA_ICON has no standby gray: the camera's or green
  const bool lfa_standby = main_on && safety_setup.hyundai_longitudinal;
  const uint8_t setspeed = msg->data[26] & 0xFU;
  violation = violation || !hyundai_canfd_cluster_color_ok(setspeed, cam[26] & 0xFU, HYUNDAI_CLUSTER_ENGAGED, main_on, controls);
  violation = violation || !hyundai_canfd_cluster_color_ok(msg->data[22] >> 5, cam[22] >> 5, HYUNDAI_CLUSTER_ENGAGED, main_on,
                                                           controls);
  violation = violation || !hyundai_canfd_cluster_color_ok(msg->data[28] & 0x7U, cam[28] & 0x7U, HYUNDAI_CLUSTER_LFA_ACTIVE,
                                                           lfa_standby, controls);

  // openpilot's set speed only beside openpilot's cruise state
  const bool openpilot_state = ((setspeed == HYUNDAI_CLUSTER_STANDBY) && main_on) ||
                               ((setspeed == HYUNDAI_CLUSTER_ENGAGED) && controls);
  violation = violation || ((msg->data[25] != cam[25]) && !openpilot_state);
  return violation;
}

// The car ahead on the cluster with the camera's MAIN off (safety_setup.hyundai_canfd_big_lead, opt-in): the camera then sends LEAD 0
// beside a real distance, and the cluster draws nothing. While controls last on the driver's SET / RES press the car is drawn
// there (4, the big one), unless the frame carries a fault or a shake. Display only, as the smoothing above
#define HYUNDAI_LEAD_BIG 4U
static void hyundai_canfd_big_lead(uint8_t *dat) {
  const uint32_t distance = ((uint32_t)dat[8] >> 5) | ((uint32_t)dat[9] << 3);  // 0.1 m
  if (safety.hyundai_driver_main && ((dat[8] & 0x1FU) == 0U) && (distance > 0U) && (distance < HYUNDAI_LEAD_NO_DISTANCE) &&
      !hyundai_canfd_lead_fault(dat)) {
    dat[8] |= HYUNDAI_LEAD_BIG;
  }
}

#define HYUNDAI_CLUSTER_CARS_ADDR 0x162U
#define HYUNDAI_CLUSTER_CARS_HOST_MAX_AGE_US 150000U

static void hyundai_canfd_cluster_cars_corner(uint8_t *byte, uint32_t shift, bool has_distance) {
  const uint8_t code = (*byte >> shift) & 0x1FU;
  if (has_distance || (code == 1U) || (code == 2U)) {
    *byte = (uint8_t)((*byte & ~(0x1FU << shift)) | (3U << shift));
  }
}

// Carrot's RX-paced replacement, with the glyphs derived from this camera frame so a stale host body cannot hide faults.
static void hyundai_canfd_cluster_cars_prepare(const CANPacket_t *msg, CANPacket_t *to_send) {
  *to_send = *msg;
  to_send->bus = 0U;
  uint8_t *dat = to_send->data;
  const uint8_t front = dat[8] & 0x1FU;
  if ((front == 1U) || (front == 2U)) {
    dat[8] = (dat[8] & 0xE0U) | (uint8_t)(front + 2U);
  }
  hyundai_canfd_cluster_cars_corner(&dat[14], 0U, ((dat[14] & 0xE0U) != 0U) || (dat[15] != 0U));
  hyundai_canfd_cluster_cars_corner(&dat[17], 0U, ((dat[17] & 0xE0U) != 0U) || (dat[18] != 0U));
  hyundai_canfd_cluster_cars_corner(&dat[20], 3U, dat[21] != 0U);
  hyundai_canfd_cluster_cars_corner(&dat[24], 0U, ((dat[24] & 0xE0U) != 0U) || ((dat[25] & 0x1FU) != 0U));
  const uint32_t checksum = hyundai_common_canfd_compute_checksum(to_send);
  dat[0] = (uint8_t)(checksum & 0xFFU);
  dat[1] = (uint8_t)(checksum >> 8);
  for (uint32_t i = 0U; i < HYUNDAI_CLUSTER_LEN; i++) {
    safety.hyundai_cluster_cars_expected[i] = dat[i];
  }
  // only in the frame the panda sends: openpilot's, which authorizes it, stays the plain conversion
  if (safety_setup.hyundai_canfd_lead_smooth) {
    hyundai_canfd_lead_smooth(msg->data, dat);
  }
  if (safety_setup.hyundai_canfd_big_lead) {
    hyundai_canfd_big_lead(dat);
  }
  if (safety_setup.hyundai_canfd_lead_smooth || safety_setup.hyundai_canfd_big_lead) {
    const uint32_t sent_checksum = hyundai_common_canfd_compute_checksum(to_send);
    dat[0] = (uint8_t)(sent_checksum & 0xFFU);
    dat[1] = (uint8_t)(sent_checksum >> 8);
  }
  safety.hyundai_cluster_cars_rx_ts = safety_ts;
  safety.hyundai_cluster_cars_rx_tick = safety.safety_mode_cnt;
  safety.hyundai_cluster_cars_armed = safety.hyundai_cluster_cars_armed &&
    !hyundai_canfd_spas_expired(safety.hyundai_cluster_cars_tx_ts, safety.hyundai_cluster_cars_tx_tick, HYUNDAI_CLUSTER_CARS_HOST_MAX_AGE_US);
}

static bool hyundai_canfd_cluster_cars_rx(const CANPacket_t *msg, CANPacket_t *to_send) {
  const bool valid = (GET_LEN(msg) == HYUNDAI_CLUSTER_LEN) && (msg->extended == 0U) &&
                     (hyundai_common_canfd_compute_checksum(msg) == hyundai_canfd_get_checksum(msg));
  safety.hyundai_cluster_cars_pending = valid;
  if (!valid) {
    safety.hyundai_cluster_cars_armed = false;
    safety.hyundai_lead_started = false;
  } else {
    hyundai_canfd_cluster_cars_prepare(msg, to_send);
  }
  return safety.hyundai_cluster_cars_armed;
}

static bool hyundai_canfd_cluster_cars_tx(const CANPacket_t *msg) {
  bool valid = safety_setup.hyundai_canfd_cluster_cars && safety.hyundai_cluster_cars_pending && (msg->extended == 0U) &&
    !hyundai_canfd_spas_expired(safety.hyundai_cluster_cars_rx_ts, safety.hyundai_cluster_cars_rx_tick, HYUNDAI_CLUSTER_COPY_MAX_AGE_US);
  for (uint32_t i = 0U; i < HYUNDAI_CLUSTER_LEN; i++) {
    valid = valid && (msg->data[i] == safety.hyundai_cluster_cars_expected[i]);
  }
  if (valid) {
    safety.hyundai_cluster_cars_pending = false;
    safety.hyundai_cluster_cars_armed = true;
    safety.hyundai_cluster_cars_tx_ts = safety_ts;
    safety.hyundai_cluster_cars_tx_tick = safety.safety_mode_cnt;
  }
  return valid;
}

static bool hyundai_canfd_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool send = false;
  if (safety_setup.hyundai_canfd_cluster_cars && msg_matches(msg, HYUNDAI_CLUSTER_CARS_ADDR, 2U)) {
    send = hyundai_canfd_cluster_cars_rx(msg, to_send);
  } else if (safety_setup.hyundai_canfd_hda_main && msg_matches(msg, HYUNDAI_BUTTONS_ADDR, 0U)) {
    send = hyundai_canfd_press_rx(msg, to_send);
  } else {
    if (safety_setup.hyundai_canfd_hda_main && msg_matches(msg, HYUNDAI_CAMERA_LFA_ADDR, 2U)) {
      hyundai_canfd_camera_lfa_rx(msg);
    }
    if (safety_setup.hyundai_canfd_cluster_copy && msg_matches(msg, HYUNDAI_CLUSTER_ADDR, 2U)) {
      hyundai_canfd_cluster_rx(msg);
    }
    if (safety_setup.hyundai_canfd_cluster_copy && msg_matches(msg, HYUNDAI_HAND_ADDR, 0U)) {
      hyundai_canfd_hand_rx(msg);
    }
    if (safety_setup.hyundai_canfd_spas_piggyback) {
      hyundai_canfd_spas_expire();
    }
    if (safety_setup.hyundai_canfd_spas_piggyback && msg_matches(msg, HYUNDAI_SPAS2_ADDR, 0U)) {
      const bool valid = (GET_LEN(msg) == HYUNDAI_SPAS2_LEN) && hyundai_canfd_spas_checksum_valid(msg);
      if (valid) {
        const bool advancing = (safety.hyundai_spas_stock_run > 0U) &&
                               (msg->data[2] == (uint8_t)(safety.hyundai_spas_stock_counter + 1U));
        safety.hyundai_spas_stock_run = advancing ? safety_min_uint8(safety.hyundai_spas_stock_run + 1U, (uint8_t)HYUNDAI_SPAS_STOCK_RUN) : 1U;
        safety.hyundai_spas_stock_counter = msg->data[2];
        safety.hyundai_spas_stock_ts = safety_ts;
        safety.hyundai_spas_stock_tick = safety.safety_mode_cnt;
      } else {
        safety.hyundai_spas_stock_run = 0U;
      }

      if (safety.hyundai_spas_request != 0U) {
        // byte 3 0x01 and byte 7 0: no parking function active (E0: PDW / park view changes both)
        const bool idle = (msg->data[3] == 0x01U) && (msg->data[7] == 0U) && (hyundai_canfd_spas_blinker(msg) == 0U);
        if (valid && (safety.hyundai_spas_stock_run >= HYUNDAI_SPAS_STOCK_RUN) && idle) {
          *to_send = *msg;
          to_send->returned = 0U;
          to_send->rejected = 0U;
          to_send->data[2] = (uint8_t)(msg->data[2] + 1U);
          to_send->data[16] = (uint8_t)((msg->data[16] & 0x1FU) | (uint8_t)((uint32_t)safety.hyundai_spas_request << 5U));
          const uint32_t checksum = hyundai_common_canfd_compute_checksum(to_send);
          to_send->data[0] = (uint8_t)(checksum & 0xFFU);
          to_send->data[1] = (uint8_t)(checksum >> 8);
          send = true;
        }
        safety.hyundai_spas_request = 0U;  // one request, at most one frame
      }
    }
  }
  return send;
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;

  // steering
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (msg->addr == steer_addr) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    if (safety_setup.hyundai_canfd_angle_steering) {
      // angle cars steer on LFA_ALT: their LFA requests nothing, whatever the torque value. ActToiSta (bits 52-53) is 0:
      // not 1 "Activate TOI", 2 "Reserved" or 3 "Error indicator". Bits 76-77 (LKAS_ANGLE_ACTIVE in the oniqpilot fork's
      // DBC) are not 2 and byte 12 (its LKAS_ANGLE_MAX_TORQUE) is zero.
      const uint8_t act_toi_sta = (msg->data[6] >> 4) & 0x3U;
      if ((act_toi_sta != 0U) || (((msg->data[9] >> 4) & 0x3U) == 2U) || (msg->data[12] != 0U)) {
        tx = false;
      }
    } else {
      if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
        tx = false;
      }
    }
  }

  // angle steering
  if (msg->addr == 0xcbU) {
    if (hyundai_canfd_lfa_alt_violation(msg)) {
      tx = false;
    } else if ((msg->data[3] >> 4) == HYUNDAI_MDPS_LV2_ACTIVE) {
      // openpilot is steering: the real MDPS is about to report ACTIVE, so keep it from the camera even if copies lapse
      if (safety.hyundai_lfa_cancel_fresh < HYUNDAI_LFA_CANCEL_STEER_FRAMES) {
        safety.hyundai_lfa_cancel_fresh = HYUNDAI_LFA_CANCEL_STEER_FRAMES;  // never shortens a stop's window
      }
      safety.hyundai_hda_off_fresh = HYUNDAI_LFA_CANCEL_STEER_FRAMES;
      safety.hyundai_op_lfa_active = HYUNDAI_OP_LFA_ACTIVE_FRAMES;  // aged out by real MDPS frames only, never cleared here
    } else {
      // not steering: the guard ages out by itself
    }
  }

  // the MDPS copy to the camera (allowed on bus 2 in angle mode only)
  if (msg->addr == 0xeaU) {
    if (hyundai_canfd_mdps_copy_violation(msg)) {
      tx = false;
    } else {
      safety.hyundai_mdps_tx_since_rx = safety_min_uint8(safety.hyundai_mdps_tx_since_rx + 1U, 255U);
      safety.hyundai_mdps_rx_since_copy = 0U;  // a copy reached the camera: keep blocking the real MDPS from it
    }
  }

  if (msg->addr == 0x4B9U) {
    const uint64_t payload = GET_BYTES_64_LE(msg, 0, 8);
    if ((msg->extended != 0U) || ((payload != 0x000130328A800000ULL) && (payload != 0xFFFFFFFFFFFFFFFFULL))) {
      tx = false;
    }
  }

  if (msg->addr == HYUNDAI_CLUSTER_CARS_ADDR) {
    tx = hyundai_canfd_cluster_cars_tx(msg) && tx;
  }

  // the cluster display copy (allowed on bus 0 with angle steering only)
  if (msg->addr == HYUNDAI_CLUSTER_ADDR) {
    const bool main_on = hyundai_canfd_main_on();
    const bool now_ok = !hyundai_canfd_cluster_copy_violation(msg, main_on, safety.controls_allowed, safety.hyundai_driver_main);
    // a blocked frame's copy may show the state the last accepted copy was checked under (see the cluster copy above)
    const bool grace_ok = !now_ok && safety.hyundai_cluster_cam_blocked &&
                          !hyundai_canfd_cluster_copy_violation(msg, safety.hyundai_cluster_prev_main || main_on,
                                                                safety.hyundai_cluster_prev_controls || safety.controls_allowed,
                                                                safety.hyundai_cluster_prev_driver_main);
    if (now_ok || grace_ok) {
      safety.hyundai_cluster_cam_copied = true;
      safety.hyundai_cluster_copy_fresh = now_ok ? HYUNDAI_CLUSTER_UNBLOCK_FRAMES : 0U;
      safety.hyundai_cluster_prev_main = main_on;
      safety.hyundai_cluster_prev_controls = safety.controls_allowed;
      safety.hyundai_cluster_prev_driver_main = safety.hyundai_driver_main;
    } else {
      tx = false;
    }
  }

  // SPAS2 blinker request (allowed on bus 0 with the piggyback only, held: hyundai_canfd_rx_tx_hook sends it)
  if (safety_setup.hyundai_canfd_spas_piggyback) {
    hyundai_canfd_spas_expire();
  }
  if (msg->addr == HYUNDAI_SPAS2_ADDR) {
    if (hyundai_canfd_spas_request_violation(msg)) {
      tx = false;
    } else {
      safety.hyundai_spas_request = hyundai_canfd_spas_blinker(msg);
      safety.hyundai_spas_request_ts = safety_ts;
      safety.hyundai_spas_request_tick = safety.safety_mode_cnt;
    }
  }

  // cruise buttons check
  if (msg->addr == 0x1cfU) {
    uint8_t button = msg->data[2] & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);

    // another button beside it would be pressed as well: the camera's MAIN, for one
    const bool alone = (msg->data[2] & HYUNDAI_BUTTONS_OTHER) == 0U;
    const bool press = alone && ((is_cancel && safety.cruise_engaged_prev) || (is_resume && safety.controls_allowed));
    // on bus 0 of the camera-SCC harness only openpilot's request for the camera's MAIN, which is not sent there
    const bool request = safety_setup.hyundai_camera_main_gate && (msg->bus == 0U);
    const bool allowed = request ? hyundai_canfd_main_request(msg) : press;
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((safety_setup.hyundai_canfd_lka_steer_msg && (msg->addr == 0x730U)) || (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U))) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = raw_violation || val_violation;

      // angle steering: the accel check passes an engaged ACCMode with aReq 0 whatever the controls state, so the ESC could
      // see openpilot "engaged" while the panda is not. Only ACCMode 0 without controls. controls_allowed, not
      // longitudinal_allowed: openpilot sends ACCMode 2 (override) while the driver's gas holds the accel at 0
      const uint8_t long_acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (safety_setup.hyundai_canfd_angle_steering && !safety.controls_allowed && (long_acc_mode != 0U)) {
        violation = true;
      }
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_CANFD_ANGLE_STEERING = 1024;
  const uint16_t HYUNDAI_PARAM_CANFD_SPAS_PIGGYBACK = 8192;
  const uint16_t HYUNDAI_PARAM_CANFD_CLUSTER_CARS = 16384;
  // opt-ins without a free param bit, in the alternative experience (set before the mode)
  const int HYUNDAI_ALT_EXP_STANDSTILL_ENGAGE = 256;
  const int HYUNDAI_ALT_EXP_LEAD_SMOOTH = 512;
  const int HYUNDAI_ALT_EXP_LCA_ICON = 1024;
  const int HYUNDAI_ALT_EXP_WATCHED_CHIME = 2048;
  const int HYUNDAI_ALT_EXP_HDA_MAIN = 4096;
  const int HYUNDAI_ALT_EXP_HIDE_HDA_OFF = 8192;
  const int HYUNDAI_ALT_EXP_HIDE_PRESS_OK = 16384;
  const int HYUNDAI_ALT_EXP_BIG_LEAD = 128;

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_BASE_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_BASE_TX_MSGS(longitudinal) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  // the camera's LFA_ALT is blocked and openpilot's replaces it. The camera gets openpilot's copy of the MDPS (0xEA on bus
  // 2); the fwd hook blocks the real MDPS 0xEA from the camera for the whole angle mode (hyundai_canfd_fwd_hook)
  // ADRV_0x160 is not in this list, so openpilot can never send it and the camera's own frame always reaches the car, with
  // openpilot longitudinal too: on the Ioniq 9 it carries the camera's FCA (AEB) warning / intervention stage and the FCA
  // fault bit (logs 2026-12-12 / 12-17), so stock AEB stays with the camera instead of an "AEB off" frame from openpilot.
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_BASE_TX_MSGS(longitudinal) \
    {0xCB, 0, 24, .check_relay = true}, /* LFA_ALT */ \
    {0xEA, 2, 24, .check_relay = false}, /* MDPS, to the camera */ \

  // the parking ECU's own SPAS2 is always on bus 0: no relay check. Held, never queued (hyundai_canfd_rx_tx_hook)
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_SPAS_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_TX_MSGS(longitudinal) \
    {0x16A, 0, 32, .check_relay = false, .held = true}, /* SPAS2 */ \

  // angle steering: openpilot's copy of the camera's CCNC_0x161 to the cluster. No relay check: the camera's own frame
  // reaches the car whenever no fresh copy stands in for it (hyundai_canfd_fwd_hook)
#define HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS \
    {HYUNDAI_CLUSTER_ADDR, 0, 32, .check_relay = false}, /* CCNC_0x161 */ \
    {HYUNDAI_CLUSTER_CARS_ADDR, 0, 32, .check_relay = false, .held = true}, /* CCNC_0x162 */

  // openpilot longitudinal with angle steering: the request for the camera's MAIN. Held, so it never reaches the car
#define HYUNDAI_CANFD_MAIN_REQUEST_TX_MSGS \
    {HYUNDAI_BUTTONS_ADDR, 0, 8, .check_relay = false, .held = true}, /* CRUISE_BUTTONS */

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);
  // LFA_ALT is on E-CAN bus 0 only with the camera-SCC harness; other configs never allow it
  safety_setup.hyundai_canfd_angle_steering = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ANGLE_STEERING) &&
                                              safety_setup.hyundai_camera_scc && !safety_setup.hyundai_canfd_lka_steer_msg;
  safety_setup.hyundai_camera_main_gate = safety_setup.hyundai_longitudinal && safety_setup.hyundai_canfd_angle_steering;
  safety_setup.hyundai_canfd_standstill_engage = safety_setup.hyundai_camera_main_gate && !safety_setup.hyundai_canfd_alt_buttons &&
                                                 GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_STANDSTILL_ENGAGE);
  safety_setup.hyundai_canfd_spas_piggyback = GET_FLAG(param, HYUNDAI_PARAM_CANFD_SPAS_PIGGYBACK) &&
                                             safety_setup.hyundai_canfd_angle_steering;
  safety_setup.hyundai_canfd_cluster_copy = safety_setup.hyundai_canfd_angle_steering;
  safety_setup.hyundai_canfd_cluster_cars = safety_setup.hyundai_canfd_angle_steering &&
                                           GET_FLAG(param, HYUNDAI_PARAM_CANFD_CLUSTER_CARS);
  safety_setup.hyundai_canfd_lead_smooth = safety_setup.hyundai_canfd_cluster_cars &&
                                           GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_LEAD_SMOOTH);
  safety_setup.hyundai_canfd_lca_icon = safety_setup.hyundai_canfd_cluster_copy &&
                                        GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_LCA_ICON);
  safety_setup.hyundai_canfd_watched_chime = safety_setup.hyundai_canfd_cluster_copy &&
                                             GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_WATCHED_CHIME);

  // openpilot is engaged by SET / RES with the camera's MAIN off, so the standstill engage has to be on
  safety_setup.hyundai_canfd_hda_main = safety_setup.hyundai_canfd_standstill_engage &&
                                        GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_HDA_MAIN);
  safety_setup.hyundai_canfd_hide_hda_off = safety_setup.hyundai_canfd_cluster_copy &&
                                            GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_HIDE_HDA_OFF);
  safety_setup.hyundai_canfd_hide_press_ok = safety_setup.hyundai_canfd_cluster_copy &&
                                             GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_HIDE_PRESS_OK);
  safety_setup.hyundai_canfd_big_lead = safety_setup.hyundai_canfd_cluster_cars &&
                                        GET_FLAG(safety_setup.alternative_experience, HYUNDAI_ALT_EXP_BIG_LEAD);

  // IONIQ 9 EV, OP long, camera SCC, angle (0x040D), optional SPAS and cluster cars, and both opt-in bits (0x8800).
  safety_setup.hyundai_canfd_corner_radar = safety_setup.hyundai_longitudinal && ((param & 0x9FFFU) == 0x8C0DU);

  safety_config ret;
  if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      ret = BUILD_SAFETY_CFG(hyundai_canfd_lka_steer_msg_long_rx_checks, HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS);
    } else {
      // Longitudinal checks for LFA steering
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      // the camera's own SCC_CONTROL (bus 2) carries its MAIN, which gates controls (hyundai_canfd_camera_main_rx)
      static const RxCheck hyundai_canfd_angle_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_CAMERA_LFA_ALT_CHECK
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_angle_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_CAMERA_LFA_ALT_CHECK
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_angle_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_TX_MSGS(true)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
        HYUNDAI_CANFD_MAIN_REQUEST_TX_MSGS
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_angle_spas_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_SPAS_TX_MSGS(true)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
        HYUNDAI_CANFD_MAIN_REQUEST_TX_MSGS
      };

      if (safety_setup.hyundai_canfd_angle_steering) {
        if (safety_setup.hyundai_canfd_alt_buttons) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_angle_long_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_angle_long_rx_checks, ret);
        }
      } else if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
      }

      static const CanMsg hyundai_canfd_corner_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_TX_MSGS(true)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
        HYUNDAI_CANFD_MAIN_REQUEST_TX_MSGS
        {0x4B9, 2, 8, .check_relay = false},
      };
      static const CanMsg hyundai_canfd_corner_spas_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_SPAS_TX_MSGS(true)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
        HYUNDAI_CANFD_MAIN_REQUEST_TX_MSGS
        {0x4B9, 2, 8, .check_relay = false},
      };
      if (safety_setup.hyundai_canfd_corner_radar && safety_setup.hyundai_canfd_spas_piggyback) {
        SET_TX_MSGS(hyundai_canfd_corner_spas_tx_msgs, ret);
      } else if (safety_setup.hyundai_canfd_corner_radar) {
        SET_TX_MSGS(hyundai_canfd_corner_tx_msgs, ret);
      } else if (safety_setup.hyundai_canfd_spas_piggyback) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_angle_spas_tx_msgs, ret);
      } else if (safety_setup.hyundai_canfd_angle_steering) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_angle_tx_msgs, ret);
      } else if (safety_setup.hyundai_camera_scc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      // Does not use the alt buttons message
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
      if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
      }
    } else {
      // *** LFA steering checks ***
      // Camera sends SCC messages on LFA steering cars.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_angle_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
        HYUNDAI_CANFD_CAMERA_LFA_ALT_CHECK
      };

      static const RxCheck hyundai_canfd_alt_buttons_angle_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
        HYUNDAI_CANFD_CAMERA_LFA_ALT_CHECK
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_angle_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_TX_MSGS(false)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_angle_spas_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_ANGLE_SPAS_TX_MSGS(false)
        HYUNDAI_CANFD_CLUSTER_COPY_TX_MSGS
      };

      if (safety_setup.hyundai_canfd_spas_piggyback) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_angle_spas_tx_msgs, ret);
      } else if (safety_setup.hyundai_canfd_angle_steering) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_angle_tx_msgs, ret);
      } else {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      }

      if (safety_setup.hyundai_canfd_angle_steering) {
        if (safety_setup.hyundai_canfd_alt_buttons) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_angle_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_angle_rx_checks, ret);
        }
      } else if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
      }
    }
  }

  return ret;
}

// In angle mode the real MDPS 0xEA is kept from the camera while openpilot is mirroring (hyundai_canfd_mdps_blocked): a
// bounded fallback — only benign (Lv2 != ACTIVE) real frames ever reach the camera — rather than the permanent gap a
// whole-mode block gives on a controller stall or crash (see the copy comment at the top; tests test_mdps_forwarding*).
// The camera's CCNC_0x161 is kept from the cluster only while openpilot's copies stand in for it (hyundai_canfd_cluster_blocked).
static bool hyundai_canfd_fwd_hook(int bus_num, int addr) {
  const bool mdps = (bus_num == 0) && (addr == 0xEA) && safety_setup.hyundai_canfd_angle_steering && hyundai_canfd_mdps_blocked();
  const bool cluster = (bus_num == 2) && (addr == (int)HYUNDAI_CLUSTER_ADDR) && safety_setup.hyundai_canfd_cluster_copy &&
                       hyundai_canfd_cluster_blocked();
  // Like Carrot, keep vehicle navigation segments off CAM throughout replacement mode, including between bursts.
  const bool corner = (bus_num == 0) && (addr == 0x4B9) && safety_setup.hyundai_canfd_corner_radar;
  return mdps || cluster || corner;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .fwd = hyundai_canfd_fwd_hook,
  .rx_tx = hyundai_canfd_rx_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
