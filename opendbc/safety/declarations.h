#ifndef SAFETY_DECLARATIONS_H
#define SAFETY_DECLARATIONS_H

#include <stdint.h>
#include <stdbool.h>

#include "opendbc/safety/can.h"

// from cereal.car.CarParams.SafetyModel
#define SAFETY_SILENT 0U
#define SAFETY_HONDA_NIDEC 1U
#define SAFETY_TOYOTA 2U
#define SAFETY_ELM327 3U
#define SAFETY_GM 4U
//#define SAFETY_HONDA_BOSCH_GIRAFFE 5U  // deprecated
#define SAFETY_FORD 6U
#define SAFETY_HYUNDAI 8U
#define SAFETY_CHRYSLER 9U
#define SAFETY_TESLA 10U
#define SAFETY_SUBARU 11U
#define SAFETY_MAZDA 13U
#define SAFETY_NISSAN 14U
#define SAFETY_VOLKSWAGEN_MQB 15U
#define SAFETY_ALLOUTPUT 17U
//#define SAFETY_GM_ASCM 18U  // deprecated
#define SAFETY_NOOUTPUT 19U
#define SAFETY_HONDA_BOSCH 20U
#define SAFETY_HYUNDAI_LEGACY 23U
//#define SAFETY_HYUNDAI_COMMUNITY 24U  // deprecated
//#define SAFETY_FAW 26U  // deprecated
#define SAFETY_BODY 27U
#define SAFETY_HYUNDAI_CANFD 28U
#define SAFETY_RIVIAN 33U
#define SAFETY_VOLKSWAGEN_MEB 34U

// Safety modes available only in debug builds
#ifdef ALLOW_DEBUG
#define SAFETY_VOLKSWAGEN_PQ 21U
#define SAFETY_SUBARU_PREGLOBAL 22U
#define SAFETY_VOLKSWAGEN_MLB 25U
#define SAFETY_CHRYSLER_CUSW 30U
#define SAFETY_PSA 31U
#define SAFETY_BYD 35U
#define SAFETY_MG 38U
#endif

#define GET_FLAG(value, mask) (((value) & (mask)) == (mask))

// length of an RX check array; fails to compile if it has more checks than rx_status can track:
// the array size is then negative ("size of unnamed array is negative"), which every compiler must diagnose
#define RX_CHECKS_LEN(rx) (((int)sizeof((rx)) / (int)sizeof((rx)[0])) + \
                           (0 * (int)sizeof(char[(2 * ((int)MAX_RX_CHECKS - ((int)sizeof((rx)) / (int)sizeof((rx)[0])))) + 1])))
#define BUILD_SAFETY_CFG(rx, tx) ((safety_config){(rx), RX_CHECKS_LEN(rx), \
                                                  (tx), SAFETY_ARRAY_LEN(tx), \
                                                  false})
#define SET_RX_CHECKS(rx, config) \
  do { \
    (config).rx_checks = (rx); \
    (config).rx_checks_len = RX_CHECKS_LEN(rx); \
    (config).disable_forwarding = false; \
  } while (false);

#define SET_TX_MSGS(tx, config) \
  do { \
    (config).tx_msgs = (tx); \
    (config).tx_msgs_len = SAFETY_ARRAY_LEN(tx); \
    (config).disable_forwarding = false; \
  } while (false);

#define UPDATE_VEHICLE_SPEED(val_ms) (update_sample(&safety.vehicle_speed, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))
#define UPDATE_VEHICLE_SPEED_2(val_ms) (update_sample(&safety.vehicle_speed_2, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))

#define MAX_ADDR_CHECK_MSGS 3U
// max number of RX checks in a safety config; their dynamic state is shared by all safety modes
#define MAX_RX_CHECKS 12U
#define MAX_SAMPLE_VALS 6
// used to represent floating point vehicle speed in a sample_t
#define VEHICLE_SPEED_FACTOR 1000.0f
#define MAX_RT_INTERVAL 250000U

// Conversions
#define KPH_TO_MS (1.0f / 3.6f)

// sample struct that keeps 6 samples in memory
struct sample_t {
  int values[MAX_SAMPLE_VALS];
  int min;
  int max;
};

// safety code requires floats
struct lookup_t {
  float x[3];
  float y[3];
};

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool check_relay;              // if true, trigger relay malfunction if existence on destination bus and block forwarding to destination bus
  bool disable_static_blocking;  // if true, static blocking is disabled so safety mode can dynamically handle it (e.g. selective AEB pass-through)
  bool held;                     // if true, an allowed frame is never queued: the mode keeps it and its rx_tx hook sends it
} CanMsg;

typedef enum {
  TorqueMotorLimited,   // torque steering command, limited by EPS output torque
  TorqueDriverLimited,  // torque steering command, limited by driver's input torque
} SteeringControlType;

typedef struct {
  // torque cmd limits
  const int max_torque;  // this upper limit is always enforced
  const bool dynamic_max_torque;  // use max_torque_lookup to apply torque limit based on speed
  const struct lookup_t max_torque_lookup;

  const int max_rate_up;
  const int max_rate_down;
  const int max_rt_delta;  // max change in torque per 250ms interval (MAX_RT_INTERVAL)

  const SteeringControlType type;

  // driver torque limits
  const int driver_torque_allowance;
  const int driver_torque_multiplier;

  // motor torque limits
  const int max_torque_error;

  // safety around steer req bit
  const int min_valid_request_frames;
  const int max_invalid_request_frames;
  const uint32_t min_valid_request_rt_interval;
  const bool has_steer_req_tolerance;
} TorqueSteeringLimits;

typedef struct {
  // angle cmd limits
  const int max_angle;

  const float angle_deg_to_can;
  const struct lookup_t angle_rate_up_lookup;
  const struct lookup_t angle_rate_down_lookup;
  const uint32_t frequency;              // Hz
} AngleSteeringLimits;

typedef struct {
  // curvature cmd limits
  const int max_curvature;               // rad/m * curvature_to_can
  const float curvature_to_can;          // CAN units per rad/m
  const uint32_t frequency;              // Hz
  const int max_curvature_error;         // rad/m * curvature_to_can, max deviation from measured curvature (0 disables)
  const float curvature_error_min_speed; // min speed for the curvature error check [m/s]
  const int max_steer_power;             // max steer power if EPS supports it (0 disables)
} CurvatureSteeringLimits;

// parameters for lateral accel/jerk angle limiting using a simple vehicle model
typedef struct {
  const float slip_factor;
  const float steer_ratio;
  const float wheelbase;
} AngleSteeringParams;

typedef struct {
  // acceleration cmd limits
  const int max_accel;
  const int min_accel;
  const int inactive_accel;

  // gas & brake cmd limits
  // inactive and min gas are 0 on most safety modes
  const int max_gas;
  const int min_gas;
  const int inactive_gas;
  const int max_brake;

  // transmission rpm limits
  const int max_transmission_rpm;
  const int min_transmission_rpm;
  const int inactive_transmission_rpm;

  // speed cmd limits
  const int inactive_speed;
} LongitudinalLimits;

typedef struct {
  const unsigned int addr : 29;
  const unsigned int bus : 3;
  const unsigned int len : 7;
  const unsigned int frequency : 7;   // expected frequency of the message [Hz], at least 10
  const bool ignore_checksum : 1;     // checksum check is not performed when set to true
  const bool ignore_counter : 1;      // counter check is not performed when set to true
  const unsigned int max_counter : 8; // maximum value of the counter, nonzero exactly when the counter is checked
  const bool ignore_quality_flag : 1; // true if quality flag check is skipped
} CanMsgCheck;

// dynamic state of an RX check, reset on safety mode init
typedef struct {
  uint32_t last_timestamp;           // micro-s
  int wrong_counters;                // counter of wrong counters, saturated between 0 and MAX_WRONG_COUNTERS
  uint8_t index;                     // if multiple messages are allowed to be checked, this stores the index of the first one seen. only msg[msg_index] will be used
  uint8_t last_counter;              // last counter value
  bool msg_seen;
  bool valid_checksum;               // true if and only if checksum check is passed
  bool valid_quality_flag;           // true if the message's quality/health/status signals are valid
  bool lagging;                      // true if and only if the time between updates is excessive
} RxStatus;

// params and flags about checksum, counter and frequency checks for each monitored address.
// constant: the state of the current safety config's checks is in rx_status, indexed alike
typedef struct {
  const CanMsgCheck msg[MAX_ADDR_CHECK_MSGS];  // check either messages (e.g. honda steer)
} RxCheck;

typedef struct {
  const RxCheck *rx_checks;
  int rx_checks_len;
  const CanMsg *tx_msgs;
  int tx_msgs_len;
  bool disable_forwarding;
} safety_config;

typedef uint32_t (*get_checksum_t)(const CANPacket_t *msg);
typedef uint32_t (*compute_checksum_t)(const CANPacket_t *msg);
typedef uint8_t (*get_counter_t)(const CANPacket_t *msg);
typedef bool (*get_quality_flag_valid_t)(const CANPacket_t *msg);

typedef safety_config (*safety_hook_init)(uint16_t param);
typedef void (*rx_hook)(const CANPacket_t *msg);
typedef bool (*tx_hook)(const CANPacket_t *msg);  // returns true if the message is allowed
typedef bool (*fwd_hook)(int bus_num, int addr);      // returns true if the message should be blocked from forwarding
typedef bool (*rx_tx_hook)(const CANPacket_t *msg, CANPacket_t *to_send);  // same bus: send behind RX; other bus: replace an allowed forward

typedef struct {
  safety_hook_init init;
  rx_hook rx;
  tx_hook tx;
  fwd_hook fwd;
  get_checksum_t get_checksum;
  compute_checksum_t compute_checksum;
  get_counter_t get_counter;
  get_quality_flag_valid_t get_quality_flag_valid;
  rx_tx_hook rx_tx;  // optional
} safety_hooks;

bool safety_rx_hook(const CANPacket_t *msg);
bool safety_tx_hook(CANPacket_t *msg);
bool safety_tx_held(const CANPacket_t *msg);
bool safety_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send);
bool get_longitudinal_allowed(void);

// provided by the platform (firmware timer driver, or the test harness)
uint32_t microsecond_timer_get(void);

void safety_tick(void);
void safety_heartbeat(bool engaged);
void safety_heartbeat_check(void);
void safety_alternative_experience(int alt_exp);

typedef enum {
  CHRYSLER_RAM_DT,
  CHRYSLER_RAM_HD,
  CHRYSLER_PACIFICA,  // plus Jeep
} ChryslerPlatform;

typedef enum {
  GM_ASCM,
  GM_CAM
} GmHardware;

typedef enum {HONDA_NIDEC, HONDA_BOSCH} HondaHw;

// for safety modes with curvature steering control
typedef struct {
  int desired_last;
  uint32_t rt_msgs;
  uint32_t rt_msgs_prev;
  uint32_t ts_check_last;
  int steer_power_last;
  struct sample_t meas;          // last 6 steer curvatures
} CurvatureSteeringState;

#define HYUNDAI_MDPS_LEN 24U
#define HYUNDAI_HEARTBEAT_LOST 2U  // heartbeat checks without a heartbeat before the camera's MAIN is taken back (hyundai_canfd.h)
#define HYUNDAI_MDPS_RX_HISTORY 4U
#define HYUNDAI_CAMERA_LV2_HISTORY 3U
#define HYUNDAI_CLUSTER_LEN 32U

typedef struct {
  // This can be set by the safety hooks
  bool controls_allowed;
  bool relay_malfunction;
  bool gas_pressed;
  bool gas_pressed_prev;
  bool brake_pressed;
  bool brake_pressed_prev;
  bool regen_braking;
  bool regen_braking_prev;
  bool steering_disengage;
  bool steering_disengage_prev;
  bool cruise_engaged_prev;
  struct sample_t vehicle_speed;
  struct sample_t vehicle_speed_2;
  bool vehicle_moving;
  bool acc_main_on; // referred to as "ACC off" in ISO 15622:2018
  uint8_t cruise_button_prev;
  bool safety_rx_checks_invalid;

  // for safety modes with torque steering control
  int desired_torque_last;       // last desired steer torque
  int rt_torque_last;            // last desired torque for real time check
  int valid_steer_req_count;     // counter for steer request bit matching non-zero torque
  int invalid_steer_req_count;   // counter to allow multiple frames of mismatching torque request bit
  struct sample_t torque_meas;       // last 6 motor torques produced by the eps
  struct sample_t torque_driver;     // last 6 driver torques measured
  uint32_t ts_torque_check_last;
  uint32_t ts_steer_req_mismatch_last;  // last timestamp steer req was mismatched with torque

  // state for controls_allowed timeout logic
  bool heartbeat_engaged;             // openpilot enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mismatches;  // count of mismatches between heartbeat_engaged and controls_allowed

  // for safety modes with angle steering control
  uint32_t rt_angle_msgs;
  uint32_t ts_angle_check_last;
  int desired_angle_last;
  struct sample_t angle_meas;         // last 6 steer angles

  CurvatureSteeringState curvature_state;

  // time since safety mode has been changed
  uint32_t safety_mode_cnt;

  RxStatus rx_status[MAX_RX_CHECKS];  // dynamic state of current_safety_config.rx_checks

  uint32_t honda_brake;
  bool honda_brake_switch_prev;
  bool honda_fwd_brake;

  uint8_t hyundai_last_button_interaction;  // button messages since the user pressed an enable button
  uint8_t hyundai_canfd_speed_samples;      // wheel speed frames since init, up to MAX_SAMPLE_VALS: angle steering needs a full speed filter
  // angle steering: openpilot's copy of the MDPS (0xEA) to the camera. Counted in real MDPS frames (100 Hz), not time, so
  // the two safety copies agree. Zero (the state after init) means nothing seen yet and forwarding unblocked.
  uint8_t hyundai_mdps_rx[HYUNDAI_MDPS_RX_HISTORY][HYUNDAI_MDPS_LEN];  // last real MDPS frames from bus 0, ring
  uint8_t hyundai_mdps_rx_next;            // next ring slot
  uint8_t hyundai_mdps_rx_count;           // filled ring slots
  uint8_t hyundai_mdps_tx_since_rx;        // copies sent since the last real MDPS frame
  uint8_t hyundai_mdps_rx_since_copy;      // real MDPS frames since the last accepted copy (un-blocks the real MDPS at the cap)
  uint8_t hyundai_mdps_last_lv2;           // the last real MDPS ADASAciActvSta_Lv2 nibble: never forward an ACTIVE (2) frame
  uint8_t hyundai_lfa_cancel_fresh;        // real MDPS frames for which a cluster copy may still hide the camera's LFA cancel message
  uint8_t hyundai_op_lfa_active;           // real MDPS frames before openpilot's last LFA_ALT steer request (lvl2==2) ages out
  uint8_t hyundai_camera_lv2[HYUNDAI_CAMERA_LV2_HISTORY];  // the camera's own LFA_ALT ADAS_ActvACILvl2Sta, ring
  uint8_t hyundai_camera_lv2_next;
  uint8_t hyundai_camera_lv2_count;
  uint8_t hyundai_camera_lv2_fresh;        // real MDPS frames before the camera's last LFA_ALT counts as stale
  // angle steering, openpilot longitudinal: acc_main_on is the camera's own SCC_CONTROL MainMode_ACC (its MAIN), fresh
  uint8_t hyundai_camera_main_fresh;        // real MDPS frames before the camera's last SCC_CONTROL counts as stale
  uint32_t hyundai_camera_main_ts;          // safety_ts of the camera's last valid SCC_CONTROL (stale by the clock too)
  bool hyundai_camera_main_known;           // acc_main_on is what the camera said last (false: stale, invalid or never seen)
  // standstill engage (see hyundai_canfd.h)
  bool hyundai_driver_main;                 // controls came from a SET / RES press, not the camera's MAIN
  uint8_t hyundai_standstill_button;        // HYUNDAI_STANDSTILL_* or the HYUNDAI_BTN_* held since a standstill press
  uint8_t hyundai_standstill_counter;       // counter of the last button frame
  uint32_t hyundai_standstill_ts;           // safety_ts of the last button frame
  uint32_t hyundai_standstill_tick;         // safety_mode_cnt then
  // the camera's MAIN and LFA for the stock HDA (see hyundai_canfd.h)
  uint8_t heartbeat_missed;                 // 1 Hz heartbeat checks since openpilot's last heartbeat, capped
  uint8_t hyundai_press;                    // HYUNDAI_PRESS_*: the press going out, or whose answer the panda waits for
  uint8_t hyundai_press_frames;             // button frames it may still go into
  uint32_t hyundai_press_ts;                // safety_ts and safety_mode_cnt when it began
  uint32_t hyundai_press_tick;
  uint8_t hyundai_press_ons;                // MAIN on presses in this engagement
  uint8_t hyundai_press_offs;               // MAIN off presses since the camera's MAIN was last seen off or controls were allowed
  uint8_t hyundai_press_lfas;               // LFA presses since the camera's MAIN came on
  bool hyundai_press_main_seen;             // the camera's MAIN has been on in this engagement: no MAIN on press in the rest of it
  bool hyundai_press_main_prev;             // the camera's MAIN when it was last known, at a button frame
  uint8_t hyundai_press_counter;            // the last button frame
  uint32_t hyundai_press_rx_ts;
  uint32_t hyundai_press_rx_tick;
  uint32_t hyundai_press_driver_ts;         // the last button frame with a button of the driver's
  uint32_t hyundai_press_driver_tick;
  uint32_t hyundai_press_controls_ts;       // the last button frame with controls allowed
  uint32_t hyundai_press_controls_tick;
  bool hyundai_camera_lfa_seen;             // a valid 0x1E0 of the camera came
  uint8_t hyundai_camera_lfa;               // the camera's LFA_ICON in its last valid 0x1E0
  uint8_t hyundai_camera_lfa_before;        // and before its last change
  uint32_t hyundai_camera_lfa_ts;           // that frame
  uint32_t hyundai_camera_lfa_tick;
  uint32_t hyundai_camera_lfa_change_ts;    // that change
  uint32_t hyundai_camera_lfa_change_tick;
  bool hyundai_camera_lfa_with_main;        // it came on with the camera's MAIN, and the driver has not pressed LFA since
  uint8_t hyundai_hda_off_fresh;            // real MDPS frames for which a cluster copy may still hide ALERTS_2 4 and 6
  // SPAS2 blinker piggyback (0x16A on bus 0, see hyundai_canfd.h): openpilot's request and the parking ECU's stock stream
  uint8_t hyundai_spas_request;            // BLINKER_CONTROL openpilot asked for and is not yet sent: 0 none, 3 left, 4 right
  uint8_t hyundai_spas_stock_counter;      // counter of the last valid stock SPAS2
  uint8_t hyundai_spas_stock_run;          // valid stock SPAS2 frames in a row with advancing counters, capped
  uint32_t hyundai_spas_request_ts;
  uint32_t hyundai_spas_stock_ts;          // the last valid stock SPAS2
  uint32_t hyundai_spas_request_tick;      // safety_mode_cnt (1 Hz, never wraps) at those two times: the microsecond
  uint32_t hyundai_spas_stock_tick;        // timestamps alone wrap every 71.6 min
  // cluster display copy (CCNC_0x161 on bus 0, see hyundai_canfd.h): the camera's latest 0x161 and openpilot's copies of it
  uint8_t hyundai_cluster_cam[HYUNDAI_CLUSTER_LEN];  // the camera's latest 0x161 (bus 2), as received
  bool hyundai_cluster_cam_valid;          // that frame is 32 bytes with a valid checksum (an invalid one is never copied)
  bool hyundai_cluster_cam_copied;         // openpilot's copy of that frame was accepted: one copy per camera frame
  uint8_t hyundai_cluster_copy_fresh;      // camera 0x161 frames the camera's own is still blocked for, after an accepted copy
  bool hyundai_cluster_cam_blocked;        // that frame was kept from the car (its copy is then the cluster's only version)
  bool hyundai_cluster_prev_main;          // acc_main_on when the last copy was accepted
  bool hyundai_cluster_prev_controls;      // controls_allowed then
  bool hyundai_cluster_prev_driver_main;   // hyundai_driver_main then
  uint32_t hyundai_cluster_cam_ts;         // safety_ts of the camera's latest 0x161
  uint32_t hyundai_cluster_cam_tick;       // safety_mode_cnt then (the microsecond timer wraps)
  uint16_t hyundai_chime_frames;           // camera frames its bare hands-off chime may still be silenced for, after its red prompt
  bool hyundai_chime_tail;                 // the camera's latest frame is one of them
  // the wheel's own touch sensor (0x2AF on bus 0, see hyundai_canfd.h)
  bool hyundai_hand_started;               // the last frame was valid, so the counter and times below mean something
  bool hyundai_hand;                       // it reads a hand
  uint8_t hyundai_hand_run;                // valid frames in a row with a hand, capped
  uint8_t hyundai_hand_off;                // and since the last one with a hand, capped
  uint8_t hyundai_hand_counter;            // counter of the last valid frame
  uint32_t hyundai_hand_ts;                // safety_ts and safety_mode_cnt then
  uint32_t hyundai_hand_tick;

  uint8_t hyundai_cluster_cars_expected[HYUNDAI_CLUSTER_LEN];
  bool hyundai_cluster_cars_pending;
  bool hyundai_cluster_cars_armed;
  uint32_t hyundai_cluster_cars_rx_ts;
  uint32_t hyundai_cluster_cars_rx_tick;
  uint32_t hyundai_cluster_cars_tx_ts;
  uint32_t hyundai_cluster_cars_tx_tick;
  // lead display smoothing (see hyundai_canfd.h): the camera's lead over its last 0x162 frames and what the cluster shows of it
  bool hyundai_lead_started;                // a valid 0x162 came before, so its gap and the times below mean something
  bool hyundai_lead_shown;
  bool hyundai_lead_present;                // the last frame had a lead
  uint32_t hyundai_lead_first_ts;           // safety_ts and safety_mode_cnt of the first frame of the current lead, or the last
  uint32_t hyundai_lead_first_tick;         // one that showed the camera as it is
  uint32_t hyundai_lead_seen_ts;            // and of the last frame with a lead
  uint32_t hyundai_lead_seen_tick;
  uint8_t hyundai_lead_last[3];             // bytes 8-10 of the last frame with a lead: code, distance, lateral
  uint8_t hyundai_lead_code;                // the camera's code (0x162 LEAD, 0x161 DISTANCE_LEAD) shown now, 0 none
  uint8_t hyundai_lead_code_prev;           // and one frame ago

  bool tesla_stock_aeb;
  // Only rising edges while controls are not allowed are considered for these systems:
  // TODO: Only LKAS (non-emergency) is currently supported since we've only seen it
  bool tesla_stock_lkas;
  bool tesla_stock_lkas_prev;
  // Only Summon is currently supported due to Autopark not setting Autopark state properly
  bool tesla_autopark;
  bool tesla_autopark_prev;

  bool volkswagen_set_button_prev;
  bool volkswagen_resume_button_prev;
  bool volkswagen_brake_pedal_switch;
  bool volkswagen_brake_pressure_detected;
} SafetyState;

typedef struct {
  uint16_t current_safety_mode;
  uint16_t current_safety_param;
  const safety_hooks *current_hooks;
  safety_config current_safety_config;
  int alternative_experience;

  ChryslerPlatform chrysler_platform;

  GmHardware gm_hw;
  const LongitudinalLimits *gm_long_limits;
  bool gm_pcm_cruise;

  bool honda_alt_brake_msg;
  bool honda_bosch_long;
  bool honda_bosch_radarless;
  bool honda_bosch_canfd;
  HondaHw honda_hw;

  bool hyundai_ev_gas_signal;
  bool hyundai_hybrid_gas_signal;
  bool hyundai_longitudinal;
  bool hyundai_camera_scc;
  bool hyundai_canfd_lka_steer_msg;
  bool hyundai_alt_limits;
  bool hyundai_fcev_gas_signal;
  bool hyundai_alt_limits_2;
  bool hyundai_legacy;
  bool hyundai_canfd_alt_buttons;
  bool hyundai_canfd_lka_steer_msg_alt;
  bool hyundai_canfd_angle_steering;  // steering by angle on LFA_ALT (0xCB), camera-SCC harness only
  bool hyundai_camera_main_gate;      // openpilot longitudinal needs the camera's MAIN on (CAN-FD angle steering only)
  bool hyundai_canfd_standstill_engage;  // SET / RES enters controls with the camera's MAIN off, at a standstill or moving (opt-in)
  bool hyundai_canfd_spas_piggyback;  // SPAS2 blinker piggyback, angle steering (camera-SCC harness) only
  bool hyundai_canfd_corner_radar;    // opt-in camera 0x4B9 replacement
  bool hyundai_canfd_cluster_cars;    // RX-paced CCNC_0x162 glyph conversion
  bool hyundai_canfd_lead_smooth;     // a lead that comes or goes for a moment does not blink on the cluster
  bool hyundai_canfd_lca_icon;        // openpilot's cluster copy may set the lane change icons
  bool hyundai_canfd_watched_chime;   // the bare hands-off chime may go without a hand on the wheel: openpilot watches the driver
  bool hyundai_canfd_hda_main;        // the panda presses the camera's MAIN on for openpilot and off without it (opt-in)
  bool hyundai_canfd_hide_hda_off;    // openpilot's cluster copy may hide the camera's HDA off message
  bool hyundai_canfd_hide_press_ok;   // and its text asking for OK before the stock lane change
  bool hyundai_canfd_big_lead;        // the car ahead is drawn on the cluster with the camera's MAIN off too
  bool hyundai_canfd_cluster_copy;    // openpilot's CCNC_0x161 display copy, angle steering

  bool nissan_alt_eps;

  bool subaru_gen2;
  bool subaru_pg_reversed_driver_torque;

  bool tesla_longitudinal;

  bool toyota_secoc;
  bool toyota_alt_brake;
  bool toyota_stock_longitudinal;
  bool toyota_lta;
  int toyota_dbc_eps_torque_factor;   // conversion factor for STEER_TORQUE_EPS in %: see dbc file

  bool volkswagen_longitudinal;
  bool volkswagen_meb_alt_crc;
} SafetySetup;

typedef struct {
  SafetyState state;
  SafetySetup setup;
} SafetyCopy;

extern SafetyCopy safety_a;
extern SafetyCopy safety_b;
extern SafetyCopy *current_copy;
#define safety (current_copy->state)
#define safety_setup (current_copy->setup)

extern bool safety_redundancy_fault;

typedef struct {
  uint16_t id;
  const safety_hooks *hooks;
} safety_hook_config;

int safety_fwd_hook(int bus_num, int addr);
int set_safety_hooks(uint16_t mode, uint16_t param);

extern const safety_hooks chrysler_cusw_hooks;
extern const safety_hooks alloutput_hooks;
extern const safety_hooks subaru_preglobal_hooks;
extern const safety_hooks volkswagen_mlb_hooks;
extern const safety_hooks volkswagen_pq_hooks;
extern const safety_hooks psa_hooks;
extern const safety_hooks byd_hooks;
extern const safety_hooks mg_hooks;

#endif  // SAFETY_DECLARATIONS_H
