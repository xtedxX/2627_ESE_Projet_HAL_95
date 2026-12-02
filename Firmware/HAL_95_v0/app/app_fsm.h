/*
 * app_fsm.h
 *
 * Machines d'état applicatives (Active Object RTC, Approche Canette &
 * Navigation Autonome) et état partagé du robot HAL_95.
 */

#ifndef APP_FSM_H_
#define APP_FSM_H_

#include "FreeRTOS.h"
#include "app.h"
#include "timers.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- Dimensions du terrain (2000 x 1020 mm) & paramètres autonomes --- */
#define FIELD_LENGTH_MM 3000
#define FIELD_WIDTH_MM 2000
#define FIELD_CENTER_X_MM 1000
#define FIELD_CENTER_Y_MM 510
#define GEOFENCE_MARGIN_MM 100
#define ROBOT_REAR_OFFSET_MM 72
#define WALL_IGNORE_MARGIN_MM 250
#define DELIVER_LINE_X_MM 1880
#define DELIVER_SLOT_X_MM 1950
#define DELIVER_Y_BASE_MM 150
#define DELIVER_Y_STEP_MM 100
#define TRAP_BLACKLIST_MAX 6
#define TRAP_BLACKLIST_RADIUS_MM 100
#define SCAN_MAX_RANGE_MM 950

#define OLED_MENU_COUNT 7U
#define OLED_TARGETS_COUNT 5U
#define OLED_MUSIC_COUNT 8U

#define TARGET_MASK_RED (1U << 0)
#define TARGET_MASK_GREEN (1U << 1)
#define TARGET_MASK_BLUE (1U << 2)

typedef enum {
  MISSION_STATE_SLEEP = 0,
  MISSION_STATE_PROCESS,
  MISSION_STATE_EMPTY_STANDBY,
  MISSION_STATE_COMPLETE
} app_mission_state_t;

typedef enum {
  TARGET_CAN_NONE = 0,
  TARGET_CAN_RED = 1,
  TARGET_CAN_GREEN = 2,
  TARGET_CAN_BLUE = 3
} app_target_can_t;

typedef enum {
  NAV_MODE_MANUAL = 0,
  NAV_MODE_AUTO,
  NAV_MODE_VISION
} app_nav_mode_t;

typedef enum {
  OLED_PAGE_AUTO = 0,
  OLED_PAGE_MENU,
  OLED_PAGE_TARGETS,
  OLED_PAGE_TELEM,
  OLED_PAGE_SENSORS,
  OLED_PAGE_COLOR,
  OLED_PAGE_EYE,
  OLED_PAGE_MUSIC
} app_oled_page_t;

typedef enum { OLED_EYE_HAL9000 = 0, OLED_EYE_ANIMATED } app_oled_eye_style_t;

typedef enum {
  PRELAUNCH_IDLE = 0,
  PRELAUNCH_VALIDATED,
  PRELAUNCH_WARNING,
  PRELAUNCH_COUNTDOWN
} app_prelaunch_state_t;

typedef enum {
  CAN_STATE_IDLE = 0,
  CAN_STATE_PIVOT_LEFT,
  CAN_STATE_PIVOT_RIGHT,
  CAN_STATE_APPROACH_FORWARD,
  CAN_STATE_SPECTRO_AMB_WAIT,
  CAN_STATE_SPECTRO_ILLUM_WAIT,
  CAN_STATE_SPECTRO_NUDGE,
  CAN_STATE_CLASSIFY,
  CAN_STATE_TARGET_GRIPPED,
  CAN_STATE_TRAP_AVOIDING,
  CAN_STATE_TRAP_AVOIDED
} can_approach_state_t;

typedef enum {
  AUTON_IDLE = 0,
  AUTON_START_ALIGN,
  AUTON_PATROL_TURN,
  AUTON_PATROL_DRIVE,
  AUTON_WALL_AVOID,
  AUTON_REJECT_TURN,
  AUTON_REJECT_PASS,
  AUTON_DELIVER_TURN,
  AUTON_DELIVER_DRIVE,
  AUTON_DELIVER_OBSTACLE_TURN,
  AUTON_DELIVER_OBSTACLE_PASS,
  AUTON_DELIVER_WALL_ALIGN,
  AUTON_DELIVER_ADVANCE,
  AUTON_DELIVER_OPEN_WAIT,
  AUTON_LEAVE_REVERSE
} auton_state_t;

typedef struct {
  int32_t x_mm;
  int32_t y_mm;
} point_2d_t;

typedef struct {
  app_mission_state_t mission_state;
  app_target_can_t target_can;
  app_nav_mode_t nav_mode;

  volatile app_oled_page_t oled_page;
  volatile uint8_t oled_menu_idx;
  volatile uint8_t oled_target_idx;
  volatile uint8_t oled_music_idx;
  volatile uint8_t target_mask;
  uint8_t collected_mask;
  volatile app_oled_eye_style_t oled_eye_style;
  volatile app_prelaunch_state_t prelaunch_state;
  TickType_t prelaunch_tick;
  uint8_t prelaunch_last_sec;
  TickType_t mission_start_tick;
  char oled_custom_msg[36];
  TickType_t oled_msg_until_tick;
  volatile uint8_t select_anim_mask;
  volatile TickType_t select_anim_until;

  volatile TickType_t brake_until_tick;
  volatile bool brake_active;
  volatile TickType_t last_motor_cmd_tick;
  volatile bool motor_watchdog_active;

  volatile bool telemetry_streaming;
  TickType_t last_stream_tick;

  bool manual_color_active;
  uint8_t manual_power_pct;
  uint8_t manual_color_r;
  uint8_t manual_color_g;
  uint8_t manual_color_b;
  uint8_t gripper_angle;

  can_approach_state_t can_state;
  auton_state_t auton_state;
  uint8_t can_counter;
  uint8_t cans_gripped;
  uint32_t last_mission_duration_s;
  int32_t mission_start_dist_mm;
  int32_t last_mission_dist_mm;

  bool test_drive_active;
  uint32_t test_drive_timer_ms;

  TickType_t empty_start_tick;
  TickType_t sing_start_tick;

  TimerHandle_t menu_idle_timer;
  TimerHandle_t motor_wd_timer;
} app_runtime_state_t;

void app_fsm_init(TimerHandle_t menu_idle_timer, TimerHandle_t motor_wd_timer);
app_runtime_state_t *app_fsm_get_state(void);

void app_fsm_trigger_brake_pulse(void);
void app_fsm_handle_event(const app_event_t *evt);
void app_fsm_can_approach_step(uint32_t dt_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_FSM_H_ */
