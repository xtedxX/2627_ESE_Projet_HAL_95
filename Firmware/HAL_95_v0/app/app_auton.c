/*
 * app_auton.c
 *
 * Patrouille réactive en 3 couloirs avec recalage mural en livraison.
 * Voir docs/adr/0001-reactive-corridor-patrol.md et GLOSSARY.md.
 * Couche APP pure : arithmétique 100% entière, zéro float, zéro malloc.
 */

#include "app_auton.h"
#include "app_bt.h"
#include "app_fsm.h"
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp.h"

#define MISSION_MAX_DURATION_MS 300000U
#define REJECT_COOLDOWN_MS 2000U
#define MAX_WALL_AVOIDS_PER_LANE 2U

static int32_t s_field_length_mm = FIELD_LENGTH_MM;
static int32_t s_field_width_mm = FIELD_WIDTH_MM;

#define PRV_CENTER_Y_MM() (s_field_width_mm / 2)
#define PRV_DELIVER_LINE_X() (s_field_length_mm - 120)
#define PRV_DELIVER_SLOT_X() (s_field_length_mm - 50)
#define START_X_OFFSET_MM 88
#define START_Y_OFFSET_MM 102

static uint32_t s_auton_timer_ms = 0U;
static uint32_t s_mission_elapsed_ms = 0U;
static uint32_t s_reject_cooldown_ms = 0U;
static uint8_t s_corridor_idx = 0U;
static uint8_t s_wall_avoid_cnt = 0U;
static uint8_t s_wall_tof_cnt = 0U;
static uint8_t s_obs_confirm = 0U;
static uint8_t s_obs_stuck_count = 0U;
static bool s_carrying_can = false;
static bool s_reject_turn_pending = false;
static bool s_start_servo_relaxed = false;
static point_2d_t s_auton_target = {FIELD_CENTER_X_MM, FIELD_CENTER_Y_MM};
static int16_t s_auton_target_hdg = 0;
static int16_t s_reject_hdg = 0;
static int32_t s_obs_pass_start_dist = 0;
static int32_t s_leave_rev_start_dist = 0;
static int32_t s_advance_prev_dist = 0;
static uint16_t s_advance_stall_ms = 0U;

static const int16_t s_auton_sin_lut[91] = {
    0,    175,  349,  523,  698,  872,  1045, 1219, 1392, 1564, 1736, 1908,
    2079, 2250, 2419, 2588, 2756, 2924, 3090, 3256, 3420, 3584, 3746, 3907,
    4067, 4226, 4384, 4540, 4695, 4848, 5000, 5150, 5299, 5446, 5592, 5736,
    5878, 6018, 6157, 6293, 6428, 6561, 6691, 6820, 6947, 7071, 7193, 7314,
    7431, 7547, 7660, 7771, 7880, 7986, 8090, 8192, 8290, 8387, 8480, 8572,
    8660, 8746, 8829, 8910, 8988, 9063, 9135, 9205, 9272, 9336, 9397, 9455,
    9511, 9563, 9613, 9659, 9703, 9744, 9781, 9816, 9848, 9877, 9903, 9925,
    9945, 9962, 9976, 9986, 9994, 9998, 10000};

static int16_t prv_wrap_deg(int32_t deg) {
  while (deg > 180) {
    deg -= 360;
  }
  while (deg < -180) {
    deg += 360;
  }
  return (int16_t)deg;
}

int32_t app_auton_sin_10000(int16_t deg) {
  deg = prv_wrap_deg(deg);
  int32_t sign = 1;
  if (deg < 0) {
    sign = -1;
    deg = (int16_t)(-deg);
  }
  if (deg > 90) {
    deg = (int16_t)(180 - deg);
  }
  if (deg > 90) {
    deg = 90;
  }
  return sign * (int32_t)s_auton_sin_lut[deg];
}

int32_t app_auton_cos_10000(int16_t deg) {
  return app_auton_sin_10000((int16_t)(90 - deg));
}

static uint32_t prv_isqrt(uint32_t n) {
  uint32_t res = 0U;
  uint32_t bit = 1UL << 30;
  while (bit > n) {
    bit >>= 2;
  }
  while (bit != 0U) {
    if (n >= res + bit) {
      n -= res + bit;
      res = (res >> 1) + bit;
    } else {
      res >>= 1;
    }
    bit >>= 2;
  }
  return res;
}

static int16_t prv_atan2_deg(int32_t y, int32_t x) {
  if (x == 0 && y == 0) {
    return 0;
  }
  int32_t ax = (x < 0) ? -x : x;
  int32_t ay = (y < 0) ? -y : y;
  int32_t mn = (ax < ay) ? ax : ay;
  int32_t mx = (ax > ay) ? ax : ay;
  int32_t ratio = (mn * 1000) / mx;
  int32_t ang = (45 * ratio) / 1000 + (15 * ratio * (1000 - ratio)) / 1000000;
  if (ay > ax) {
    ang = 90 - ang;
  }
  if (x < 0) {
    ang = 180 - ang;
  }
  if (y < 0) {
    ang = -ang;
  }
  return prv_wrap_deg(ang);
}

static int32_t prv_dist_to_target_mm(const odometry_pose_t *pose) {
  int32_t dx = s_auton_target.x_mm - pose->x_mm;
  int32_t dy = s_auton_target.y_mm - pose->y_mm;
  return (int32_t)prv_isqrt((uint32_t)(dx * dx + dy * dy));
}

static void prv_enter_mission_complete(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  app_pid_Stop();
  bsp_motors_stop();
  st->can_state = CAN_STATE_IDLE;
  st->auton_state = AUTON_IDLE;
  if (st->mission_start_tick != 0) {
    st->last_mission_duration_s =
        (uint32_t)((xTaskGetTickCount() - st->mission_start_tick) /
                   configTICK_RATE_HZ);
    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    st->last_mission_dist_mm =
        (pose.distance_mm >= st->mission_start_dist_mm)
            ? (pose.distance_mm - st->mission_start_dist_mm)
            : 0;
  }
  if (st->can_counter > 0U) {
    st->mission_state = MISSION_STATE_COMPLETE;
    app_bt_send_mission_chrono("MISSION TERMINEE");
    bsp_bt_send("[HAL-95] MISSION COMPLETE\r\n");
  } else {
    st->mission_state = MISSION_STATE_EMPTY_STANDBY;
    st->empty_start_tick = xTaskGetTickCount();
    app_bt_send_mission_chrono("TERRAIN VIDE");
    bsp_bt_send("[HAL-95] FIN PATROUILLE -> STANDBY\r\n");
  }
}

static uint8_t prv_corridor_count(void) {
  return (s_field_width_mm > 1300) ? 9U : 5U;
}

static void prv_set_corridor_target(uint8_t idx) {
  int32_t x_far = s_field_length_mm - 280;
  if (s_field_width_mm > 1300) {
    int32_t span = s_field_width_mm - 640;
    int32_t y0 = 320;
    int32_t y1 = 320 + span / 3;
    int32_t y2 = 320 + (2 * span) / 3;
    int32_t y3 = s_field_width_mm - 320;
    switch (idx) {
    case 0U:
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = PRV_CENTER_Y_MM();
      break;
    case 1U:
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = y0;
      break;
    case 2U:
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = y0;
      break;
    case 3U:
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = y1;
      break;
    case 4U:
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = y1;
      break;
    case 5U:
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = y2;
      break;
    case 6U:
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = y2;
      break;
    case 7U:
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = y3;
      break;
    default:
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = y3;
      break;
    }
  } else {
    int32_t y_high = s_field_width_mm - 280;
    if (idx == 0U) {
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = PRV_CENTER_Y_MM();
    } else if (idx == 1U) {
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = 280;
    } else if (idx == 2U) {
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = 280;
    } else if (idx == 3U) {
      s_auton_target.x_mm = 280;
      s_auton_target.y_mm = y_high;
    } else {
      s_auton_target.x_mm = x_far;
      s_auton_target.y_mm = y_high;
    }
  }
  if (s_auton_target.y_mm < 200) {
    s_auton_target.y_mm = 200;
  }
  if (s_auton_target.y_mm > s_field_width_mm - 200) {
    s_auton_target.y_mm = s_field_width_mm - 200;
  }
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  s_auton_target_hdg = prv_atan2_deg(s_auton_target.y_mm - pose.y_mm,
                                     s_auton_target.x_mm - pose.x_mm);
}

static void prv_start_corridor(uint8_t idx) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (idx >= prv_corridor_count()) {
    prv_enter_mission_complete();
    return;
  }
  s_corridor_idx = idx;
  s_wall_avoid_cnt = 0U;
  s_wall_tof_cnt = 0U;
  prv_set_corridor_target(idx);
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  app_pid_SetTarget(pose.distance_mm, s_auton_target_hdg, 32);
  st->auton_state = AUTON_PATROL_TURN;
  s_auton_timer_ms = 0U;
  bsp_bt_printf("[HAL-95] COULOIR %u -> (%ld,%ld)\r\n", (unsigned)(idx + 1U),
                (long)s_auton_target.x_mm, (long)s_auton_target.y_mm);
}

bool app_auton_is_can_in_perimeter(uint16_t dist_mm,
                                   int16_t sensor_offset_deg) {
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  int16_t ang =
      prv_wrap_deg((int32_t)pose.theta_deg + (int32_t)sensor_offset_deg);
  int32_t tx =
      pose.x_mm + ((int32_t)dist_mm * app_auton_cos_10000(ang)) / 10000;
  int32_t ty =
      pose.y_mm + ((int32_t)dist_mm * app_auton_sin_10000(ang)) / 10000;
  return (tx >= 220 && tx <= (s_field_length_mm - 220) && ty >= 250 &&
          ty <= (s_field_width_mm - 250));
}

bool app_auton_is_reject_cooldown_active(void) {
  return (s_reject_cooldown_ms > 0U);
}

void app_auton_set_trap_sidestep(bool pending) {
  s_reject_turn_pending = pending;
}

void app_auton_set_field_size(int32_t length_mm, int32_t width_mm) {
  if (length_mm >= 800 && length_mm <= 4000) {
    s_field_length_mm = length_mm;
  }
  if (width_mm >= 600 && width_mm <= 3000) {
    s_field_width_mm = width_mm;
  }
}

void app_auton_get_field_size(int32_t *length_mm, int32_t *width_mm) {
  if (length_mm != NULL) {
    *length_mm = s_field_length_mm;
  }
  if (width_mm != NULL) {
    *width_mm = s_field_width_mm;
  }
}

void app_auton_start_mission(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  app_odometry_Reset();
  app_odometry_SetPose(START_X_OFFSET_MM, START_Y_OFFSET_MM, 90);
  app_pid_Reset();
  bsp_servo_close();
  st->can_state = CAN_STATE_IDLE;
  st->nav_mode = NAV_MODE_AUTO;
  st->mission_state = MISSION_STATE_PROCESS;
  st->mission_start_tick = xTaskGetTickCount();
  st->mission_start_dist_mm = 0;
  st->cans_gripped = 0U;
  st->can_counter = 0U;
  st->collected_mask = 0U;
  s_carrying_can = false;
  s_reject_turn_pending = false;
  s_start_servo_relaxed = false;
  s_reject_cooldown_ms = 0U;
  s_mission_elapsed_ms = 0U;
  s_obs_confirm = 0U;
  s_obs_stuck_count = 0U;
  s_wall_tof_cnt = 0U;
  s_wall_avoid_cnt = 0U;
  int32_t align_dist = PRV_CENTER_Y_MM() - START_Y_OFFSET_MM;
  if (align_dist < 0) {
    align_dist = 0;
  }
  app_pid_SetTarget(align_dist, 90, 40);
  st->auton_state = AUTON_START_ALIGN;
  s_auton_timer_ms = 0U;
  bsp_bt_printf("[HAL-95] DEPART COIN (%d,%d,90) -> Y=%ld\r\n",
                START_X_OFFSET_MM, START_Y_OFFSET_MM,
                (long)PRV_CENTER_Y_MM());
}

void app_auton_start_cooldown(uint32_t ms) { s_reject_cooldown_ms = ms; }

void app_auton_resume_explore(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  st->can_state = CAN_STATE_IDLE;
  if (s_reject_turn_pending) {
    s_reject_turn_pending = false;
    s_reject_cooldown_ms = REJECT_COOLDOWN_MS;
    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    int16_t offset_deg = (pose.y_mm < PRV_CENTER_Y_MM()) ? 90 : -90;
    s_reject_hdg = prv_wrap_deg((int32_t)pose.theta_deg + (int32_t)offset_deg);
    app_pid_SetTarget(pose.distance_mm, s_reject_hdg, 32);
    st->auton_state = AUTON_REJECT_TURN;
    s_auton_timer_ms = 0U;
    bsp_bt_printf("[HAL-95] REJET -> PIVOT %d DEG\r\n", (int)offset_deg);
    return;
  }
  prv_start_corridor(s_corridor_idx);
}

void app_auton_start_deliver(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  st->can_state = CAN_STATE_IDLE;
  s_carrying_can = true;
  s_obs_confirm = 0U;
  s_obs_stuck_count = 0U;
  s_auton_target.x_mm = PRV_DELIVER_LINE_X();
  int32_t y_slot =
      DELIVER_Y_BASE_MM + ((int32_t)(st->can_counter % 6U) * DELIVER_Y_STEP_MM);
  if (y_slot > s_field_width_mm - 150) {
    y_slot = s_field_width_mm - 150;
  }
  s_auton_target.y_mm = y_slot;
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  s_auton_target_hdg = prv_atan2_deg(s_auton_target.y_mm - pose.y_mm,
                                     s_auton_target.x_mm - pose.x_mm);
  app_pid_SetTarget(pose.distance_mm, s_auton_target_hdg, 32);
  st->auton_state = AUTON_DELIVER_TURN;
  s_auton_timer_ms = 0U;
  bsp_bt_printf("[HAL-95] DELIVER -> (%ld,%ld)\r\n", (long)s_auton_target.x_mm,
                (long)s_auton_target.y_mm);
}

void app_auton_step(uint32_t dt_ms) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (st->nav_mode != NAV_MODE_AUTO ||
      st->mission_state != MISSION_STATE_PROCESS) {
    return;
  }

  s_mission_elapsed_ms += dt_ms;
  if (s_reject_cooldown_ms > 0U && st->auton_state == AUTON_PATROL_DRIVE) {
    if (dt_ms >= s_reject_cooldown_ms) {
      s_reject_cooldown_ms = 0U;
    } else {
      s_reject_cooldown_ms -= dt_ms;
    }
  }

  /* Garde odométrique souple : ne préempte jamais une saisie en cours ni une
   * livraison */
  if (st->can_state != CAN_STATE_IDLE) {
    return;
  }

  if (!s_carrying_can && s_mission_elapsed_ms >= MISSION_MAX_DURATION_MS) {
    bsp_bt_send("[HAL-95] TIMEOUT MISSION 5MIN\r\n");
    prv_enter_mission_complete();
    return;
  }

  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  uint16_t dl = 65535U, dr = 65535U;
  bsp_tof_read_distances(&dl, &dr);
  uint16_t dc = bsp_tof_read_center();

  switch (st->auton_state) {
  case AUTON_START_ALIGN: {
    s_auton_timer_ms += dt_ms;
    if (!s_start_servo_relaxed && s_auton_timer_ms >= 400U) {
      s_start_servo_relaxed = true;
      bsp_servo_relax();
    }
    if (app_pid_IsTargetReached() || pose.y_mm >= PRV_CENTER_Y_MM() ||
        s_auton_timer_ms >= 8000U) {
      app_pid_Stop();
      bsp_servo_open();
      bsp_bt_send("[HAL-95] Y=L/2 ATTEINT -> OUVERTURE PINCE\r\n");
      prv_start_corridor(0U);
    }
    break;
  }

  case AUTON_PATROL_TURN: {
    s_auton_timer_ms += dt_ms;
    int32_t err = (int32_t)prv_wrap_deg((int32_t)s_auton_target_hdg -
                                        (int32_t)pose.theta_deg);
    if (err < 0) {
      err = -err;
    }
    if (err <= 5 || s_auton_timer_ms >= 2200U) {
      int32_t dist = prv_dist_to_target_mm(&pose);
      app_pid_SetTarget(pose.distance_mm + dist, s_auton_target_hdg, 40);
      st->auton_state = AUTON_PATROL_DRIVE;
      s_auton_timer_ms = 0U;
      s_wall_tof_cnt = 0U;
    }
    break;
  }

  case AUTON_PATROL_DRIVE: {
    s_auton_timer_ms += dt_ms;
    bool wall_tof = ((dl > 0U && dl < 160U && dr > 0U && dr < 160U) ||
                     (dc > 0U && dc < 130U &&
                      ((dl > 0U && dl < 180U) || (dr > 0U && dr < 180U))));
    if (wall_tof) {
      if (s_wall_tof_cnt < 3U) {
        s_wall_tof_cnt++;
      }
    } else {
      s_wall_tof_cnt = 0U;
    }

    if (s_wall_tof_cnt >= 3U) {
      s_wall_tof_cnt = 0U;
      app_pid_Stop();
      bsp_motors_set_speed_int(-24, -24);
      st->auton_state = AUTON_WALL_AVOID;
      s_auton_timer_ms = 0U;
      bsp_bt_send("[HAL-95] MUR ToF EN PATROUILLE -> RECUL\r\n");
      break;
    }

    int32_t rem = prv_dist_to_target_mm(&pose);
    if (app_pid_IsTargetReached() || rem <= 50 || s_auton_timer_ms >= 20000U) {
      app_pid_Stop();
      prv_start_corridor((uint8_t)(s_corridor_idx + 1U));
    }
    break;
  }

  case AUTON_WALL_AVOID: {
    s_auton_timer_ms += dt_ms;
    if (s_auton_timer_ms >= 420U) {
      bsp_motors_stop();
      s_wall_avoid_cnt++;
      if (s_wall_avoid_cnt >= MAX_WALL_AVOIDS_PER_LANE) {
        prv_start_corridor((uint8_t)(s_corridor_idx + 1U));
      } else {
        prv_set_corridor_target(s_corridor_idx);
        app_pid_SetTarget(pose.distance_mm, s_auton_target_hdg, 32);
        st->auton_state = AUTON_PATROL_TURN;
        s_auton_timer_ms = 0U;
      }
    }
    break;
  }

  case AUTON_REJECT_TURN: {
    s_auton_timer_ms += dt_ms;
    int32_t err =
        (int32_t)prv_wrap_deg((int32_t)s_reject_hdg - (int32_t)pose.theta_deg);
    if (err < 0) {
      err = -err;
    }
    if (err <= 6 || s_auton_timer_ms >= 1400U) {
      s_obs_pass_start_dist = pose.distance_mm;
      s_wall_tof_cnt = 0U;
      app_pid_SetTarget(pose.distance_mm + 250, s_reject_hdg, 36);
      st->auton_state = AUTON_REJECT_PASS;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_REJECT_PASS: {
    s_auton_timer_ms += dt_ms;
    bool wall_tof = ((dl > 0U && dl < 160U && dr > 0U && dr < 160U) ||
                     (dc > 0U && dc < 130U));
    if (wall_tof) {
      if (s_wall_tof_cnt < 3U) {
        s_wall_tof_cnt++;
      }
    } else {
      s_wall_tof_cnt = 0U;
    }
    int32_t moved = pose.distance_mm - s_obs_pass_start_dist;
    if (s_wall_tof_cnt >= 3U || app_pid_IsTargetReached() || moved >= 220 ||
        s_auton_timer_ms >= 1600U) {
      app_pid_Stop();
      prv_start_corridor(s_corridor_idx);
    }
    break;
  }

  case AUTON_DELIVER_TURN: {
    s_auton_timer_ms += dt_ms;
    int32_t err = (int32_t)prv_wrap_deg((int32_t)s_auton_target_hdg -
                                        (int32_t)pose.theta_deg);
    if (err < 0) {
      err = -err;
    }
    if (err <= 5 || s_auton_timer_ms >= 2200U) {
      int32_t dist = prv_dist_to_target_mm(&pose);
      app_pid_SetTarget(pose.distance_mm + dist, s_auton_target_hdg, 40);
      st->auton_state = AUTON_DELIVER_DRIVE;
      s_auton_timer_ms = 0U;
      s_obs_confirm = 0U;
    }
    break;
  }

  case AUTON_DELIVER_DRIVE: {
    s_auton_timer_ms += dt_ms;
    bool obs_now = ((dc > 90U && dc < 170U) || (dl > 0U && dl < 150U) ||
                    (dr > 0U && dr < 150U));
    if (obs_now && pose.x_mm < (PRV_DELIVER_LINE_X() - 120)) {
      if (s_obs_confirm < 3U) {
        s_obs_confirm++;
      }
    } else {
      s_obs_confirm = 0U;
    }

    if (s_obs_confirm >= 3U) {
      s_obs_confirm = 0U;
      s_obs_stuck_count++;
      if (s_obs_stuck_count >= 3U && pose.x_mm >= (s_field_length_mm - 450)) {
        app_pid_SetTarget(pose.distance_mm, 0, 26);
        st->auton_state = AUTON_DELIVER_WALL_ALIGN;
        s_auton_timer_ms = 0U;
        break;
      }
      int16_t avoid_offset = (pose.y_mm < PRV_CENTER_Y_MM()) ? 45 : -45;
      s_auton_target_hdg =
          prv_wrap_deg((int32_t)pose.theta_deg + (int32_t)avoid_offset);
      app_pid_SetTarget(pose.distance_mm, s_auton_target_hdg, 32);
      st->auton_state = AUTON_DELIVER_OBSTACLE_TURN;
      s_auton_timer_ms = 0U;
      bsp_bt_send("[HAL-95] EVITEMENT OBSTACLE LIVRAISON\r\n");
      break;
    }

    int32_t rem = prv_dist_to_target_mm(&pose);
    if (app_pid_IsTargetReached() || rem <= 60 ||
        pose.x_mm >= PRV_DELIVER_LINE_X() || s_auton_timer_ms >= 22000U) {
      app_pid_SetTarget(pose.distance_mm, 0, 26);
      st->auton_state = AUTON_DELIVER_WALL_ALIGN;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_DELIVER_OBSTACLE_TURN: {
    s_auton_timer_ms += dt_ms;
    int32_t err = (int32_t)prv_wrap_deg((int32_t)s_auton_target_hdg -
                                        (int32_t)pose.theta_deg);
    if (err < 0) {
      err = -err;
    }
    if (err <= 6 || s_auton_timer_ms >= 1400U) {
      s_obs_pass_start_dist = pose.distance_mm;
      app_pid_SetTarget(pose.distance_mm + 240, s_auton_target_hdg, 34);
      st->auton_state = AUTON_DELIVER_OBSTACLE_PASS;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_DELIVER_OBSTACLE_PASS: {
    s_auton_timer_ms += dt_ms;
    int32_t moved = pose.distance_mm - s_obs_pass_start_dist;
    if (app_pid_IsTargetReached() || moved >= 220 ||
        s_auton_timer_ms >= 2000U) {
      s_auton_target_hdg = prv_atan2_deg(s_auton_target.y_mm - pose.y_mm,
                                         s_auton_target.x_mm - pose.x_mm);
      app_pid_SetTarget(pose.distance_mm, s_auton_target_hdg, 32);
      st->auton_state = AUTON_DELIVER_TURN;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_DELIVER_WALL_ALIGN: {
    s_auton_timer_ms += dt_ms;
    int32_t err = (int32_t)prv_wrap_deg(0 - (int32_t)pose.theta_deg);
    if (err < 0) {
      err = -err;
    }
    if (err <= 5 || s_auton_timer_ms >= 1200U) {
      app_pid_Stop();
      s_advance_prev_dist = pose.distance_mm;
      s_advance_stall_ms = 0U;
      bsp_motors_set_speed_int(24, 24);
      st->auton_state = AUTON_DELIVER_ADVANCE;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_DELIVER_ADVANCE: {
    s_auton_timer_ms += dt_ms;
    int32_t dstep = pose.distance_mm - s_advance_prev_dist;
    if (dstep < 0) {
      dstep = -dstep;
    }
    if (dstep < 2) {
      s_advance_stall_ms += (uint16_t)dt_ms;
    } else {
      s_advance_stall_ms = 0U;
      s_advance_prev_dist = pose.distance_mm;
    }

    int32_t diff = 0;
    bool tof_pair_valid = (dl > 0U && dl < 280U && dr > 0U && dr < 280U);
    if (tof_pair_valid) {
      diff = (int32_t)dl - (int32_t)dr;
    }

    /* Pré-alignement ToF (dl ≈ dr) tant que les 2 capteurs voient le mur */
    int32_t corr = 0;
    if (tof_pair_valid && diff > -100 && diff < 100 &&
        (diff > 12 || diff < -12)) {
      corr = diff / 4;
      if (corr > 8) {
        corr = 8;
      } else if (corr < -8) {
        corr = -8;
      }
    }
    bsp_motors_set_speed_int((int16_t)(24 - corr), (int16_t)(24 + corr));

    bool tof_aligned =
        tof_pair_valid && dl <= 110U && dr <= 110U && diff >= -15 && diff <= 15;
    bool at_wall =
        tof_aligned || (s_advance_stall_ms >= 250U && s_auton_timer_ms >= 300U);
    if (at_wall || s_auton_timer_ms >= 2000U) {
      bsp_motors_stop();
      /* Recalage mural physique : X au slot de dépôt, cap à 0° */
      app_odometry_SetPose(PRV_DELIVER_SLOT_X(), pose.y_mm, 0);

      bsp_servo_open();
      s_carrying_can = false;
      st->can_counter++;
      bsp_neopixel_clear();
      bsp_neopixel_show();
      bsp_bt_printf("DELIVERED,%u,%ld,%ld\r\n", (unsigned)st->can_counter,
                    (long)PRV_DELIVER_SLOT_X(), (long)pose.y_mm);
      bsp_bt_printf("[HAL-95] CANETTE #%u DEPOSEE + RECALAGE MUR\r\n",
                    (unsigned)st->can_counter);
      st->auton_state = AUTON_DELIVER_OPEN_WAIT;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_DELIVER_OPEN_WAIT: {
    s_auton_timer_ms += dt_ms;
    if (s_auton_timer_ms >= 500U) {
      s_leave_rev_start_dist = pose.distance_mm;
      bsp_motors_set_speed_int(-26, -26);
      st->auton_state = AUTON_LEAVE_REVERSE;
      s_auton_timer_ms = 0U;
    }
    break;
  }

  case AUTON_LEAVE_REVERSE: {
    s_auton_timer_ms += dt_ms;
    int32_t rev = s_leave_rev_start_dist - pose.distance_mm;
    if (rev >= 200 || s_auton_timer_ms >= 1200U) {
      bsp_motors_stop();
      app_auton_resume_explore();
    }
    break;
  }

  default:
    st->auton_state = AUTON_IDLE;
    break;
  }
}
