/*
 * app_fsm.c
 *
 * Active Object Run-to-Completion (app_fsm_handle_event) et
 * machine d'approche / spectrométrie différentielle
 * (app_fsm_can_approach_step). Couche APP pure : arithmétique 100% entière,
 * zéro float, zéro malloc.
 */

#include "app_fsm.h"
#include "app_auton.h"
#include "app_bt.h"
#include "app_interface.h"
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp.h"
#include "bsp_oled.h"

#include <stdio.h>

static app_runtime_state_t s_state = {.mission_state = MISSION_STATE_SLEEP,
                                      .target_can = TARGET_CAN_NONE,
                                      .nav_mode = NAV_MODE_MANUAL,
                                      .oled_page = OLED_PAGE_AUTO,
                                      .target_mask = TARGET_MASK_RED,
                                      .oled_eye_style = OLED_EYE_HAL9000,
                                      .prelaunch_state = PRELAUNCH_IDLE,
                                      .manual_power_pct = 100U,
                                      .gripper_angle = 90U,
                                      .can_state = CAN_STATE_IDLE,
                                      .auton_state = AUTON_IDLE};

static uint32_t s_can_timer_ms = 0;
static uint16_t s_approach_lost_ms = 0;
static uint16_t s_approach_stall_ms = 0;
static uint8_t s_approach_prox_cnt = 0;
static uint8_t s_approach_wall_cnt = 0;
static int32_t s_approach_prev_dist = 0;
static uint8_t s_pivot_lock_cnt = 0;
static uint16_t s_amb_r = 0, s_amb_g = 0, s_amb_b = 0, s_amb_c = 0,
                s_amb_prox = 0;
static uint16_t s_illum_r = 0, s_illum_g = 0, s_illum_b = 0, s_illum_c = 0,
                s_illum_prox = 0;
static uint8_t s_spectro_retry = 0;
static uint8_t s_spectro_pass = 0;
static bsp_detected_color_t s_spectro_votes[3] = {
    BSP_COLOR_UNKNOWN, BSP_COLOR_UNKNOWN, BSP_COLOR_UNKNOWN};
static bool s_spectro_nudged = false;
static bool s_approach_leds_on = false;
static bool s_np_pending = false;
static uint32_t s_np_wait_ms = 0;
static int32_t s_trap_rev_start_dist = 0;

static void prv_spectro_set_leds(uint8_t r, uint8_t g, uint8_t b) {
  if (r == 0U && g == 0U && b == 0U) {
    bsp_neopixel_clear();
  } else {
    bsp_neopixel_fill(r, g, b);
  }
  s_np_pending = !bsp_neopixel_show();
  s_np_wait_ms = 0;
}

static void prv_enter_approach_forward(void) {
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  s_can_timer_ms = 0;
  s_approach_lost_ms = 0;
  s_approach_stall_ms = 0;
  s_approach_prox_cnt = 0;
  s_approach_wall_cnt = 0;
  s_approach_leds_on = false;
  s_approach_prev_dist = pose.distance_mm;
  bsp_motors_set_speed_int(34, 34);
  s_state.can_state = CAN_STATE_APPROACH_FORWARD;
}

static void prv_enter_spectro_amb(void) {
  bsp_motors_stop();
  app_fsm_trigger_brake_pulse();
  prv_spectro_set_leds(25, 25, 25);
  s_can_timer_ms = 0;
  s_spectro_retry = 0;
  s_spectro_pass = 0;
  s_spectro_nudged = false;
  s_state.can_state = CAN_STATE_SPECTRO_ILLUM_WAIT;
}

static void prv_enter_trap_avoid(void) {
  bsp_motors_stop();
  bsp_neopixel_clear();
  bsp_neopixel_show();
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  s_trap_rev_start_dist = pose.distance_mm;
  bsp_motors_set_speed_int(-28, -28);
  s_can_timer_ms = 0;
  s_state.can_state = CAN_STATE_TRAP_AVOIDING;
}

void app_fsm_init(TimerHandle_t menu_idle_timer, TimerHandle_t motor_wd_timer) {
  s_state.mission_state = MISSION_STATE_SLEEP;
  s_state.target_can = TARGET_CAN_NONE;
  s_state.nav_mode = NAV_MODE_MANUAL;
  s_state.can_state = CAN_STATE_IDLE;
  s_state.auton_state = AUTON_IDLE;
  s_state.motor_watchdog_active = false;
  s_state.telemetry_streaming = false;
  s_state.manual_color_active = false;
  s_state.manual_power_pct = 100U;
  s_state.gripper_angle = 90U;
  s_state.test_drive_active = false;
  s_state.menu_idle_timer = menu_idle_timer;
  s_state.motor_wd_timer = motor_wd_timer;
}

app_runtime_state_t *app_fsm_get_state(void) { return &s_state; }

void app_fsm_trigger_brake_pulse(void) {
  s_state.brake_active = true;
  s_state.brake_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(1200);
  bsp_bt_send_battery(bsp_power_get_soc(), bsp_power_get_voltage_mv(),
                      bsp_power_get_current_ma(), bsp_power_is_charging(),
                      true);
}

void app_fsm_handle_event(const app_event_t *evt) {
  if (evt == NULL) {
    return;
  }

  switch (evt->type) {
  case EVT_START:
  case EVT_BT_CMD_START_MISSION:
    if (s_state.target_can == TARGET_CAN_NONE) {
      s_state.target_can = TARGET_CAN_RED;
      s_state.target_mask = TARGET_MASK_RED;
    }
    app_auton_start_mission();
    bsp_bt_send("[HAL-95] MISSION START\r\n");
    break;

  case EVT_USER_BTN_CLICK:
    app_interface_handle_btn_click();
    break;

  case EVT_USER_BTN_LONG_PRESS_1S:
  case EVT_USER_BTN_LONG_PRESS_3S:
    app_interface_handle_btn_long();
    break;

  case EVT_EMERGENCY_STOP:
  case EVT_BT_CMD_STOP:
    if (s_state.mission_state == MISSION_STATE_PROCESS) {
      bsp_servo_open();
    }
    s_state.test_drive_active = false;
    bsp_motors_stop();
    app_pid_Stop();
    s_state.can_state = CAN_STATE_IDLE;
    s_state.auton_state = AUTON_IDLE;
    s_state.mission_state = MISSION_STATE_SLEEP;
    s_state.nav_mode = NAV_MODE_MANUAL;
    s_state.motor_watchdog_active = false;
    if (s_state.motor_wd_timer != NULL)
      xTimerStop(s_state.motor_wd_timer, 0);
    app_fsm_trigger_brake_pulse();
    bsp_neopixel_clear();
    bsp_neopixel_show();
    bsp_bt_send("[HAL-95] Motors STOP\r\n");
    break;

  case EVT_POWER_OFF_REQUEST:
    bsp_bt_send("[HAL-95] SHUTDOWN -> SHIP MODE (0 mA). Goodbye, Dave.\r\n");
    bsp_motors_stop();
    bsp_servo_relax();
    bsp_buzzer_stop();
    s_state.can_state = CAN_STATE_IDLE;
    s_state.mission_state = MISSION_STATE_SLEEP;
    s_state.motor_watchdog_active = false;
    bsp_neopixel_clear();
    bsp_neopixel_show();
    bsp_buzzer_beep(440, 80);
    bsp_power_off();
    break;

  case EVT_BT_CMD_MOTORS: {
    s_state.nav_mode = NAV_MODE_MANUAL;
    s_state.can_state = CAN_STATE_IDLE;
    s_state.test_drive_active = false;
    int16_t vg = (int16_t)(((int32_t)(int16_t)(int32_t)evt->param *
                            (int32_t)s_state.manual_power_pct) /
                           100);
    int16_t vd = (int16_t)(((int32_t)(int16_t)evt->param2 *
                            (int32_t)s_state.manual_power_pct) /
                           100);
    bsp_motors_set_speed_int(vg, vd);
    if (vg != 0 || vd != 0) {
      s_state.last_motor_cmd_tick = xTaskGetTickCount();
      s_state.motor_watchdog_active = true;
      if (s_state.motor_wd_timer != NULL)
        xTimerReset(s_state.motor_wd_timer, 0);
    } else {
      s_state.motor_watchdog_active = false;
      if (s_state.motor_wd_timer != NULL)
        xTimerStop(s_state.motor_wd_timer, 0);
      app_fsm_trigger_brake_pulse();
    }
    break;
  }

  case EVT_BT_CMD_GRIPPER: {
    uint32_t act = evt->param;
    char gmsg[64];
    if (act == 254) {
      bsp_servo_sweep();
      bsp_bt_send("[HAL-95] Gripper SWEEP 0-180 deg lance\r\n");
    } else if (act == 255) {
      bsp_servo_relax();
      bsp_bt_send("[HAL-95] Gripper RELAX (PWM desactive)\r\n");
    } else if (act == 253) {
      snprintf(gmsg, sizeof(gmsg), "[HAL-95] Gripper: %u deg\r\n",
               bsp_servo_get_angle());
      bsp_bt_send(gmsg);
    } else if (act == 251) {
      if (s_state.gripper_angle <= 175)
        s_state.gripper_angle += 5;
      else
        s_state.gripper_angle = 180;
      bsp_servo_set_angle(s_state.gripper_angle);
      snprintf(gmsg, sizeof(gmsg), "[HAL-95] Gripper: %u deg\r\n",
               s_state.gripper_angle);
      bsp_bt_send(gmsg);
    } else if (act == 252) {
      if (s_state.gripper_angle >= 5)
        s_state.gripper_angle -= 5;
      else
        s_state.gripper_angle = 0;
      bsp_servo_set_angle(s_state.gripper_angle);
      snprintf(gmsg, sizeof(gmsg), "[HAL-95] Gripper: %u deg\r\n",
               s_state.gripper_angle);
      bsp_bt_send(gmsg);
    } else {
      s_state.gripper_angle = (uint8_t)act;
      if (s_state.gripper_angle >= 150U) {
        bsp_servo_close();
      } else if (s_state.gripper_angle <= 60U) {
        bsp_servo_open();
      } else {
        bsp_servo_set_angle(s_state.gripper_angle);
      }
      snprintf(gmsg, sizeof(gmsg), "[HAL-95] Gripper: %u deg\r\n",
               s_state.gripper_angle);
      bsp_bt_send(gmsg);
    }
    break;
  }

  case EVT_BT_CMD_BUZZER_MELODY:
    bsp_buzzer_play_melody((buzzer_melody_id_t)evt->param);
    bsp_bt_send("[HAL-95] Buzzer Melody OK\r\n");
    break;

  case EVT_BT_CMD_BUZZER_TONE:
    bsp_buzzer_beep((uint16_t)evt->param, (uint32_t)evt->param2);
    bsp_bt_send("[HAL-95] Buzzer Beep OK\r\n");
    break;

  case EVT_BT_CMD_BUZZER_STOP:
    bsp_buzzer_stop();
    bsp_bt_send("[HAL-95] Buzzer STOP\r\n");
    break;

  case EVT_BT_CMD_MANUAL_COLOR:
    s_state.manual_color_active = (evt->param2 != 0);
    s_state.manual_color_r = (uint8_t)((evt->param >> 16) & 0xFF);
    s_state.manual_color_g = (uint8_t)((evt->param >> 8) & 0xFF);
    s_state.manual_color_b = (uint8_t)(evt->param & 0xFF);
    if (s_state.manual_color_active) {
      bsp_bt_send("[HAL-95] NeoPixel Color OK\r\n");
    } else {
      bsp_neopixel_clear();
      bsp_neopixel_show();
      bsp_bt_send("[HAL-95] NeoPixel OFF\r\n");
    }
    break;

  case EVT_BT_CMD_OLED_PAGE:
    s_state.oled_page = (app_oled_page_t)evt->param;
    bsp_bt_send("[HAL-95] OLED Page OK\r\n");
    break;

  case EVT_BT_CMD_OLED_EYE:
    s_state.oled_eye_style = (app_oled_eye_style_t)evt->param;
    s_state.oled_page = OLED_PAGE_EYE;
    bsp_bt_send("[HAL-95] OLED Eye OK\r\n");
    break;

  case EVT_BT_CMD_OLED_POWER:
    bsp_oled_SetPower(evt->param != 0);
    bsp_bt_send(evt->param ? "[HAL-95] OLED ON\r\n" : "[HAL-95] OLED OFF\r\n");
    break;

  case EVT_BT_CMD_OLED_MSG:
    s_state.oled_msg_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(4000);
    bsp_bt_send("[HAL-95] OLED Msg OK\r\n");
    break;

  case EVT_BT_CMD_TARGET_MASK: {
    uint8_t mask = (uint8_t)evt->param;
    s_state.target_mask = mask;
    if (mask & TARGET_MASK_RED)
      s_state.target_can = TARGET_CAN_RED;
    else if (mask & TARGET_MASK_GREEN)
      s_state.target_can = TARGET_CAN_GREEN;
    else if (mask & TARGET_MASK_BLUE)
      s_state.target_can = TARGET_CAN_BLUE;
    else
      s_state.target_can = TARGET_CAN_NONE;
    s_state.oled_page = OLED_PAGE_TARGETS;
    if (mask != 0U) {
      s_state.select_anim_mask = mask;
      s_state.select_anim_until = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
      bsp_buzzer_beep(1400, 30);
    } else {
      s_state.select_anim_until = 0;
      bsp_buzzer_beep(1000, 30);
    }
    app_bt_send_target_mask(mask);
    break;
  }

  case EVT_BT_CMD_STREAM_ON:
    s_state.telemetry_streaming = true;
    s_state.last_stream_tick = xTaskGetTickCount();
    bsp_bt_send("[HAL-95] Telemetry Stream ON (100 ms)\r\n");
    break;

  case EVT_BT_CMD_STREAM_OFF:
    s_state.telemetry_streaming = false;
    bsp_bt_send("[HAL-95] Telemetry Stream OFF\r\n");
    break;

  case EVT_BT_CMD_SENS_QUERY:
    bsp_sensors_send_telemetry();
    break;

  case EVT_BT_CMD_INFO:
    bsp_info_send((bsp_info_target_t)evt->param);
    break;

  case EVT_BT_CMD_ENC_RESET:
    app_odometry_Reset();
    app_pid_Reset();
    bsp_bt_send("[HAL-95] Encoders & Odometry RESET OK\r\n");
    break;

  case EVT_BT_CMD_MODE_VISION:
    s_state.nav_mode = NAV_MODE_VISION;
    s_state.can_state = CAN_STATE_IDLE;
    s_state.mission_state = MISSION_STATE_SLEEP;
    bsp_motors_stop();
    app_pid_Stop();
    bsp_bt_send("[HAL-95] MODE: VISION (Algo HSV actif)\r\n");
    break;

  case EVT_BT_CMD_MODE_AUTO:
    app_auton_start_mission();
    bsp_bt_send("[HAL-95] MODE: AUTO (Mission autonome active)\r\n");
    break;

  case EVT_BT_CMD_MODE_MANUAL:
    s_state.nav_mode = NAV_MODE_MANUAL;
    s_state.can_state = CAN_STATE_IDLE;
    s_state.auton_state = AUTON_IDLE;
    s_state.mission_state = MISSION_STATE_SLEEP;
    bsp_motors_stop();
    app_pid_Stop();
    bsp_bt_send("[HAL-95] MODE: MANUAL (Pilotage BT exclusif)\r\n");
    break;

  case EVT_TOF_CAN_DETECTED_LEFT: {
    if (s_state.nav_mode == NAV_MODE_AUTO &&
        s_state.mission_state == MISSION_STATE_PROCESS &&
        s_state.can_state == CAN_STATE_IDLE) {
      app_pid_Stop();
      bsp_servo_open();
      bsp_neopixel_fill(15, 15, 15);
      bsp_neopixel_show();

      uint16_t dc = bsp_tof_read_center();
      if (evt->param2 == 1U || (dc > 0U && dc <= 250U)) {
        bsp_bt_send("[HAL-95] TOF_CENTER -> APPROCHE DIRECTE\r\n");
        prv_enter_approach_forward();
      } else {
        bsp_bt_send("[HAL-95] CANETTE ToF GAUCHE -> PIVOT\r\n");
        bsp_motors_set_speed_int(-28, 28);
        s_can_timer_ms = 0;
        s_pivot_lock_cnt = 0;
        s_state.can_state = CAN_STATE_PIVOT_LEFT;
      }
    }
    break;
  }

  case EVT_TOF_CAN_DETECTED_RIGHT: {
    if (s_state.nav_mode == NAV_MODE_AUTO &&
        s_state.mission_state == MISSION_STATE_PROCESS &&
        s_state.can_state == CAN_STATE_IDLE) {
      app_pid_Stop();
      bsp_servo_open();
      bsp_neopixel_fill(15, 15, 15);
      bsp_neopixel_show();

      uint16_t dc = bsp_tof_read_center();
      if (dc > 0U && dc <= 250U) {
        prv_enter_approach_forward();
      } else {
        bsp_bt_send("[HAL-95] CANETTE ToF DROIT -> PIVOT\r\n");
        bsp_motors_set_speed_int(28, -28);
        s_can_timer_ms = 0;
        s_pivot_lock_cnt = 0;
        s_state.can_state = CAN_STATE_PIVOT_RIGHT;
      }
    }
    break;
  }

  case EVT_BT_CMD_CAN_APPROACH:
    bsp_servo_open();
    bsp_neopixel_fill(15, 15, 15);
    bsp_neopixel_show();
    prv_enter_approach_forward();
    break;

  case EVT_BT_CMD_SPECTRO:
    bsp_motors_stop();
    bsp_neopixel_fill(10, 10, 10);
    bsp_neopixel_show();
    s_can_timer_ms = 0;
    s_spectro_retry = 0;
    s_spectro_pass = 0;
    s_spectro_nudged = false;
    s_state.can_state = CAN_STATE_SPECTRO_ILLUM_WAIT;
    break;

  case EVT_TOF_OBSTACLE_DETECTED:
    break;

  case EVT_CAN_DETECTED_IN_GRIPPER: {
    bsp_detected_color_t col = (bsp_detected_color_t)evt->param;
    if (col == BSP_COLOR_RED)
      bsp_neopixel_fill(40, 0, 0);
    else if (col == BSP_COLOR_GREEN)
      bsp_neopixel_fill(0, 40, 0);
    else if (col == BSP_COLOR_BLUE)
      bsp_neopixel_fill(0, 0, 40);
    bsp_neopixel_show();
    break;
  }

  case EVT_MISSION_COMPLETE:
    bsp_motors_stop();
    if (s_state.mission_start_tick != 0) {
      s_state.last_mission_duration_s =
          (uint32_t)((xTaskGetTickCount() - s_state.mission_start_tick) /
                     configTICK_RATE_HZ);
      odometry_pose_t pose;
      app_odometry_GetPose(&pose);
      s_state.last_mission_dist_mm =
          (pose.distance_mm >= s_state.mission_start_dist_mm)
              ? (pose.distance_mm - s_state.mission_start_dist_mm)
              : 0;
    }
    s_state.mission_state = MISSION_STATE_COMPLETE;
    bsp_buzzer_play_victory_jingle();
    app_bt_send_mission_chrono("MISSION TERMINEE");
    break;

  case EVT_BATTERY_LOW:
    bsp_buzzer_play_error_alert();
    break;

  case EVT_OLED_MENU_TIMEOUT:
    if (s_state.oled_page == OLED_PAGE_MENU &&
        s_state.prelaunch_state == PRELAUNCH_IDLE) {
      s_state.oled_page = OLED_PAGE_AUTO;
    }
    break;

  case EVT_MOTOR_WATCHDOG:
    if (s_state.motor_watchdog_active) {
      s_state.motor_watchdog_active = false;
      bsp_motors_stop();
      app_fsm_trigger_brake_pulse();
      bsp_bt_send("[HAL-95] Watchdog expire -> Motors STOP\r\n");
    }
    break;

  default:
    break;
  }
}

void app_fsm_can_approach_step(uint32_t dt_ms) {
  if (s_state.nav_mode != NAV_MODE_AUTO ||
      s_state.mission_state != MISSION_STATE_PROCESS ||
      s_state.can_state == CAN_STATE_IDLE) {
    return;
  }

  switch (s_state.can_state) {
  case CAN_STATE_PIVOT_LEFT:
  case CAN_STATE_PIVOT_RIGHT: {
    s_can_timer_ms += dt_ms;
    uint16_t dc = bsp_tof_read_center();

    if (dc > 0U && dc <= 380U) {
      if (s_pivot_lock_cnt < 7U) {
        s_pivot_lock_cnt++;
      }
      if (s_pivot_lock_cnt >= 7U) {
        s_pivot_lock_cnt = 0;
        bsp_bt_send("[HAL-95] TOF_CENTER LOCK -> AVANCE\r\n");
        prv_enter_approach_forward();
      }
    } else {
      s_pivot_lock_cnt = 0;
    }
    if (s_state.can_state != CAN_STATE_APPROACH_FORWARD &&
        s_can_timer_ms >= 1600U) {
      s_pivot_lock_cnt = 0;
      bsp_bt_send("[HAL-95] PIVOT TIMEOUT -> REPRISE PATROUILLE\r\n");
      bsp_motors_stop();
      bsp_neopixel_clear();
      bsp_neopixel_show();
      s_state.can_state = CAN_STATE_IDLE;
      app_auton_start_cooldown(1500U);
      app_auton_resume_explore();
    }
    break;
  }

  case CAN_STATE_APPROACH_FORWARD: {
    s_can_timer_ms += dt_ms;
    uint16_t dc = bsp_tof_read_center();
    uint16_t dl = 65535U;
    uint16_t dr = 65535U;
    bsp_tof_read_distances(&dl, &dr);
    uint16_t prox = bsp_color_get_proximity();

    if (dc > 420U && prox < 20U) {
      s_approach_lost_ms += (uint16_t)dt_ms;
    } else {
      s_approach_lost_ms = 0U;
    }

    if (dc >= 16U && dc <= 58U && prox >= 60U) {
      if (s_approach_prox_cnt < 3U) {
        s_approach_prox_cnt++;
      }
    } else {
      s_approach_prox_cnt = 0U;
    }

    if (dl > 0U && dl < 65U && dr > 0U && dr < 65U && dc > 120U) {
      if (s_approach_wall_cnt < 2U) {
        s_approach_wall_cnt++;
      }
    } else {
      s_approach_wall_cnt = 0U;
    }

    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    int32_t dstep = pose.distance_mm - s_approach_prev_dist;
    if (dstep < 0) {
      dstep = -dstep;
    }
    if (dstep < 2) {
      s_approach_stall_ms += (uint16_t)dt_ms;
    } else {
      s_approach_stall_ms = 0U;
      s_approach_prev_dist = pose.distance_mm;
    }

    bool close_can_contact =
        (prox >= 180U) || (s_approach_prox_cnt >= 3U);

    if (close_can_contact) {
      bsp_bt_send("[HAL-95] CONTACT CANETTE -> SPECTROMETRIE DIFF\r\n");
      prv_enter_spectro_amb();
    } else if (s_approach_wall_cnt >= 2U) {
      bsp_bt_send("[HAL-95] MUR DETECTE EN APPROCHE -> RECUL DEGAGEMENT\r\n");
      prv_enter_trap_avoid();
    } else if (s_approach_stall_ms >= 320U) {
      if (dc >= 16U && dc <= 75U && prox >= 120U) {
        bsp_bt_send("[HAL-95] CONTACT CANETTE (STALL) -> SPECTROMETRIE DIFF\r\n");
        prv_enter_spectro_amb();
      } else {
        bsp_bt_send("[HAL-95] BLOCAGE APPROCHE -> RECUL DEGAGEMENT\r\n");
        prv_enter_trap_avoid();
      }
    } else if (s_approach_lost_ms >= 350U) {
      bsp_bt_send("[HAL-95] FAUX ECHO ToF -> REPRISE PATROUILLE\r\n");
      bsp_motors_stop();
      bsp_neopixel_clear();
      bsp_neopixel_show();
      s_approach_lost_ms = 0U;
      s_state.can_state = CAN_STATE_IDLE;
      app_auton_resume_explore();
    } else if (s_can_timer_ms >= 5000U) {
      if (prox >= 165U || (dc >= 16U && dc <= 75U && prox >= 35U)) {
        prv_enter_spectro_amb();
      } else {
        bsp_bt_send("[HAL-95] APPROCHE TIMEOUT -> RECUL DEGAGEMENT\r\n");
        prv_enter_trap_avoid();
      }
    } else {
      if (dc > 0U && dc <= 150U && !s_approach_leds_on) {
        bsp_neopixel_fill(20, 20, 20);
        if (bsp_neopixel_show()) {
          s_approach_leds_on = true;
        }
      }
      int16_t spd = (dc > 0U && dc <= 140U) ? 26 : 34;
      int16_t l_spd = spd;
      int16_t r_spd = spd;
      /* Recentrage actif sur les ToF lateraux tant que la canette est devant la pince */
      if (dc > 90U && dc <= 420U) {
        bool left_bias = (dl > 0U && dl <= 320U && dl <= (uint16_t)(dc + 40U) &&
                          (dr > (uint16_t)(dl + 45U) || dr > 420U));
        bool right_bias = (dr > 0U && dr <= 320U && dr <= (uint16_t)(dc + 40U) &&
                           (dl > (uint16_t)(dr + 45U) || dl > 420U));
        if (left_bias && !right_bias) {
          l_spd = spd - 12;
        } else if (right_bias && !left_bias) {
          r_spd = spd - 12;
        }
      }
      bsp_motors_set_speed_int(l_spd, r_spd);
    }
    break;
  }

  case CAN_STATE_SPECTRO_ILLUM_WAIT:
    if (s_np_pending) {
      s_np_pending = !bsp_neopixel_show();
      s_np_wait_ms += dt_ms;
      if (s_np_pending && s_np_wait_ms < 100U) {
        s_can_timer_ms = 0;
        break;
      }
      s_np_pending = false;
    }
    s_can_timer_ms += dt_ms;
    if (s_can_timer_ms >= 120U) {
      bsp_color_read_raw(&s_illum_r, &s_illum_g, &s_illum_b, &s_illum_c,
                         &s_illum_prox);
      prv_spectro_set_leds(0, 0, 0);
      s_can_timer_ms = 0;
      s_state.can_state = CAN_STATE_SPECTRO_AMB_WAIT;
    }
    break;

  case CAN_STATE_SPECTRO_AMB_WAIT:
    if (s_np_pending) {
      s_np_pending = !bsp_neopixel_show();
      s_np_wait_ms += dt_ms;
      if (s_np_pending && s_np_wait_ms < 100U) {
        s_can_timer_ms = 0;
        break;
      }
      s_np_pending = false;
    }
    s_can_timer_ms += dt_ms;
    if (s_can_timer_ms >= 120U) {
      bsp_color_read_raw(&s_amb_r, &s_amb_g, &s_amb_b, &s_amb_c, &s_amb_prox);
      bsp_detected_color_t col = bsp_color_classify_differential(
          s_illum_r, s_illum_g, s_illum_b, s_illum_c, s_amb_r, s_amb_g, s_amb_b,
          s_amb_c);
      if (col == BSP_COLOR_UNKNOWN && s_amb_prox >= 120U) {
        bsp_detected_color_t direct_col = bsp_color_classify_differential(
            s_illum_r, s_illum_g, s_illum_b, s_illum_c, 0U, 0U, 0U, 0U);
        if (direct_col == BSP_COLOR_RED || direct_col == BSP_COLOR_GREEN ||
            direct_col == BSP_COLOR_BLUE) {
          col = direct_col;
        }
      }
      if (s_spectro_pass < 3U) {
        s_spectro_votes[s_spectro_pass] = col;
        s_spectro_pass++;
      }
      if (s_spectro_pass == 1U) {
        prv_spectro_set_leds(25, 25, 25);
        s_can_timer_ms = 0;
        s_state.can_state = CAN_STATE_SPECTRO_ILLUM_WAIT;
      } else if (s_spectro_pass == 2U) {
        if (s_spectro_votes[0] == s_spectro_votes[1] &&
            s_spectro_votes[0] != BSP_COLOR_UNKNOWN) {
          s_state.can_state = CAN_STATE_CLASSIFY;
        } else if (!s_spectro_nudged && bsp_color_get_proximity() < 210U) {
          s_spectro_nudged = true;
          prv_spectro_set_leds(25, 25, 25);
          bsp_motors_set_speed_int(16, 16);
          s_can_timer_ms = 0;
          s_state.can_state = CAN_STATE_SPECTRO_NUDGE;
        } else {
          prv_spectro_set_leds(25, 25, 25);
          s_can_timer_ms = 0;
          s_state.can_state = CAN_STATE_SPECTRO_ILLUM_WAIT;
        }
      } else {
        s_state.can_state = CAN_STATE_CLASSIFY;
      }
    }
    break;

  case CAN_STATE_SPECTRO_NUDGE:
    s_can_timer_ms += dt_ms;
    if (bsp_color_get_proximity() >= 210U || s_can_timer_ms >= 100U) {
      bsp_motors_stop();
      prv_spectro_set_leds(25, 25, 25);
      s_can_timer_ms = 0;
      s_state.can_state = CAN_STATE_SPECTRO_ILLUM_WAIT;
    }
    break;

  case CAN_STATE_CLASSIFY: {
    bsp_detected_color_t final_color = BSP_COLOR_UNKNOWN;
    if (s_spectro_pass >= 2U && s_spectro_votes[0] == s_spectro_votes[1] &&
        s_spectro_votes[0] != BSP_COLOR_UNKNOWN) {
      final_color = s_spectro_votes[0];
    } else if (s_spectro_pass >= 3U) {
      if (s_spectro_votes[2] != BSP_COLOR_UNKNOWN &&
          (s_spectro_votes[2] == s_spectro_votes[0] ||
           s_spectro_votes[2] == s_spectro_votes[1])) {
        final_color = s_spectro_votes[2];
      } else if (s_spectro_votes[2] != BSP_COLOR_UNKNOWN) {
        final_color = s_spectro_votes[2];
      } else if (s_spectro_votes[1] != BSP_COLOR_UNKNOWN) {
        final_color = s_spectro_votes[1];
      } else {
        final_color = s_spectro_votes[0];
      }
    } else if (s_spectro_pass >= 1U) {
      final_color = s_spectro_votes[0];
    }

    bool is_selected = false;
    if (final_color == BSP_COLOR_RED && (s_state.target_mask & TARGET_MASK_RED))
      is_selected = true;
    if (final_color == BSP_COLOR_GREEN &&
        (s_state.target_mask & TARGET_MASK_GREEN))
      is_selected = true;
    if (final_color == BSP_COLOR_BLUE &&
        (s_state.target_mask & TARGET_MASK_BLUE))
      is_selected = true;

    if (is_selected) {
      s_state.cans_gripped++;
      bsp_buzzer_play_target_detected();

      if (final_color == BSP_COLOR_RED) {
        s_state.collected_mask |= TARGET_MASK_RED;
        bsp_neopixel_fill(30, 0, 0);
      } else if (final_color == BSP_COLOR_GREEN) {
        s_state.collected_mask |= TARGET_MASK_GREEN;
        bsp_neopixel_fill(0, 30, 0);
      } else {
        s_state.collected_mask |= TARGET_MASK_BLUE;
        bsp_neopixel_fill(0, 0, 30);
      }
      bsp_neopixel_show();

      bsp_servo_close();

      bsp_bt_printf("[HAL-95] CIBLE %s SAISIE !\r\n",
                    bsp_color_get_name(final_color));
      odometry_pose_t cpose;
      app_odometry_GetPose(&cpose);
      int32_t cx =
          cpose.x_mm + (90 * app_auton_cos_10000(cpose.theta_deg)) / 10000;
      int32_t cy =
          cpose.y_mm + (90 * app_auton_sin_10000(cpose.theta_deg)) / 10000;
      bsp_bt_printf("CAN,%ld,%ld,%s\r\n", (long)cx, (long)cy,
                    bsp_color_get_name(final_color));

      s_state.can_state = CAN_STATE_TARGET_GRIPPED;
      s_can_timer_ms = 0;
    } else if (final_color == BSP_COLOR_RED || final_color == BSP_COLOR_GREEN ||
               final_color == BSP_COLOR_BLUE) {
      odometry_pose_t pose;
      app_odometry_GetPose(&pose);

      bsp_buzzer_play_error_alert();
      if (final_color == BSP_COLOR_RED) {
        bsp_neopixel_fill(30, 0, 0);
      } else if (final_color == BSP_COLOR_GREEN) {
        bsp_neopixel_fill(0, 30, 0);
      } else {
        bsp_neopixel_fill(0, 0, 30);
      }
      bsp_neopixel_show();

      bsp_servo_open();
      bsp_bt_printf("[HAL-95] NON-CIBLE %s -> RECUL DEGAGEMENT\r\n",
                    bsp_color_get_name(final_color));
      int32_t tx =
          pose.x_mm + (90 * app_auton_cos_10000(pose.theta_deg)) / 10000;
      int32_t ty =
          pose.y_mm + (90 * app_auton_sin_10000(pose.theta_deg)) / 10000;
      bsp_bt_printf("TRAP,%ld,%ld,%s\r\n", (long)tx, (long)ty,
                    bsp_color_get_name(final_color));

      s_trap_rev_start_dist = pose.distance_mm;
      bsp_motors_set_speed_int(-28, -28);
      s_can_timer_ms = 0;
      s_state.can_state = CAN_STATE_TRAP_AVOIDING;
    } else {
      odometry_pose_t pose;
      app_odometry_GetPose(&pose);
      bsp_bt_send("[HAL-95] CANETTE COULEUR INCONNUE -> RECUL\r\n");
      bsp_motors_stop();
      bsp_neopixel_clear();
      bsp_neopixel_show();
      s_trap_rev_start_dist = pose.distance_mm;
      bsp_motors_set_speed_int(-28, -28);
      s_can_timer_ms = 0;
      s_state.can_state = CAN_STATE_TRAP_AVOIDING;
    }
    break;
  }

  case CAN_STATE_TRAP_AVOIDING: {
    s_can_timer_ms += dt_ms;
    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    int32_t rev_dist = s_trap_rev_start_dist - pose.distance_mm;
    if (rev_dist >= 150 || s_can_timer_ms >= 1500U) {
      bsp_motors_stop();
      bsp_bt_send("[HAL-95] RECUL 15CM TERMINE\r\n");
      app_auton_set_trap_sidestep(true);
      s_can_timer_ms = 0;
      s_state.can_state = CAN_STATE_TRAP_AVOIDED;
    }
    break;
  }

  case CAN_STATE_TRAP_AVOIDED:
    s_can_timer_ms += dt_ms;
    if (s_can_timer_ms >= 300U) {
      bsp_neopixel_clear();
      bsp_neopixel_show();
      app_auton_resume_explore();
    }
    break;

  case CAN_STATE_TARGET_GRIPPED:
    s_can_timer_ms += dt_ms;
    if (s_can_timer_ms >= 560U) {
      app_auton_start_deliver();
    }
    break;

  default:
    s_state.can_state = CAN_STATE_IDLE;
    break;
  }
}
