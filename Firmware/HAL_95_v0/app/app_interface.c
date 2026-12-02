/*
 * app_interface.c
 *
 * Interface Homme-Machine embarquée : OLED SBC-OLED01, anneau NeoPixel
 * et navigation par bouton PA10.
 * Couche APP pure : zéro dépendance HAL/STM32, zéro allocation dynamique.
 */

#include "app_interface.h"
#include "app_auton.h"
#include "app_bt.h"
#include "app_fsm.h"
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp.h"
#include "bsp_oled.h"

#include <stdio.h>
#include <string.h>

typedef struct {
  bool valid;
  uint8_t hour;
  uint8_t min;
  uint8_t sec;
  uint8_t day;
  uint8_t month;
  uint16_t year;
  TickType_t last_tick;
} app_datetime_t;

static app_datetime_t s_datetime = {0};
static app_ring_anim_t s_ring_anim_mode = RING_ANIM_NONE;
static uint8_t s_ring_anim_r = 0;
static uint8_t s_ring_anim_g = 0;
static uint8_t s_ring_anim_b = 0;

void app_interface_set_ring_anim(app_ring_anim_t mode, uint8_t r, uint8_t g,
                                 uint8_t b) {
  s_ring_anim_mode = mode;
  s_ring_anim_r = r;
  s_ring_anim_g = g;
  s_ring_anim_b = b;
  app_runtime_state_t *st = app_fsm_get_state();
  if (mode != RING_ANIM_NONE) {
    st->manual_color_active = false;
  }
}

static uint8_t prv_days_in_month(uint8_t month, uint16_t year) {
  static const uint8_t days[12] = {31U, 28U, 31U, 30U, 31U, 30U,
                                   31U, 31U, 30U, 31U, 30U, 31U};
  if (month < 1U || month > 12U) {
    return 30U;
  }
  uint8_t d = days[month - 1U];
  if (month == 2U &&
      ((year % 4U == 0U && year % 100U != 0U) || (year % 400U == 0U))) {
    d = 29U;
  }
  return d;
}

static void prv_datetime_tick(TickType_t now) {
  if (!s_datetime.valid) {
    return;
  }
  TickType_t one_sec = pdMS_TO_TICKS(1000);
  if (one_sec == 0U) {
    return;
  }
  uint32_t elapsed_s = (uint32_t)((now - s_datetime.last_tick) / one_sec);
  if (elapsed_s == 0U) {
    return;
  }
  s_datetime.last_tick += (TickType_t)(elapsed_s * one_sec);

  uint32_t total_sec = (uint32_t)s_datetime.sec + elapsed_s;
  s_datetime.sec = (uint8_t)(total_sec % 60U);
  uint32_t total_min = (uint32_t)s_datetime.min + (total_sec / 60U);
  s_datetime.min = (uint8_t)(total_min % 60U);
  uint32_t total_hr = (uint32_t)s_datetime.hour + (total_min / 60U);
  s_datetime.hour = (uint8_t)(total_hr % 24U);
  uint32_t extra_days = total_hr / 24U;
  while (extra_days > 0U) {
    uint8_t dim = prv_days_in_month(s_datetime.month, s_datetime.year);
    s_datetime.day++;
    if (s_datetime.day > dim) {
      s_datetime.day = 1U;
      s_datetime.month++;
      if (s_datetime.month > 12U) {
        s_datetime.month = 1U;
        s_datetime.year++;
      }
    }
    extra_days--;
  }
}

void app_interface_set_datetime(uint8_t hour, uint8_t min, uint8_t sec,
                                uint8_t day, uint8_t month, uint16_t year) {
  if (hour >= 24U || min >= 60U || sec >= 60U || day < 1U || day > 31U ||
      month < 1U || month > 12U) {
    return;
  }
  s_datetime.hour = hour;
  s_datetime.min = min;
  s_datetime.sec = sec;
  s_datetime.day = day;
  s_datetime.month = month;
  s_datetime.year = (year >= 2020U) ? year : 2026U;
  s_datetime.last_tick = xTaskGetTickCount();
  s_datetime.valid = true;
}

void app_interface_start_prelaunch_mask(uint8_t mask) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (mask == 0U) {
    mask = TARGET_MASK_RED;
  }
  st->target_mask = mask;
  if (mask & TARGET_MASK_RED)
    st->target_can = TARGET_CAN_RED;
  else if (mask & TARGET_MASK_GREEN)
    st->target_can = TARGET_CAN_GREEN;
  else if (mask & TARGET_MASK_BLUE)
    st->target_can = TARGET_CAN_BLUE;
  else
    st->target_can = TARGET_CAN_RED;
  st->prelaunch_state = PRELAUNCH_VALIDATED;
  st->prelaunch_tick = xTaskGetTickCount();
  st->prelaunch_last_sec = 0;
  bsp_buzzer_beep(1600, 70);
}

void app_interface_abort_mission_ui(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (st->mission_state == MISSION_STATE_PROCESS &&
      st->mission_start_tick != 0) {
    st->last_mission_duration_s =
        (uint32_t)((xTaskGetTickCount() - st->mission_start_tick) /
                   configTICK_RATE_HZ);
    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    st->last_mission_dist_mm =
        (pose.distance_mm >= st->mission_start_dist_mm)
            ? (pose.distance_mm - st->mission_start_dist_mm)
            : 0;
    app_bt_send_mission_chrono("MISSION INTERROMPUE");
  }
  bsp_motors_stop();
  app_pid_Stop();
  bsp_servo_open();
  st->test_drive_active = false;
  st->prelaunch_state = PRELAUNCH_IDLE;
  st->mission_state = MISSION_STATE_SLEEP;
  st->nav_mode = NAV_MODE_MANUAL;
  st->can_state = CAN_STATE_IDLE;
  st->auton_state = AUTON_IDLE;
  st->oled_page = OLED_PAGE_AUTO;
  bsp_neopixel_clear();
  bsp_neopixel_show();
  bsp_buzzer_beep(500, 150);
  bsp_bt_send("[HAL-95] MISSION ARRETEE (PA10)\r\n");
}

void app_interface_handle_btn_click(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (st->mission_state == MISSION_STATE_PROCESS ||
      st->prelaunch_state != PRELAUNCH_IDLE) {
    app_interface_abort_mission_ui();
  } else if (st->mission_state == MISSION_STATE_COMPLETE) {
    st->mission_state = MISSION_STATE_SLEEP;
    st->nav_mode = NAV_MODE_MANUAL;
    st->oled_page = OLED_PAGE_AUTO;
    bsp_neopixel_clear();
    bsp_neopixel_show();
    bsp_buzzer_beep(1200, 25);
  } else {
    st->oled_msg_until_tick = 0;
    if (st->oled_page == OLED_PAGE_MENU) {
      st->oled_menu_idx = (uint8_t)((st->oled_menu_idx + 1U) % OLED_MENU_COUNT);
      if (st->menu_idle_timer != NULL)
        xTimerReset(st->menu_idle_timer, 0);
    } else if (st->oled_page == OLED_PAGE_TARGETS) {
      st->oled_target_idx =
          (uint8_t)((st->oled_target_idx + 1U) % OLED_TARGETS_COUNT);
    } else if (st->oled_page == OLED_PAGE_MUSIC) {
      st->oled_music_idx =
          (uint8_t)((st->oled_music_idx + 1U) % OLED_MUSIC_COUNT);
    } else if (st->oled_page == OLED_PAGE_AUTO) {
      st->oled_page = OLED_PAGE_MENU;
      st->oled_menu_idx = 0;
      if (st->menu_idle_timer != NULL)
        xTimerReset(st->menu_idle_timer, 0);
    } else {
      st->oled_page = OLED_PAGE_MENU;
      if (st->menu_idle_timer != NULL)
        xTimerReset(st->menu_idle_timer, 0);
    }
    bsp_buzzer_beep(1200, 25);
  }
}

void app_interface_handle_btn_long(void) {
  app_runtime_state_t *st = app_fsm_get_state();
  if (st->mission_state == MISSION_STATE_PROCESS ||
      st->prelaunch_state != PRELAUNCH_IDLE) {
    app_interface_abort_mission_ui();
    return;
  }
  if (st->oled_page == OLED_PAGE_MENU) {
    if (st->menu_idle_timer != NULL) {
      xTimerStop(st->menu_idle_timer, 0);
    }
    switch (st->oled_menu_idx) {
    case 0:
      st->oled_page = OLED_PAGE_TARGETS;
      st->oled_target_idx = 0;
      break;
    case 1:
      st->oled_page = OLED_PAGE_TELEM;
      break;
    case 2:
      st->oled_page = OLED_PAGE_SENSORS;
      break;
    case 3:
      st->oled_page = OLED_PAGE_COLOR;
      break;
    case 4:
      st->oled_eye_style = (st->oled_eye_style == OLED_EYE_HAL9000)
                               ? OLED_EYE_ANIMATED
                               : OLED_EYE_HAL9000;
      st->oled_page = OLED_PAGE_EYE;
      break;
    case 5:
      st->oled_page = OLED_PAGE_MUSIC;
      st->oled_music_idx = 0;
      break;
    case 6:
    default:
      st->oled_page = OLED_PAGE_AUTO;
      break;
    }
    bsp_buzzer_beep(1500, 40);
  } else if (st->oled_page == OLED_PAGE_MUSIC) {
    static const buzzer_melody_id_t music_ids[OLED_MUSIC_COUNT - 1U] = {
        BUZZER_MELODY_VICTORY,        BUZZER_MELODY_IMPERIAL_MARCH,
        BUZZER_MELODY_DAISY_BELL,     BUZZER_MELODY_MERRY_CHRISTMAS,
        BUZZER_MELODY_TARGET,         BUZZER_MELODY_ERROR,
        BUZZER_MELODY_REVERSE};
    if (st->oled_music_idx < (OLED_MUSIC_COUNT - 1U)) {
      bsp_buzzer_play_melody(music_ids[st->oled_music_idx]);
    } else {
      st->oled_page = OLED_PAGE_MENU;
      if (st->menu_idle_timer != NULL) {
        xTimerReset(st->menu_idle_timer, 0);
      }
      bsp_buzzer_beep(1000, 30);
    }
    return;
  } else if (st->oled_page == OLED_PAGE_TARGETS) {
    uint8_t bit = 0;
    switch (st->oled_target_idx) {
    case 0:
      bit = TARGET_MASK_RED;
      break;
    case 1:
      bit = TARGET_MASK_GREEN;
      break;
    case 2:
      bit = TARGET_MASK_BLUE;
      break;
    case 3:
      app_interface_start_prelaunch_mask(st->target_mask);
      return;
    case 4:
    default:
      st->oled_page = OLED_PAGE_MENU;
      if (st->menu_idle_timer != NULL) {
        xTimerReset(st->menu_idle_timer, 0);
      }
      bsp_buzzer_beep(1000, 30);
      return;
    }
    st->target_mask ^= bit;
    app_bt_send_target_mask(st->target_mask);
    if (st->target_mask & bit) {
      st->select_anim_mask = bit;
      st->select_anim_until = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
      bsp_buzzer_beep(1400, 30);
    } else {
      st->select_anim_until = 0;
      bsp_buzzer_beep(1000, 30);
    }
  } else {
    st->oled_page = OLED_PAGE_TARGETS;
    st->oled_target_idx = 0;
    bsp_buzzer_beep(1500, 40);
  }
}

void app_interface_oled_step(uint8_t anim_tick, TickType_t boot_until) {
  app_runtime_state_t *st = app_fsm_get_state();
  TickType_t now = xTaskGetTickCount();

  /* 1. Machine de pré-lancement */
  if (st->prelaunch_state != PRELAUNCH_IDLE) {
    TickType_t elapsed = now - st->prelaunch_tick;
    if (st->prelaunch_state == PRELAUNCH_VALIDATED &&
        elapsed >= pdMS_TO_TICKS(1500)) {
      st->prelaunch_state = PRELAUNCH_WARNING;
      st->prelaunch_tick = now;
    } else if (st->prelaunch_state == PRELAUNCH_WARNING &&
               elapsed >= pdMS_TO_TICKS(1600)) {
      st->prelaunch_state = PRELAUNCH_COUNTDOWN;
      st->prelaunch_tick = now;
      st->prelaunch_last_sec = 0;
    } else if (st->prelaunch_state == PRELAUNCH_COUNTDOWN) {
      uint32_t el_ms = (uint32_t)((elapsed * 1000UL) / configTICK_RATE_HZ);
      if (el_ms >= 3000U) {
        st->prelaunch_state = PRELAUNCH_IDLE;
        st->oled_page = OLED_PAGE_AUTO;
        app_auton_start_mission();
        bsp_buzzer_play_target_detected();
        bsp_bt_send("[HAL-95] MISSION START!\r\n");
      } else {
        uint8_t sec_left = (uint8_t)(3U - (el_ms / 1000U));
        if (sec_left != st->prelaunch_last_sec) {
          st->prelaunch_last_sec = sec_left;
          bsp_buzzer_beep(880, 70);
        }
      }
    }
  }

  if (!bsp_oled_IsReady() || !bsp_oled_IsPowerOn()) {
    return;
  }

  /* 2. Écran d'accueil au boot */
  if (now < boot_until && st->prelaunch_state == PRELAUNCH_IDLE &&
      st->oled_msg_until_tick == 0) {
    bsp_oled_DrawBootSplash();
    return;
  }

  bsp_oled_Clear();

  /* 3. Écrans prioritaires de pré-lancement */
  if (st->prelaunch_state == PRELAUNCH_VALIDATED) {
    char cbuf[20] = {0};
    if (st->target_mask & TARGET_MASK_RED)
      strcat(cbuf, "R ");
    if (st->target_mask & TARGET_MASK_GREEN)
      strcat(cbuf, "V ");
    if (st->target_mask & TARGET_MASK_BLUE)
      strcat(cbuf, "B");
    bsp_oled_DrawRect(0, 0, 127, 63, true);
    bsp_oled_DrawText(8, 8, "CIBLE(S) OK", BSP_OLED_FONT_MED, true);
    bsp_oled_DrawLine(4, 21, 123, 21, true);
    bsp_oled_DrawText(22, 28, cbuf, BSP_OLED_FONT_LARGE, true);
    bsp_oled_DrawText(10, 50, "Anneau NeoPixel OK", BSP_OLED_FONT_SMALL, true);
    bsp_oled_Update();
    return;
  } else if (st->prelaunch_state == PRELAUNCH_WARNING) {
    bsp_oled_FillRect(0, 0, 127, 16, true);
    bsp_oled_DrawText(14, 4, "! ATTENTION !", BSP_OLED_FONT_MED, false);
    bsp_oled_DrawText(6, 24, "Appui sur PA10 en", BSP_OLED_FONT_MED, true);
    bsp_oled_DrawText(6, 38, "mission = ARRET !", BSP_OLED_FONT_MED, true);
    bsp_oled_Update();
    return;
  } else if (st->prelaunch_state == PRELAUNCH_COUNTDOWN) {
    char cbuf[4];
    uint32_t el_ms =
        (uint32_t)(((now - st->prelaunch_tick) * 1000UL) / configTICK_RATE_HZ);
    uint8_t sec_left = (el_ms >= 3000U) ? 0U : (uint8_t)(3U - (el_ms / 1000U));
    snprintf(cbuf, sizeof(cbuf), "%u", (unsigned int)sec_left);
    bsp_oled_DrawText(12, 4, "DEPART MISSION", BSP_OLED_FONT_MED, true);
    bsp_oled_DrawCircle(64, 38, 20, true);
    bsp_oled_DrawText(56, 26, cbuf, BSP_OLED_FONT_XLARGE, true);
    bsp_oled_Update();
    return;
  }

  /* 4. Overlays prioritaires */
  if (st->oled_msg_until_tick != 0 &&
      (int32_t)(st->oled_msg_until_tick - now) > 0) {
    bsp_oled_DrawRect(0, 0, 127, 63, true);
    bsp_oled_FillRect(0, 0, 127, 14, true);
    bsp_oled_DrawText(6, 3, "HAL-95 MESSAGE", BSP_OLED_FONT_SMALL, false);
    char l1[17] = {0}, l2[17] = {0};
    strncpy(l1, st->oled_custom_msg, 16);
    if (strlen(st->oled_custom_msg) > 16) {
      strncpy(l2, st->oled_custom_msg + 16, 16);
    }
    bsp_oled_DrawText(6, 24, l1, BSP_OLED_FONT_MED, true);
    if (l2[0] != '\0') {
      bsp_oled_DrawText(6, 38, l2, BSP_OLED_FONT_MED, true);
    }
    bsp_oled_Update();
    return;
  }
  st->oled_msg_until_tick = 0;

  if (bsp_motors_is_fault()) {
    bsp_oled_FillRect(0, 0, 127, 63, true);
    bsp_oled_DrawText(10, 14, "DRV8833 FAULT", BSP_OLED_FONT_MED, false);
    bsp_oled_DrawText(15, 36, "OCP/UVLO/TSD !", BSP_OLED_FONT_MED, false);
    bsp_oled_Update();
    return;
  }

  uint8_t soc = bsp_power_get_soc();
  uint16_t v_mv = bsp_power_get_voltage_mv();
  int16_t i_ma = bsp_power_get_current_ma();
  bool chg = bsp_power_is_charging();
  bool bt = bsp_bt_is_connected();
  int16_t vg = 0, vd = 0;
  bsp_motors_get_speeds(&vg, &vd);

  app_oled_page_t page = st->oled_page;
  char line[32];

  if (page == OLED_PAGE_AUTO ||
      (st->mission_state == MISSION_STATE_PROCESS &&
       st->nav_mode != NAV_MODE_VISION)) {
    if (st->nav_mode == NAV_MODE_VISION) {
      bsp_oled_DrawHal9000Eye((uint8_t)(anim_tick / 2U), false);
      bsp_oled_Update();
      return;
    } else if (st->mission_state == MISSION_STATE_PROCESS) {
      uint32_t s_el =
          (uint32_t)(((now - st->mission_start_tick)) / configTICK_RATE_HZ);
      bsp_oled_FillRect(0, 0, 127, 12, true);
      snprintf(line, sizeof(line), "MISSION %02lu:%02lu",
               (unsigned long)(s_el / 60U), (unsigned long)(s_el % 60U));
      bsp_oled_DrawText(4, 2, line, BSP_OLED_FONT_SMALL, false);
      if (st->can_state != CAN_STATE_IDLE) {
        snprintf(line, sizeof(line), "APPROCHE CIBLE #%u",
                 (unsigned int)(st->cans_gripped + 1U));
        bsp_oled_DrawText(4, 20, line, BSP_OLED_FONT_MED, true);
        snprintf(line, sizeof(line), "SAISIES : %u",
                 (unsigned int)st->cans_gripped);
        bsp_oled_DrawText(4, 36, line, BSP_OLED_FONT_SMALL, true);
      } else {
        uint16_t dl = 0, dr = 0;
        bsp_tof_read_distances(&dl, &dr);
        uint16_t dc = bsp_tof_read_center();
        snprintf(line, sizeof(line), "G:%3u M:%3u D:%3u", dl, dc, dr);
        bsp_oled_DrawText(4, 22, line, BSP_OLED_FONT_SMALL, true);
        snprintf(line, sizeof(line), "SAISIES: %u  DEP: %u",
                 (unsigned int)st->cans_gripped, (unsigned int)st->can_counter);
        bsp_oled_DrawText(4, 36, line, BSP_OLED_FONT_SMALL, true);
      }
      bsp_oled_DrawText(4, 52, "[PA10 = ARRET]", BSP_OLED_FONT_SMALL, true);
      bsp_oled_Update();
      return;
    } else if (st->mission_state == MISSION_STATE_COMPLETE) {
      uint32_t s_el = st->last_mission_duration_s;
      int32_t d_mm = st->last_mission_dist_mm;
      bsp_oled_FillRect(0, 0, 127, 11, true);
      bsp_oled_DrawText(4, 2, "BILAN MISSION", BSP_OLED_FONT_SMALL, false);
      snprintf(line, sizeof(line), "CANETTES : %u",
               (unsigned int)st->cans_gripped);
      bsp_oled_DrawText(4, 15, line, BSP_OLED_FONT_SMALL, true);
      snprintf(line, sizeof(line), "DUREE    : %02lu:%02lu",
               (unsigned long)(s_el / 60U), (unsigned long)(s_el % 60U));
      bsp_oled_DrawText(4, 27, line, BSP_OLED_FONT_SMALL, true);
      snprintf(line, sizeof(line), "DIST     : %ld.%02ld m",
               (long)(d_mm / 1000),
               (long)(((d_mm < 0 ? -d_mm : d_mm) % 1000) / 10));
      bsp_oled_DrawText(4, 39, line, BSP_OLED_FONT_SMALL, true);
      snprintf(line, sizeof(line), "BAT:%u%%  [PA10=OK]", (unsigned int)soc);
      bsp_oled_DrawText(4, 52, line, BSP_OLED_FONT_SMALL, true);
      bsp_oled_Update();
      return;
    } else if (vg != 0 || vd != 0) {
      page = OLED_PAGE_TELEM;
    } else {
      prv_datetime_tick(now);
      bsp_oled_DrawHal9000Eye((uint8_t)(anim_tick / 2U), true);
      if (s_datetime.valid) {
        snprintf(line, sizeof(line), "%02u:%02u", (unsigned int)s_datetime.hour,
                 (unsigned int)s_datetime.min);
        bsp_oled_DrawText(96, 2, line, BSP_OLED_FONT_SMALL, true);
        snprintf(line, sizeof(line), "%02u/%02u", (unsigned int)s_datetime.day,
                 (unsigned int)s_datetime.month);
        bsp_oled_DrawText(96, 11, line, BSP_OLED_FONT_SMALL, true);
      }
      bsp_oled_DrawText(114, 45, bt ? "BT" : "--", BSP_OLED_FONT_SMALL, true);
      snprintf(line, sizeof(line), "%u%%%s", soc, chg ? "+" : "");
      uint8_t bat_x = (uint8_t)(126U - (uint8_t)(strlen(line) * 6U));
      bsp_oled_DrawText(bat_x, 55, line, BSP_OLED_FONT_SMALL, true);
      bsp_oled_Update();
      return;
    }
  }

  switch (page) {
  case OLED_PAGE_MENU: {
    static const char *const menu_items[OLED_MENU_COUNT] = {
        "Mission",      "Telemetrie Alim", "Capteurs ToF",
        "Capteur APDS", "Oeil HAL / Yeux", "Musique", "Retour"};
    bsp_oled_FillRect(0, 0, 127, 11, true);
    snprintf(line, sizeof(line), "MENU HAL 95 (%u/%u)",
             (unsigned)(st->oled_menu_idx + 1U), (unsigned)OLED_MENU_COUNT);
    bsp_oled_DrawText(4, 2, line, BSP_OLED_FONT_SMALL, false);
    uint8_t start = 0U;
    if (st->oled_menu_idx >= 5U) {
      start = (uint8_t)(st->oled_menu_idx - 4U);
    }
    for (uint8_t row = 0U; row < 5U && (start + row) < OLED_MENU_COUNT; row++) {
      uint8_t idx = (uint8_t)(start + row);
      uint8_t y = (uint8_t)(13U + row * 10U);
      snprintf(line, sizeof(line), "%c %s",
               (idx == st->oled_menu_idx) ? '>' : ' ', menu_items[idx]);
      bsp_oled_DrawText(2, y, line, BSP_OLED_FONT_SMALL, true);
    }
    break;
  }

  case OLED_PAGE_MUSIC: {
    static const char *const music_titles[OLED_MUSIC_COUNT] = {
        "Victoire",        "Star Wars",     "Daisy Bell",
        "Merry Christmas", "Cible detect",  "Alerte erreur",
        "Bip recul",       "Retour"};
    bsp_oled_FillRect(0, 0, 127, 11, true);
    snprintf(line, sizeof(line), "MUSIQUE (%u/%u)",
             (unsigned)(st->oled_music_idx + 1U), (unsigned)OLED_MUSIC_COUNT);
    bsp_oled_DrawText(4, 2, line, BSP_OLED_FONT_SMALL, false);
    uint8_t start = 0U;
    if (st->oled_music_idx >= 5U) {
      start = (uint8_t)(st->oled_music_idx - 4U);
    }
    for (uint8_t row = 0U; row < 5U && (start + row) < OLED_MUSIC_COUNT; row++) {
      uint8_t idx = (uint8_t)(start + row);
      uint8_t y = (uint8_t)(13U + row * 10U);
      snprintf(line, sizeof(line), "%c %s",
               (idx == st->oled_music_idx) ? '>' : ' ', music_titles[idx]);
      bsp_oled_DrawText(2, y, line, BSP_OLED_FONT_SMALL, true);
    }
    break;
  }

  case OLED_PAGE_TARGETS: {
    bsp_oled_FillRect(0, 0, 127, 11, true);
    bsp_oled_DrawText(4, 2, "CIBLE(S)", BSP_OLED_FONT_SMALL, false);
    const char *t_labels[OLED_TARGETS_COUNT] = {
        (st->target_mask & TARGET_MASK_RED) ? "[X] Rouge" : "[ ] Rouge",
        (st->target_mask & TARGET_MASK_GREEN) ? "[X] Vert" : "[ ] Vert",
        (st->target_mask & TARGET_MASK_BLUE) ? "[X] Bleu" : "[ ] Bleu",
        "Lancer mission", "Retour"};
    for (uint8_t i = 0; i < OLED_TARGETS_COUNT; i++) {
      uint8_t y = (uint8_t)(13U + i * 10U);
      snprintf(line, sizeof(line), "%c %s",
               (i == st->oled_target_idx) ? '>' : ' ', t_labels[i]);
      bsp_oled_DrawText(2, y, line, BSP_OLED_FONT_SMALL, true);
    }
    break;
  }

  case OLED_PAGE_TELEM: {
    bsp_oled_FillRect(0, 0, 127, 12, true);
    bsp_oled_DrawText(4, 2, "TELEMETRIE ALIM", BSP_OLED_FONT_SMALL, false);
    snprintf(line, sizeof(line), "%u%%", soc);
    bsp_oled_DrawText(4, 16, line, BSP_OLED_FONT_LARGE, true);
    snprintf(line, sizeof(line), "%u mV", v_mv);
    bsp_oled_DrawText(58, 18, line, BSP_OLED_FONT_MED, true);
    snprintf(line, sizeof(line), "I:%d mA  %s", (int)i_ma, chg ? "CHG" : "BAT");
    bsp_oled_DrawText(4, 38, line, BSP_OLED_FONT_SMALL, true);
    odometry_pose_t pose = {0};
    app_odometry_GetPose(&pose);
    snprintf(line, sizeof(line), "X:%ld Y:%ld %ddeg", (long)pose.x_mm,
             (long)pose.y_mm, (int)pose.theta_deg);
    bsp_oled_DrawText(4, 52, line, BSP_OLED_FONT_SMALL, true);
    break;
  }

  case OLED_PAGE_SENSORS: {
    uint16_t dl = 0, dr = 0;
    bsp_tof_read_distances(&dl, &dr);
    uint16_t dc = bsp_tof_read_center();
    bool dl_ok = (dl > 0U && dl < 1200U);
    bool dc_ok = (dc > 0U && dc < 1200U);
    bool dr_ok = (dr > 0U && dr < 1200U);
    uint8_t pct_l =
        dl_ok ? (uint8_t)((dl >= 500U) ? 100U : (dl * 100U) / 500U) : 0U;
    uint8_t pct_c =
        dc_ok ? (uint8_t)((dc >= 500U) ? 100U : (dc * 100U) / 500U) : 0U;
    uint8_t pct_r =
        dr_ok ? (uint8_t)((dr >= 500U) ? 100U : (dr * 100U) / 500U) : 0U;
    bsp_oled_FillRect(0, 0, 127, 12, true);
    bsp_oled_DrawText(4, 2, "CAPTEURS ToF (0-500)", BSP_OLED_FONT_SMALL, false);
    if (dl_ok)
      snprintf(line, sizeof(line), "G:%3u", dl);
    else
      snprintf(line, sizeof(line), "G:---");
    bsp_oled_DrawText(2, 17, line, BSP_OLED_FONT_SMALL, true);
    bsp_oled_DrawProgressBar(38, 16, 86, 8, pct_l);
    if (dc_ok)
      snprintf(line, sizeof(line), "C:%3u", dc);
    else
      snprintf(line, sizeof(line), "C:---");
    bsp_oled_DrawText(2, 32, line, BSP_OLED_FONT_SMALL, true);
    bsp_oled_DrawProgressBar(38, 31, 86, 8, pct_c);
    if (dr_ok)
      snprintf(line, sizeof(line), "D:%3u", dr);
    else
      snprintf(line, sizeof(line), "D:---");
    bsp_oled_DrawText(2, 47, line, BSP_OLED_FONT_SMALL, true);
    bsp_oled_DrawProgressBar(38, 46, 86, 8, pct_r);
    break;
  }

  case OLED_PAGE_COLOR: {
    uint16_t prox = bsp_color_get_proximity();
    bsp_detected_color_t col = bsp_color_get_dominant();
    uint16_t r = 0, g = 0, b = 0, c = 0, pr = 0;
    bsp_color_read_raw(&r, &g, &b, &c, &pr);
    bsp_oled_FillRect(0, 0, 127, 12, true);
    bsp_oled_DrawText(4, 2, "CAPTEUR APDS-9960", BSP_OLED_FONT_SMALL, false);
    snprintf(line, sizeof(line), "PROX : %3u / 255", (unsigned int)prox);
    bsp_oled_DrawText(4, 18, line, BSP_OLED_FONT_MED, true);
    snprintf(line, sizeof(line), "COUL : %s",
             (prox >= 200U) ? bsp_color_get_name(col) : "---");
    bsp_oled_DrawText(4, 35, line, BSP_OLED_FONT_SMALL, true);
    snprintf(line, sizeof(line), "R:%u G:%u B:%u", (unsigned int)r,
             (unsigned int)g, (unsigned int)b);
    bsp_oled_DrawText(4, 50, line, BSP_OLED_FONT_SMALL, true);
    break;
  }

  case OLED_PAGE_EYE:
  default: {
    if (st->oled_eye_style == OLED_EYE_HAL9000) {
      bsp_oled_DrawHal9000Eye((uint8_t)(anim_tick / 2U), true);
    } else {
      bsp_oled_DrawAnimatedEyes(vg, vd, (anim_tick % 35U) == 0U);
    }
    break;
  }
  }

  bsp_oled_Update();
}

uint32_t app_interface_neopixel_step(uint8_t *led_idx, uint8_t *color_idx) {
  static const uint8_t colors[][3] = {{30, 0, 0},  {0, 30, 0},  {0, 0, 30},
                                      {30, 24, 0}, {0, 28, 28}, {28, 0, 28},
                                      {30, 12, 0}, {25, 25, 25}};
  const uint8_t num_colors = (uint8_t)(sizeof(colors) / sizeof(colors[0]));
  app_runtime_state_t *st = app_fsm_get_state();

  if (app_is_neopixel_locked()) {
    return 100U;
  }

  if (st->manual_color_active) {
    if (st->manual_color_r > 0 || st->manual_color_g > 0 ||
        st->manual_color_b > 0) {
      bsp_neopixel_fill(st->manual_color_r, st->manual_color_g,
                        st->manual_color_b);
    } else {
      bsp_neopixel_clear();
    }
    bsp_neopixel_show();
    return 100U;
  }

  TickType_t now_np = xTaskGetTickCount();

  if (s_ring_anim_mode != RING_ANIM_NONE &&
      st->mission_state != MISSION_STATE_PROCESS &&
      st->prelaunch_state == PRELAUNCH_IDLE) {
    static uint16_t s_prng = 0xACE1U;
    bsp_neopixel_clear();
    switch (s_ring_anim_mode) {
    case RING_ANIM_CHASE: {
      uint8_t p1 = (*led_idx == 0U) ? 11U : (uint8_t)(*led_idx - 1U);
      uint8_t p2 = (p1 == 0U) ? 11U : (uint8_t)(p1 - 1U);
      bsp_neopixel_set_pixel(*led_idx, s_ring_anim_r, s_ring_anim_g,
                             s_ring_anim_b);
      bsp_neopixel_set_pixel(p1, (uint8_t)((s_ring_anim_r * 2U) / 5U),
                             (uint8_t)((s_ring_anim_g * 2U) / 5U),
                             (uint8_t)((s_ring_anim_b * 2U) / 5U));
      bsp_neopixel_set_pixel(p2, (uint8_t)(s_ring_anim_r / 7U),
                             (uint8_t)(s_ring_anim_g / 7U),
                             (uint8_t)(s_ring_anim_b / 7U));
      bsp_neopixel_show();
      *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
      return 65U;
    }
    case RING_ANIM_RAINBOW: {
      static const uint8_t rb[12][3] = {{30, 0, 0},  {24, 10, 0}, {20, 20, 0},
                                        {8, 26, 0},  {0, 30, 0},  {0, 24, 12},
                                        {0, 20, 24}, {0, 10, 30}, {0, 0, 30},
                                        {12, 0, 26}, {24, 0, 20}, {30, 0, 8}};
      for (uint8_t k = 0; k < 12U; k++) {
        uint8_t ci = (uint8_t)((k + *led_idx) % 12U);
        bsp_neopixel_set_pixel(k, rb[ci][0], rb[ci][1], rb[ci][2]);
      }
      bsp_neopixel_show();
      *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
      return 80U;
    }
    case RING_ANIM_HAL_PULSE: {
      uint32_t ms = (uint32_t)((now_np * 1000UL) / configTICK_RATE_HZ);
      uint32_t ph = ms % 2400U;
      uint8_t v = (uint8_t)((ph < 1200U) ? (2U + (ph * 28U) / 1200U)
                                         : (2U + ((2400U - ph) * 28U) / 1200U));
      bsp_neopixel_fill(v, 0, 0);
      bsp_neopixel_show();
      return 40U;
    }
    case RING_ANIM_GYRO: {
      for (uint8_t k = 0; k < 3U; k++) {
        bsp_neopixel_set_pixel((uint8_t)((*led_idx + k) % 12U), 30, 0, 0);
        bsp_neopixel_set_pixel((uint8_t)((*led_idx + 6U + k) % 12U), 0, 0, 30);
      }
      bsp_neopixel_show();
      *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
      return 55U;
    }
    case RING_ANIM_SPARKLE: {
      s_prng = (uint16_t)((s_prng >> 1) ^ (-(s_prng & 1U) & 0xB400U));
      uint8_t a = (uint8_t)(s_prng % 12U);
      uint8_t b = (uint8_t)((s_prng >> 4) % 12U);
      uint8_t c = (uint8_t)((s_prng >> 8) % 12U);
      bsp_neopixel_set_pixel(a, 28, 28, 30);
      bsp_neopixel_set_pixel(b, 0, 26, 30);
      bsp_neopixel_set_pixel(c, 30, 14, 0);
      bsp_neopixel_show();
      return 75U;
    }
    case RING_ANIM_CYBER: {
      uint8_t opp = (uint8_t)(11U - *led_idx);
      bsp_neopixel_set_pixel(*led_idx, 0, 30, 30);
      bsp_neopixel_set_pixel(opp, 30, 0, 24);
      bsp_neopixel_show();
      *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
      return 65U;
    }
    case RING_ANIM_SMILEY: {
      /* Motif translate de +5 LEDs horaire : yeux (7 et 10, ecart 2 LEDs) + clin d'oeil + sourire 6 LEDs (0..5) */
      uint32_t ms = (uint32_t)((now_np * 1000UL) / configTICK_RATE_HZ);
      bool wink = ((ms % 2600U) >= 2250U);
      bsp_neopixel_set_pixel(7U, 0, 26, 30);
      if (!wink) {
        bsp_neopixel_set_pixel(10U, 0, 26, 30);
      }
      for (uint8_t k = 0U; k < 6U; k++) {
        bsp_neopixel_set_pixel(k, 28, 20, 0);
      }
      bsp_neopixel_show();
      return 80U;
    }
    default:
      break;
    }
  }
  if (st->select_anim_until != 0 &&
      (int32_t)(st->select_anim_until - now_np) > 0) {
    uint8_t vr = (st->select_anim_mask & TARGET_MASK_RED) ? 30 : 0;
    uint8_t vg = (st->select_anim_mask & TARGET_MASK_GREEN) ? 30 : 0;
    uint8_t vb = (st->select_anim_mask & TARGET_MASK_BLUE) ? 30 : 0;
    bsp_neopixel_clear();
    bsp_neopixel_set_pixel(*led_idx, vr, vg, vb);
    bsp_neopixel_set_pixel((uint8_t)((*led_idx + 1U) % 12U), vr / 2, vg / 2,
                           vb / 2);
    bsp_neopixel_set_pixel((uint8_t)((*led_idx + 6U) % 12U), vr, vg, vb);
    bsp_neopixel_show();
    *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
    return 60U;
  }
  st->select_anim_until = 0;

  if (st->prelaunch_state == PRELAUNCH_VALIDATED) {
    uint8_t vr = (st->target_mask & TARGET_MASK_RED) ? 30 : 0;
    uint8_t vg = (st->target_mask & TARGET_MASK_GREEN) ? 30 : 0;
    uint8_t vb = (st->target_mask & TARGET_MASK_BLUE) ? 30 : 0;
    bsp_neopixel_clear();
    bsp_neopixel_set_pixel(*led_idx, vr, vg, vb);
    bsp_neopixel_set_pixel((uint8_t)((*led_idx + 1U) % 12U), vr / 2, vg / 2,
                           vb / 2);
    bsp_neopixel_set_pixel((uint8_t)((*led_idx + 6U) % 12U), vr, vg, vb);
    bsp_neopixel_show();
    *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
    return 60U;
  }

  if (st->mission_state == MISSION_STATE_COMPLETE) {
    uint32_t el_ms = (uint32_t)(((now_np - st->sing_start_tick) * 1000UL) /
                                configTICK_RATE_HZ);
    uint8_t active_mask = (uint8_t)(st->target_mask & st->collected_mask);
    uint8_t done_colors[3][3];
    uint8_t num_done = 0U;
    if (active_mask & TARGET_MASK_RED) {
      done_colors[num_done][0] = 30U;
      done_colors[num_done][1] = 0U;
      done_colors[num_done][2] = 0U;
      num_done++;
    }
    if (active_mask & TARGET_MASK_GREEN) {
      done_colors[num_done][0] = 0U;
      done_colors[num_done][1] = 30U;
      done_colors[num_done][2] = 0U;
      num_done++;
    }
    if (active_mask & TARGET_MASK_BLUE) {
      done_colors[num_done][0] = 0U;
      done_colors[num_done][1] = 0U;
      done_colors[num_done][2] = 30U;
      num_done++;
    }

    bsp_neopixel_clear();
    if (el_ms < ((uint32_t)num_done * 3000U)) {
      uint8_t c_idx = (uint8_t)(el_ms / 3000U);
      uint8_t cr = done_colors[c_idx][0];
      uint8_t cg = done_colors[c_idx][1];
      uint8_t cb = done_colors[c_idx][2];
      uint8_t p1 = (*led_idx == 0U) ? 11U : (uint8_t)(*led_idx - 1U);
      uint8_t p2 = (p1 == 0U) ? 11U : (uint8_t)(p1 - 1U);
      bsp_neopixel_set_pixel(*led_idx, cr, cg, cb);
      bsp_neopixel_set_pixel(p1, (uint8_t)((cr * 2U) / 5U),
                             (uint8_t)((cg * 2U) / 5U),
                             (uint8_t)((cb * 2U) / 5U));
      bsp_neopixel_set_pixel(p2, (uint8_t)(cr / 7U), (uint8_t)(cg / 7U),
                             (uint8_t)(cb / 7U));
      bsp_neopixel_show();
      *led_idx = (uint8_t)((*led_idx + 1U) % 12U);
      return 65U;
    } else {
      uint32_t ms = (uint32_t)((now_np * 1000UL) / configTICK_RATE_HZ);
      bool wink = ((ms % 2600U) >= 2250U);
      bsp_neopixel_set_pixel(7U, 0, 26, 30);
      if (!wink) {
        bsp_neopixel_set_pixel(10U, 0, 26, 30);
      }
      for (uint8_t k = 0U; k < 6U; k++) {
        bsp_neopixel_set_pixel(k, 28, 20, 0);
      }
      bsp_neopixel_show();
      return 80U;
    }
  }

  if (st->mission_state == MISSION_STATE_EMPTY_STANDBY) {
    uint32_t el_ms = (uint32_t)(((now_np - st->empty_start_tick) * 1000UL) /
                                configTICK_RATE_HZ);
    if (el_ms >= 10000U) {
      bsp_neopixel_clear();
      bsp_neopixel_show();
      st->mission_state = MISSION_STATE_SLEEP;
      st->nav_mode = NAV_MODE_MANUAL;
      st->auton_state = AUTON_IDLE;
      return 100U;
    }
    uint32_t phase = el_ms % 2000U;
    uint8_t val =
        (uint8_t)((phase < 1000U) ? ((phase * 30U) / 1000U)
                                  : (((2000U - phase) * 30U) / 1000U));
    bsp_neopixel_fill(val, (uint8_t)(val / 3U), 0);
    bsp_neopixel_show();
    return 50U;
  }

  if (st->mission_state == MISSION_STATE_SLEEP ||
      st->mission_state == MISSION_STATE_PROCESS) {
    bsp_neopixel_clear();
    bsp_neopixel_show();
    return 150U;
  }

  bsp_neopixel_clear();
  bsp_neopixel_set_pixel(*led_idx, colors[*color_idx][0], colors[*color_idx][1],
                         colors[*color_idx][2]);
  uint8_t prev_led = (*led_idx == 0U) ? 11U : (uint8_t)(*led_idx - 1U);
  bsp_neopixel_set_pixel(prev_led, colors[*color_idx][0] / 5,
                         colors[*color_idx][1] / 5, colors[*color_idx][2] / 5);
  bsp_neopixel_show();

  (*led_idx)++;
  if (*led_idx >= 12U) {
    *led_idx = 0U;
    *color_idx = (uint8_t)((*color_idx + 1U) % num_colors);
  }
  return 80U;
}
