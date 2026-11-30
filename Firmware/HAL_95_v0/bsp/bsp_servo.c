/*
 * bsp_servo.c
 *
 * Driver BSP pour le servomoteur de pince du robot HAL_95 (DMS-MG90).
 * Initialisation au point milieu 90° (1500 µs), balayage complet 0-180° possible,
 * ouverture à 75°, fermeture à 105°, et coupure automatique du PWM après 500 ms.
 */

#include "bsp_servo.h"
#include "main.h"

extern TIM_HandleTypeDef htim8;

#define SERVO_MIN_PULSE_US     1000U /* 0°   -> 1000 µs */
#define SERVO_MAX_PULSE_US     2000U /* 180° -> 2000 µs */

typedef enum {
  SWEEP_STATE_IDLE = 0,
  SWEEP_STATE_TO_MIN,    /* 90° -> 0° */
  SWEEP_STATE_PAUSE_MIN, /* Courte pause 200 ms à 0° */
  SWEEP_STATE_TO_MAX,    /* 0° -> 180° */
  SWEEP_STATE_PAUSE_MAX, /* Courte pause 200 ms à 180° */
  SWEEP_STATE_TO_CENTER  /* 180° -> 90° */
} servo_sweep_state_t;

static uint8_t             s_current_angle    = SERVO_ANGLE_CENTER_DEG;
static uint8_t             s_target_angle     = SERVO_ANGLE_CENTER_DEG;
static bool                s_smooth_active    = false;
static bool                s_hold_pwm         = false;
static uint32_t            s_move_start_tick  = 0U;
static bool                s_pwm_active       = false;
static bool                s_initialized      = false;

static servo_sweep_state_t s_sweep_state      = SWEEP_STATE_IDLE;
static uint32_t            s_sweep_tick       = 0U;
static uint32_t            s_sweep_pause_tick = 0U;

static uint32_t calculate_pulse(uint8_t angle_deg) {
  if (angle_deg > 180U) {
    angle_deg = 180U;
  }
  return SERVO_MIN_PULSE_US +
         ((uint32_t)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) * angle_deg) / 180U;
}

bool bsp_servo_Init(void) {
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) != HAL_OK) {
    return false;
  }

  __HAL_TIM_MOE_ENABLE(&htim8);

  s_initialized      = true;
  s_current_angle    = SERVO_ANGLE_CENTER_DEG; /* 90° au démarrage */
  s_move_start_tick  = HAL_GetTick();
  s_pwm_active       = true;
  s_sweep_state      = SWEEP_STATE_IDLE;

  /* Positionne immédiatement au centre neutre 90° (1500 µs) */
  uint32_t pulse = calculate_pulse(s_current_angle);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pulse);

  return true;
}

void bsp_servo_Process(void) {
  if (!s_initialized) {
    return;
  }

  uint32_t now = HAL_GetTick();

  /* 1. Mode Balayage Automatique Progressif (Non-bloquant) */
  if (s_sweep_state != SWEEP_STATE_IDLE) {
    if ((now - s_sweep_tick) >= SERVO_SWEEP_STEP_MS) {
      s_sweep_tick = now;

      switch (s_sweep_state) {
      case SWEEP_STATE_TO_MIN:
        if (s_current_angle > SERVO_SWEEP_STEP_DEG) {
          s_current_angle -= SERVO_SWEEP_STEP_DEG;
        } else {
          s_current_angle = 0U;
          s_sweep_state = SWEEP_STATE_PAUSE_MIN;
          s_sweep_pause_tick = now;
        }
        break;

      case SWEEP_STATE_PAUSE_MIN:
        if ((now - s_sweep_pause_tick) >= 200U) {
          s_sweep_state = SWEEP_STATE_TO_MAX;
        }
        break;

      case SWEEP_STATE_TO_MAX:
        if (s_current_angle <= (180U - SERVO_SWEEP_STEP_DEG)) {
          s_current_angle += SERVO_SWEEP_STEP_DEG;
        } else {
          s_current_angle = 180U;
          s_sweep_state = SWEEP_STATE_PAUSE_MAX;
          s_sweep_pause_tick = now;
        }
        break;

      case SWEEP_STATE_PAUSE_MAX:
        if ((now - s_sweep_pause_tick) >= 200U) {
          s_sweep_state = SWEEP_STATE_TO_CENTER;
        }
        break;

      case SWEEP_STATE_TO_CENTER:
        if (s_current_angle > (SERVO_ANGLE_CENTER_DEG + SERVO_SWEEP_STEP_DEG)) {
          s_current_angle -= SERVO_SWEEP_STEP_DEG;
        } else if (s_current_angle < (SERVO_ANGLE_CENTER_DEG - SERVO_SWEEP_STEP_DEG)) {
          s_current_angle += SERVO_SWEEP_STEP_DEG;
        } else {
          s_current_angle = SERVO_ANGLE_CENTER_DEG;
          s_sweep_state = SWEEP_STATE_IDLE;
          /* Fin de balayage : coupure immédiate du signal PWM (roue libre) */
          __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
          s_pwm_active = false;
          return;
        }
        break;

      default:
        s_sweep_state = SWEEP_STATE_IDLE;
        break;
      }

      uint32_t pulse = calculate_pulse(s_current_angle);
      __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pulse);
      s_pwm_active = true;
    }
    return;
  }

  /* 2. Mode Rampe Douce (ouverture/fermeture pince sans à-coup) */
  if (s_smooth_active) {
    if ((now - s_sweep_tick) >= SERVO_SWEEP_STEP_MS) {
      s_sweep_tick = now;
      if (s_current_angle < s_target_angle) {
        uint8_t next = (uint8_t)(s_current_angle + 5U);
        s_current_angle = (next > s_target_angle) ? s_target_angle : next;
      } else if (s_current_angle > s_target_angle) {
        s_current_angle = (s_current_angle > (uint8_t)(s_target_angle + 5U))
                              ? (uint8_t)(s_current_angle - 5U)
                              : s_target_angle;
      }
      uint32_t pulse = calculate_pulse(s_current_angle);
      __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pulse);
      s_pwm_active = true;
      if (s_current_angle == s_target_angle) {
        s_smooth_active = false;
        s_move_start_tick = now;
      }
    }
    return;
  }

  /* 3. Mode Consigne Fixe : coupure automatique du PWM après SERVO_PWM_TIMEOUT_MS (sauf si maintien saisie actif) */
  if (s_pwm_active && !s_hold_pwm) {
    if ((now - s_move_start_tick) >= SERVO_PWM_TIMEOUT_MS) {
      __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
      s_pwm_active = false;
    }
  }
}

void bsp_servo_SetAngle(uint8_t angle_deg) {
  if (!s_initialized) {
    return;
  }

  /* Interrompt tout balayage ou rampe en cas de consigne explicite */
  s_sweep_state = SWEEP_STATE_IDLE;
  s_smooth_active = false;
  s_hold_pwm = false;

  /* Bridage sécurisé 0° à 180° */
  if (angle_deg > SERVO_SAFE_MAX_ANGLE_DEG) {
    angle_deg = SERVO_SAFE_MAX_ANGLE_DEG;
  }

  s_current_angle = angle_deg;
  uint32_t pulse = calculate_pulse(s_current_angle);

  /* Réactive le PWM pour la durée du mouvement */
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pulse);
  s_move_start_tick = HAL_GetTick();
  s_pwm_active = true;
}

void bsp_servo_StartSweep(void) {
  if (!s_initialized) {
    return;
  }
  s_sweep_state = SWEEP_STATE_TO_MIN;
  s_sweep_tick = HAL_GetTick();
  s_pwm_active = true;
}

void bsp_servo_StopSweep(void) {
  s_sweep_state = SWEEP_STATE_IDLE;
  bsp_servo_Disable();
}

bool bsp_servo_IsSweeping(void) {
  return (s_sweep_state != SWEEP_STATE_IDLE);
}

void bsp_servo_GoCenter(void) {
  bsp_servo_SetAngle(SERVO_ANGLE_CENTER_DEG);
}

void bsp_servo_GoMin(void) {
  bsp_servo_SetAngle(SERVO_SAFE_MIN_ANGLE_DEG);
}

void bsp_servo_GoMax(void) {
  bsp_servo_SetAngle(SERVO_SAFE_MAX_ANGLE_DEG);
}

void bsp_servo_GripperOpen(void) {
  if (!s_initialized) {
    return;
  }
  s_sweep_state = SWEEP_STATE_IDLE;
  s_hold_pwm = false;
  s_target_angle = SERVO_ANGLE_OPEN_DEG;
  s_smooth_active = true;
  s_sweep_tick = HAL_GetTick();
  s_move_start_tick = s_sweep_tick;
  s_pwm_active = true;
}

void bsp_servo_GripperClose(void) {
  if (!s_initialized) {
    return;
  }
  s_sweep_state = SWEEP_STATE_IDLE;
  s_hold_pwm = true; /* Maintien léger du PWM pour immobiliser la canette (tous modes) */
  s_target_angle = SERVO_ANGLE_CLOSE_DEG;
  s_smooth_active = true;
  s_sweep_tick = HAL_GetTick();
  s_move_start_tick = s_sweep_tick;
  s_pwm_active = true;
}

uint8_t bsp_servo_GetAngle(void) {
  return s_current_angle;
}

void bsp_servo_Disable(void) {
  if (s_initialized) {
    s_sweep_state = SWEEP_STATE_IDLE;
    s_smooth_active = false;
    s_hold_pwm = false;
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
    s_pwm_active = false;
  }
}
