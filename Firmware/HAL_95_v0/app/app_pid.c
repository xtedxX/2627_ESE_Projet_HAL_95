/*
 * app_pid.c
 *
 * Implémentation du régulateur PID et contrôleur de mouvement de HAL_95.
 * Combine asservissement en distance et asservissement de cap pour une
 * trajectoire droite. Arithmétique 100% ENTIÈRE (Zéro FPU, Zéro float, gains
 * scalés x1000).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Couche APP : aucune dépendance matérielle STM32 / HAL
 * - Zéro allocation dynamique, encapsulation statique
 */

#include "app_pid.h"
#include "app_odometry.h"
#include "bsp.h"
#include <stddef.h>

/* -------------------------------------------------------------------------
 * Architecture Cascade Master-Slave (Arithmétique 100% ENTIÈRE) :
 * - Master : PID Distance (mm -> V_ref mm/s) + PID Cap 0.1° (-> W_ref mm/s)
 * - Slave  : 2 PIDs Vitesse indépendants Roue Gauche & Roue Droite (mm/s -> PWM%)
 * ------------------------------------------------------------------------- */
#define ROBOT_MAX_SPEED_MM_S 400   /* Vitesse max ~400 mm/s à 100% PWM */
#define ROBOT_MIN_SPEED_MM_S 90    /* Vitesse min en approche finale (mm/s) */

/* Gains Master Position & Cap */
#define PID_DIST_KP 1500           /* 1.500 (mm/s) par mm d'erreur */
#define PID_DIST_KI 0              /* Pas d'intégrale en position (gérée par Slave) */
#define PID_DIST_KD 100            /* 0.100 amortissement */
#define PID_DIST_INT_LIMIT 5000

#define PID_HEAD_KP 450            /* 4.500 (mm/s) par degré (entrée en 0.1°) */
#define PID_HEAD_KI 30             /* 0.300 intégrale cap */
#define PID_HEAD_KD 20             /* 0.200 */
#define PID_HEAD_INT_LIMIT 4000
#define PID_HEAD_MAX_CORR 120      /* Correction différentielle max (+/- 120 mm/s) */

/* Gains Slave Vitesse (indépendants par roue) */
#define PID_VEL_KP 120             /* 0.120 %PWM par (mm/s) d'erreur */
#define PID_VEL_KI 250             /* 0.250 %PWM intégral (absorbe asymétrie moteurs) */
#define PID_VEL_KD 0
#define PID_VEL_INT_LIMIT 30000    /* +/- 30% PWM max d'intégrale vitesse */

#define MOTION_DEFAULT_TOL_MM 3    /* Tolérance d'arrêt : 3 mm */
#define MOTION_MIN_PWM                                                         \
  24 /* Seuil minimum par défaut pour vaincre le frottement statique (24%) */

/* -------------------------------------------------------------------------
 * Variables d'état privées
 * ------------------------------------------------------------------------- */
static pid_controller_t s_pid_dist;
static pid_controller_t s_pid_heading;
static pid_controller_t s_pid_vel_l;
static pid_controller_t s_pid_vel_r;
static motion_cmd_t s_cmd = {0};
static uint8_t s_min_pwm_pct = MOTION_MIN_PWM;
static int32_t s_prev_ticks_l = 0;
static int32_t s_prev_ticks_r = 0;
static bool    s_has_prev_ticks = false;
static int32_t s_ramped_v_max_mm_s = 0;

/* -------------------------------------------------------------------------
 * Fonctions utilitaires statiques
 * ------------------------------------------------------------------------- */

static int32_t prv_clamp(int32_t val, int32_t min_val, int32_t max_val) {
  if (val > max_val)
    return max_val;
  if (val < min_val)
    return min_val;
  return val;
}

static void prv_pid_init(pid_controller_t *pid, int32_t kp, int32_t ki,
                         int32_t kd, int32_t out_min, int32_t out_max,
                         int32_t int_limit) {
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->out_min = out_min;
  pid->out_max = out_max;
  pid->integral_limit = int_limit;
  pid->integral = 0;
  pid->prev_error = 0;
  pid->has_prev = false;
}

static void prv_pid_reset(pid_controller_t *pid) {
  pid->integral = 0;
  pid->prev_error = 0;
  pid->has_prev = false;
}

static int32_t prv_pid_compute(pid_controller_t *pid, int32_t error,
                               uint32_t dt_ms) {
  if (dt_ms == 0) {
    dt_ms = 20;
  }

  /* 1. Proportionnel */
  int32_t p_term = (pid->kp * error) / 1000;

  /* 2. Intégral avec anti-windup */
  pid->integral += (error * (int32_t)dt_ms);
  pid->integral = prv_clamp(pid->integral, -pid->integral_limit * 1000,
                            pid->integral_limit * 1000);
  int32_t i_term = (pid->ki * (pid->integral / 1000)) / 1000;

  /* 3. Dérivé */
  int32_t d_term = 0;
  if (pid->has_prev) {
    d_term = (pid->kd * (error - pid->prev_error)) / (int32_t)dt_ms;
  } else {
    pid->has_prev = true;
  }
  pid->prev_error = error;

  /* Sortie saturée */
  int32_t output = p_term + i_term + d_term;
  return prv_clamp(output, pid->out_min, pid->out_max);
}

/* -------------------------------------------------------------------------
 * Implémentation de l'API publique
 * ------------------------------------------------------------------------- */

void app_pid_Init(void) {
  /* Master Distance : sortie en mm/s */
  prv_pid_init(&s_pid_dist, PID_DIST_KP, PID_DIST_KI, PID_DIST_KD,
               -ROBOT_MAX_SPEED_MM_S, ROBOT_MAX_SPEED_MM_S, PID_DIST_INT_LIMIT);

  /* Master Cap : sortie différentielle en mm/s */
  prv_pid_init(&s_pid_heading, PID_HEAD_KP, PID_HEAD_KI, PID_HEAD_KD,
               -PID_HEAD_MAX_CORR, PID_HEAD_MAX_CORR, PID_HEAD_INT_LIMIT);

  /* Slaves Vitesse Roue Gauche & Roue Droite : sortie correction PWM% */
  prv_pid_init(&s_pid_vel_l, PID_VEL_KP, PID_VEL_KI, PID_VEL_KD,
               -60, 60, PID_VEL_INT_LIMIT);
  prv_pid_init(&s_pid_vel_r, PID_VEL_KP, PID_VEL_KI, PID_VEL_KD,
               -60, 60, PID_VEL_INT_LIMIT);

  s_cmd.active = false;
  s_cmd.target_reached = false;
  s_cmd.min_speed_pct = s_min_pwm_pct;
  s_has_prev_ticks = false;
  s_ramped_v_max_mm_s = 0;
}

void app_pid_Reset(void) {
  prv_pid_reset(&s_pid_dist);
  prv_pid_reset(&s_pid_heading);
  prv_pid_reset(&s_pid_vel_l);
  prv_pid_reset(&s_pid_vel_r);
  s_cmd.active = false;
  s_cmd.target_reached = false;
  s_has_prev_ticks = false;
  s_ramped_v_max_mm_s = 0;
}

void app_pid_SetTarget(int32_t target_dist_mm, int16_t target_heading_deg,
                       int16_t max_speed_pct) {
  s_cmd.target_dist_mm = target_dist_mm;
  s_cmd.target_heading_deg = target_heading_deg;

  if (max_speed_pct > 100) {
    max_speed_pct = 100;
  } else if (max_speed_pct < 10) {
    max_speed_pct = 10;
  }
  s_cmd.max_speed_pct = max_speed_pct;
  s_cmd.min_speed_pct = s_min_pwm_pct;
  s_cmd.tolerance_dist_mm = MOTION_DEFAULT_TOL_MM;
  s_cmd.active = true;
  s_cmd.target_reached = false;
  s_ramped_v_max_mm_s = 0;

  prv_pid_reset(&s_pid_dist);
  prv_pid_reset(&s_pid_heading);
  prv_pid_reset(&s_pid_vel_l);
  prv_pid_reset(&s_pid_vel_r);
  bsp_encoders_get_ticks(&s_prev_ticks_l, &s_prev_ticks_r);
  s_has_prev_ticks = true;
}

void app_pid_Stop(void) {
  s_cmd.active = false;
  s_cmd.target_reached = false;
  s_ramped_v_max_mm_s = 0;
  prv_pid_reset(&s_pid_dist);
  prv_pid_reset(&s_pid_heading);
  prv_pid_reset(&s_pid_vel_l);
  prv_pid_reset(&s_pid_vel_r);
  s_has_prev_ticks = false;
}

bool app_pid_IsTargetReached(void) { return s_cmd.target_reached; }

bool app_pid_IsActive(void) { return s_cmd.active; }

void app_pid_SetMinPwm(uint8_t min_pwm_pct) {
  if (min_pwm_pct < 10U) min_pwm_pct = 10U;
  if (min_pwm_pct > 60U) min_pwm_pct = 60U;
  s_min_pwm_pct = min_pwm_pct;
  s_cmd.min_speed_pct = min_pwm_pct;
}

uint8_t app_pid_GetMinPwm(void) { return s_min_pwm_pct; }

void app_pid_Process(uint32_t dt_ms, int16_t *out_pwm_left,
                     int16_t *out_pwm_right) {
  if (out_pwm_left == NULL || out_pwm_right == NULL) {
    return;
  }

  if (!s_cmd.active) {
    *out_pwm_left = 0;
    *out_pwm_right = 0;
    return;
  }

  /* 1. Récupération des mesures actuelles en entiers (cap au 0.1° près) */
  odometry_pose_t pose;
  app_odometry_GetPose(&pose);
  int32_t curr_dist = pose.distance_mm;
  int16_t curr_head_tenth = pose.theta_tenth_deg;

  /* 2. Calcul des erreurs */
  int32_t error_dist = s_cmd.target_dist_mm - curr_dist;

  /* Erreur de cap en dixièmes de degrés normalisée dans [-1800, +1800] */
  int16_t error_head_tenth = (int16_t)((s_cmd.target_heading_deg * 10) - curr_head_tenth);
  while (error_head_tenth > 1800)
    error_head_tenth -= 3600;
  while (error_head_tenth < -1800)
    error_head_tenth += 3600;

  /* 3. Détection de fin de mouvement (distance ET cap) */
  int32_t abs_error_dist = (error_dist >= 0) ? error_dist : -error_dist;
  int16_t abs_error_head_tenth =
      (error_head_tenth >= 0) ? error_head_tenth : (int16_t)(-error_head_tenth);
  bool dist_reached = (abs_error_dist <= s_cmd.tolerance_dist_mm);
  if (dist_reached && abs_error_head_tenth <= 40) {
    s_cmd.target_reached = true;
    s_cmd.active = false;
    *out_pwm_left = 0;
    *out_pwm_right = 0;
    return;
  }

  /* 4. Boucle MASTER : Calcul consignes de vitesse (mm/s) avec rampe d'accélération */
  int32_t v_ref = 0;
  if (!dist_reached) {
    int32_t target_v_max_mm_s = ((int32_t)s_cmd.max_speed_pct * ROBOT_MAX_SPEED_MM_S) / 100;
    int32_t ramp_step_mm_s = ((int32_t)dt_ms * 300) / 1000; /* +300 mm/s^2 */
    if (ramp_step_mm_s < 5) {
      ramp_step_mm_s = 5;
    }
    if (s_ramped_v_max_mm_s < target_v_max_mm_s) {
      s_ramped_v_max_mm_s += ramp_step_mm_s;
      if (s_ramped_v_max_mm_s > target_v_max_mm_s) {
        s_ramped_v_max_mm_s = target_v_max_mm_s;
      }
    } else {
      s_ramped_v_max_mm_s = target_v_max_mm_s;
    }
    v_ref = prv_pid_compute(&s_pid_dist, error_dist, dt_ms);
    v_ref = prv_clamp(v_ref, -s_ramped_v_max_mm_s, s_ramped_v_max_mm_s);

    if (v_ref > 0 && v_ref < ROBOT_MIN_SPEED_MM_S) {
      v_ref = ROBOT_MIN_SPEED_MM_S;
    } else if (v_ref < 0 && v_ref > -ROBOT_MIN_SPEED_MM_S) {
      v_ref = -ROBOT_MIN_SPEED_MM_S;
    }
  }

  int32_t w_ref = prv_pid_compute(&s_pid_heading, (int32_t)error_head_tenth, dt_ms);

  int32_t v_left_ref  = v_ref - w_ref;
  int32_t v_right_ref = v_ref + w_ref;

  /* 5. Mesure des vitesses réelles G/D en mm/s sur dt_ms */
  int32_t tl = 0, tr = 0;
  bsp_encoders_get_ticks(&tl, &tr);
  int32_t v_left_meas = 0, v_right_meas = 0;
  if (s_has_prev_ticks && dt_ms > 0U) {
    int32_t dtl = tl - s_prev_ticks_l;
    int32_t dtr = tr - s_prev_ticks_r;
    /* mm/s = delta_ticks * 136816 / (2800 * dt_ms) ~= (delta_ticks * 49) / dt_ms */
    v_left_meas  = (dtl * 49) / (int32_t)dt_ms;
    v_right_meas = (dtr * 49) / (int32_t)dt_ms;
  }
  s_prev_ticks_l = tl;
  s_prev_ticks_r = tr;
  s_has_prev_ticks = true;

  /* 6. Boucles SLAVE : 2 PIDs Vitesse indépendants (Feedforward + PI) */
  int32_t ff_l = (v_left_ref * 100) / ROBOT_MAX_SPEED_MM_S;
  int32_t ff_r = (v_right_ref * 100) / ROBOT_MAX_SPEED_MM_S;
  if (v_left_ref > 0)       ff_l += (int32_t)s_min_pwm_pct / 2;
  else if (v_left_ref < 0)  ff_l -= (int32_t)s_min_pwm_pct / 2;
  if (v_right_ref > 0)      ff_r += (int32_t)s_min_pwm_pct / 2;
  else if (v_right_ref < 0) ff_r -= (int32_t)s_min_pwm_pct / 2;

  int32_t corr_l = prv_pid_compute(&s_pid_vel_l, v_left_ref - v_left_meas, dt_ms);
  int32_t corr_r = prv_pid_compute(&s_pid_vel_r, v_right_ref - v_right_meas, dt_ms);

  int32_t pwm_l = ff_l + corr_l;
  int32_t pwm_r = ff_r + corr_r;

  /* Saturation finale [-100%, +100%] */
  *out_pwm_left = (int16_t)prv_clamp(pwm_l, -100, 100);
  *out_pwm_right = (int16_t)prv_clamp(pwm_r, -100, 100);
}
