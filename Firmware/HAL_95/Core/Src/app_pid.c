/*
 * app_pid.c
 *
 * Implémentation du régulateur PID et contrôleur de mouvement de HAL_95.
 * Combine asservissement en distance et asservissement de cap pour une trajectoire droite.
 * Arithmétique 100% ENTIÈRE (Zéro FPU, Zéro float, gains scalés x1000).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Couche APP : aucune dépendance matérielle STM32 / HAL
 * - Zéro allocation dynamique, encapsulation statique
 */

#include "app_pid.h"
#include "app_odometry.h"
#include <stddef.h>

/* -------------------------------------------------------------------------
 * Constantes et gains initiaux par défaut (scalés x1000)
 * ------------------------------------------------------------------------- */
#define PID_DIST_KP          1000   /* 1.000 PWM% par mm d'erreur */
#define PID_DIST_KI          50     /* 0.050 intégrale */
#define PID_DIST_KD          40     /* 0.040 dérivée */
#define PID_DIST_INT_LIMIT   15000  /* 15.0 PWM% anti-windup */

#define PID_HEAD_KP          800    /* 0.800 PWM% par degré d'écart */
#define PID_HEAD_KI          0
#define PID_HEAD_KD          50     /* 0.050 */
#define PID_HEAD_INT_LIMIT   10000
#define PID_HEAD_MAX_CORR    15     /* Correction angulaire max (+/- 15% PWM) */

#define MOTION_DEFAULT_TOL_MM 2     /* Tolérance d'arrêt : 2 mm */
#define MOTION_MIN_PWM        16    /* Seuil minimum pour vaincre le frottement statique (16%) */

/* -------------------------------------------------------------------------
 * Variables d'état privées
 * ------------------------------------------------------------------------- */
static pid_controller_t s_pid_dist;
static pid_controller_t s_pid_heading;
static motion_cmd_t     s_cmd = {0};

/* -------------------------------------------------------------------------
 * Fonctions utilitaires statiques
 * ------------------------------------------------------------------------- */

static int32_t prv_clamp(int32_t val, int32_t min_val, int32_t max_val) {
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

static void prv_pid_init(pid_controller_t *pid, int32_t kp, int32_t ki, int32_t kd,
                         int32_t out_min, int32_t out_max, int32_t int_limit) {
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

static int32_t prv_pid_compute(pid_controller_t *pid, int32_t error, uint32_t dt_ms) {
    if (dt_ms == 0) {
        dt_ms = 20;
    }

    /* 1. Proportionnel */
    int32_t p_term = (pid->kp * error) / 1000;

    /* 2. Intégral avec anti-windup */
    pid->integral += (error * (int32_t)dt_ms);
    pid->integral = prv_clamp(pid->integral, -pid->integral_limit * 1000, pid->integral_limit * 1000);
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
    /* PID Distance : sortie entre -100 et +100% */
    prv_pid_init(&s_pid_dist,
                 PID_DIST_KP, PID_DIST_KI, PID_DIST_KD,
                 -100, 100, PID_DIST_INT_LIMIT);

    /* PID Cap : sortie bornée entre -PID_HEAD_MAX_CORR et +PID_HEAD_MAX_CORR (+/-15%) */
    prv_pid_init(&s_pid_heading,
                 PID_HEAD_KP, PID_HEAD_KI, PID_HEAD_KD,
                 -PID_HEAD_MAX_CORR, PID_HEAD_MAX_CORR, PID_HEAD_INT_LIMIT);

    s_cmd.active         = false;
    s_cmd.target_reached = false;
    s_cmd.min_speed_pct  = MOTION_MIN_PWM;
}

void app_pid_Reset(void) {
    prv_pid_reset(&s_pid_dist);
    prv_pid_reset(&s_pid_heading);
    s_cmd.active         = false;
    s_cmd.target_reached = false;
}

void app_pid_SetTarget(int32_t target_dist_mm, int16_t target_heading_deg, int16_t max_speed_pct) {
    s_cmd.target_dist_mm     = target_dist_mm;
    s_cmd.target_heading_deg = target_heading_deg;

    if (max_speed_pct > 100) {
        max_speed_pct = 100;
    } else if (max_speed_pct < 10) {
        max_speed_pct = 10;
    }
    s_cmd.max_speed_pct      = max_speed_pct;
    s_cmd.min_speed_pct      = MOTION_MIN_PWM;
    s_cmd.tolerance_dist_mm  = MOTION_DEFAULT_TOL_MM;
    s_cmd.active             = true;
    s_cmd.target_reached     = false;

    prv_pid_reset(&s_pid_dist);
    prv_pid_reset(&s_pid_heading);
}

void app_pid_Stop(void) {
    s_cmd.active         = false;
    s_cmd.target_reached = false;
    prv_pid_reset(&s_pid_dist);
    prv_pid_reset(&s_pid_heading);
}

bool app_pid_IsTargetReached(void) {
    return s_cmd.target_reached;
}

void app_pid_Process(uint32_t dt_ms, int16_t *out_pwm_left, int16_t *out_pwm_right) {
    if (out_pwm_left == NULL || out_pwm_right == NULL) {
        return;
    }

    if (!s_cmd.active) {
        *out_pwm_left  = 0;
        *out_pwm_right = 0;
        return;
    }

    /* 1. Récupération des mesures actuelles en entiers */
    int32_t curr_dist = app_odometry_GetDistanceMm();
    int16_t curr_head = app_odometry_GetThetaDeg();

    /* 2. Calcul des erreurs */
    int32_t error_dist = s_cmd.target_dist_mm - curr_dist;

    /* Erreur de cap normalisée dans [-180, +180] */
    int16_t error_head = (int16_t)(s_cmd.target_heading_deg - curr_head);
    while (error_head > 180)  error_head -= 360;
    while (error_head < -180) error_head += 360;

    /* 3. Détection de fin de mouvement */
    int32_t abs_error_dist = (error_dist >= 0) ? error_dist : -error_dist;
    if (abs_error_dist <= s_cmd.tolerance_dist_mm) {
        s_cmd.target_reached = true;
        s_cmd.active         = false;
        *out_pwm_left        = 0;
        *out_pwm_right       = 0;
        return;
    }

    /* 4. Calcul PID en arithmétique 100% entière */
    int32_t cmd_v = prv_pid_compute(&s_pid_dist, error_dist, dt_ms);

    /* Écrêtage selon la vitesse max configurée */
    cmd_v = prv_clamp(cmd_v, -s_cmd.max_speed_pct, s_cmd.max_speed_pct);

    /* Zone morte frottement statique */
    if (cmd_v > 0 && cmd_v < s_cmd.min_speed_pct) {
        cmd_v = s_cmd.min_speed_pct;
    } else if (cmd_v < 0 && cmd_v > -s_cmd.min_speed_pct) {
        cmd_v = -s_cmd.min_speed_pct;
    }

    int32_t cmd_w = prv_pid_compute(&s_pid_heading, (int32_t)error_head, dt_ms);

    /* 5. Mélange différentiel pour propulsion des 2 roues */
    int32_t pwm_l = cmd_v - cmd_w;
    int32_t pwm_r = cmd_v + cmd_w;

    /* Saturation finale [-100%, +100%] */
    *out_pwm_left  = (int16_t)prv_clamp(pwm_l, -100, 100);
    *out_pwm_right = (int16_t)prv_clamp(pwm_r, -100, 100);
}
