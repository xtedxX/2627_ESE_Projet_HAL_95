/*
 * app_odometry.c
 *
 * Implémentation du module d'odométrie différentielle pour HAL_95.
 * Intégration géométrique Runge-Kutta 2 (point milieu) à partir des mesures de bsp_encoder.
 * Arithmétique 100% ENTIÈRE (Zéro FPU, Zéro float, haute précision en millimètres et dixièmes de degrés).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Couche APP pure : aucune inclusion HAL ni de registres STM32
 * - Encapsulation static, zéro allocation dynamique
 * - Affichage compatible newlib-nano en entiers directs (zéro formatage flottant)
 */

#include "app_odometry.h"
#include "bsp_encoder.h"
#include <stdio.h>

/* -------------------------------------------------------------------------
 * Table trigonométrique entière en Q14 (16384 = 1.0) pour quadrant 0..90 deg
 * ------------------------------------------------------------------------- */
static const int16_t s_sin_q14[91] = {
    0, 286, 572, 857, 1143, 1428, 1713, 1997, 2280, 2563,
    2845, 3126, 3406, 3686, 3964, 4240, 4516, 4790, 5063, 5334,
    5604, 5872, 6138, 6402, 6664, 6924, 7182, 7438, 7692, 7943,
    8192, 8438, 8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311,
    10531, 10749, 10963, 11174, 11381, 11585, 11785, 11982, 12175, 12365,
    12551, 12733, 12911, 13085, 13255, 13421, 13583, 13741, 13894, 14043,
    14188, 14328, 14463, 14594, 14720, 14842, 14959, 15071, 15178, 15280,
    15378, 15470, 15557, 15639, 15716, 15788, 15854, 15915, 15971, 16021,
    16066, 16106, 16140, 16169, 16192, 16210, 16223, 16230, 16232, 16228,
    16384
};

static int16_t prv_sin_q14(int16_t deg) {
    while (deg < 0) deg += 360;
    while (deg >= 360) deg -= 360;
    if (deg <= 90) return s_sin_q14[deg];
    if (deg <= 180) return s_sin_q14[180 - deg];
    if (deg <= 270) return -s_sin_q14[deg - 180];
    return -s_sin_q14[360 - deg];
}

static int16_t prv_cos_q14(int16_t deg) {
    return prv_sin_q14(deg + 90);
}

/* -------------------------------------------------------------------------
 * Variables d'état privées du module odométrique
 * ------------------------------------------------------------------------- */
static odometry_pose_t s_pose               = {0};
static int32_t         s_track_gauge_mm     = (int32_t)ODOMETRY_DEFAULT_TRACK_GAUGE_MM;
static int32_t         s_prev_left_dist_mm  = 0;
static int32_t         s_prev_right_dist_mm = 0;
static bool            s_initialized        = false;

/* -------------------------------------------------------------------------
 * Implémentation des fonctions publiques
 * ------------------------------------------------------------------------- */

bool app_odometry_Init(int32_t track_gauge_mm) {
    if (track_gauge_mm > 10) {
        s_track_gauge_mm = track_gauge_mm;
    } else {
        s_track_gauge_mm = (int32_t)ODOMETRY_DEFAULT_TRACK_GAUGE_MM;
    }

    app_odometry_Reset();
    s_initialized = true;
    return true;
}

void app_odometry_Reset(void) {
    bsp_encoder_ResetAll();

    s_pose.x_mm                = 0;
    s_pose.y_mm                = 0;
    s_pose.theta_deg           = 0;
    s_pose.theta_tenth_deg     = 0;
    s_pose.distance_mm         = 0;
    s_pose.linear_speed_mm_s   = 0;
    s_pose.angular_speed_deg_s = 0;
    s_pose.left_dist_mm        = 0;
    s_pose.right_dist_mm       = 0;

    s_prev_left_dist_mm        = 0;
    s_prev_right_dist_mm       = 0;
}

void app_odometry_SetPose(int32_t x_mm, int32_t y_mm, int16_t theta_deg) {
    s_pose.x_mm      = x_mm;
    s_pose.y_mm      = y_mm;
    s_pose.theta_deg = theta_deg;

    while (s_pose.theta_deg > 180) {
        s_pose.theta_deg -= 360;
    }
    while (s_pose.theta_deg < -180) {
        s_pose.theta_deg += 360;
    }
    s_pose.theta_tenth_deg = (int16_t)(s_pose.theta_deg * 10);
}

void app_odometry_SetTrackGauge(int32_t track_gauge_mm) {
    if (track_gauge_mm > 10) {
        s_track_gauge_mm = track_gauge_mm;
    }
}

void app_odometry_Process(void) {
    if (!s_initialized) {
        return;
    }

    /* 1. Lecture des distances actuelles (mm entiers) */
    int32_t curr_left_dist  = bsp_encoder_GetDistanceMm(ENCODER_LEFT);
    int32_t curr_right_dist = bsp_encoder_GetDistanceMm(ENCODER_RIGHT);

    /* 2. Déplacements élémentaires */
    int32_t delta_left  = curr_left_dist - s_prev_left_dist_mm;
    int32_t delta_right = curr_right_dist - s_prev_right_dist_mm;

    s_prev_left_dist_mm  = curr_left_dist;
    s_prev_right_dist_mm = curr_right_dist;

    s_pose.left_dist_mm  = curr_left_dist;
    s_pose.right_dist_mm = curr_right_dist;

    /* 3. Déplacement linéaire moyen et rotation en dixièmes de degrés */
    /* 1 rad = 57.2958 deg -> 1 rad = 573 dixièmes de degrés */
    int32_t delta_dist = (delta_right + delta_left) / 2;
    int32_t delta_theta_tenth = ((delta_right - delta_left) * 573) / s_track_gauge_mm;

    /* 4. Intégration Runge-Kutta 2 (point milieu) */
    int32_t theta_mid_tenth = (int32_t)s_pose.theta_tenth_deg + (delta_theta_tenth / 2);
    int16_t theta_mid_deg = (int16_t)(theta_mid_tenth / 10);

    int32_t cos_val = prv_cos_q14(theta_mid_deg);
    int32_t sin_val = prv_sin_q14(theta_mid_deg);

    s_pose.x_mm += (int32_t)((delta_dist * cos_val) / 16384);
    s_pose.y_mm += (int32_t)((delta_dist * sin_val) / 16384);

    s_pose.theta_tenth_deg = (int16_t)(s_pose.theta_tenth_deg + (int16_t)delta_theta_tenth);

    /* Normalisation d'orientation dans [-1800, +1800] (soit [-180°, +180°]) */
    while (s_pose.theta_tenth_deg > 1800) {
        s_pose.theta_tenth_deg -= 3600;
    }
    while (s_pose.theta_tenth_deg < -1800) {
        s_pose.theta_tenth_deg += 3600;
    }
    s_pose.theta_deg = (int16_t)(s_pose.theta_tenth_deg / 10);

    /* Distance cumulée */
    s_pose.distance_mm += delta_dist;

    /* 5. Vitesses instantanées en entiers */
    int32_t v_left  = bsp_encoder_GetSpeedMmS(ENCODER_LEFT);
    int32_t v_right = bsp_encoder_GetSpeedMmS(ENCODER_RIGHT);

    s_pose.linear_speed_mm_s = (v_right + v_left) / 2;
    /* angular_speed en deg/s = (v_right - v_left) * 57 / track_gauge */
    s_pose.angular_speed_deg_s = (int16_t)(((v_right - v_left) * 57) / s_track_gauge_mm);
}

void app_odometry_GetPose(odometry_pose_t *pose) {
    if (pose != NULL) {
        *pose = s_pose;
    }
}

int32_t app_odometry_GetDistanceMm(void) {
    return s_pose.distance_mm;
}

int32_t app_odometry_GetX(void) {
    return s_pose.x_mm;
}

int32_t app_odometry_GetY(void) {
    return s_pose.y_mm;
}

int16_t app_odometry_GetThetaDeg(void) {
    return s_pose.theta_deg;
}

int32_t app_odometry_GetLinearSpeedMmS(void) {
    return s_pose.linear_speed_mm_s;
}

void app_odometry_PrintStatus(void) {
    printf("[ODO] X=%ld mm | Y=%ld mm | Th=%d deg | Dist=%ld mm | Vit=%ld mm/s\r\n",
           (long)s_pose.x_mm,
           (long)s_pose.y_mm,
           s_pose.theta_deg,
           (long)s_pose.distance_mm,
           (long)s_pose.linear_speed_mm_s);
}
