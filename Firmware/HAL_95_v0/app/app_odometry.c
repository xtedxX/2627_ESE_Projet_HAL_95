/*
 * app_odometry.c
 *
 * Implémentation du module d'odométrie différentielle pour HAL_95.
 * Intégration géométrique Runge-Kutta 2 (point milieu) à partir des mesures de bsp_encoder.
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md et HAL95_COMPLETE_CONTEXT_BIBLE.md :
 * - Couche APP pure : aucune inclusion HAL ni de registres STM32
 * - Arithmétique 100% ENTIÈRE (Zéro float, Zéro double, Zéro FPU)
 * - Encapsulation static, zéro allocation dynamique
 * - Résolution interne en micromètres et dixièmes de degrés
 */

#include "app_odometry.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"
#include "bsp_encoder.h"
#include <stdio.h>

#define printf(...) ((void)0)

/* -------------------------------------------------------------------------
 * Constantes internes pour l'arithmétique entière
 * Pi ~= 355 / 113
 * ------------------------------------------------------------------------- */
#define PI_NUM_355         355LL
#define PI_DEN_113         113LL

/* -------------------------------------------------------------------------
 * Table de sinus pour 0 à 90 degrés (scalée x10000)
 * ------------------------------------------------------------------------- */
static const int16_t s_sin_lut_90[91] = {
       0,  175,  349,  523,  698,  872, 1045, 1219, 1392, 1564,
    1736, 1908, 2079, 2250, 2419, 2588, 2756, 2924, 3090, 3256,
    3420, 3584, 3746, 3907, 4067, 4226, 4384, 4540, 4695, 4848,
    5000, 5150, 5299, 5446, 5592, 5736, 5878, 6018, 6157, 6293,
    6428, 6561, 6691, 6820, 6947, 7071, 7193, 7314, 7431, 7547,
    7660, 7771, 7880, 7986, 8090, 8192, 8290, 8387, 8480, 8572,
    8660, 8746, 8829, 8910, 8988, 9063, 9135, 9205, 9272, 9336,
    9397, 9455, 9511, 9563, 9613, 9659, 9703, 9744, 9781, 9816,
    9848, 9877, 9903, 9925, 9945, 9962, 9976, 9986, 9994, 9998,
   10000
};

/* -------------------------------------------------------------------------
 * Variables d'état privées du module odométrique
 * ------------------------------------------------------------------------- */
static odometry_pose_t s_pose               = {0};
static int32_t         s_track_gauge_mm     = ODOMETRY_DEFAULT_TRACK_GAUGE_MM;
static int32_t         s_left_trim_permille  = 978;  /* Facteur de correction calibré sur 3 m (L:978) */
static int32_t         s_right_trim_permille = 976;  /* Facteur de correction calibré sur 3 m (R:976) */
static int64_t         s_x_um               = 0;
static int64_t         s_y_um               = 0;
static int64_t         s_dist_um            = 0;
static int64_t         s_theta_udeg         = 0; /* microdegrés (1° = 1 000 000) */
static int64_t         s_prev_left_ticks    = 0;
static int64_t         s_prev_right_ticks   = 0;
static bool            s_initialized        = false;

/* -------------------------------------------------------------------------
 * Fonctions trigonométriques entières (scalées x10000)
 * ------------------------------------------------------------------------- */
static int32_t prv_sin_tenth_deg(int16_t tenth_deg) {
    while (tenth_deg > 1800)  tenth_deg -= 3600;
    while (tenth_deg < -1800) tenth_deg += 3600;

    int32_t sign = 1;
    if (tenth_deg < 0) {
        sign = -1;
        tenth_deg = -tenth_deg;
    }
    if (tenth_deg > 900) {
        tenth_deg = 1800 - tenth_deg;
    }
    if (tenth_deg > 900) tenth_deg = 900;

    int16_t deg = tenth_deg / 10;
    int16_t rem = tenth_deg % 10;

    int32_t v0 = (int32_t)s_sin_lut_90[deg];
    int32_t v1 = (deg < 90) ? (int32_t)s_sin_lut_90[deg + 1] : 10000;
    int32_t val = v0 + ((v1 - v0) * rem) / 10;

    return sign * val;
}

static int32_t prv_cos_tenth_deg(int16_t tenth_deg) {
    return prv_sin_tenth_deg(900 - tenth_deg);
}

/* -------------------------------------------------------------------------
 * Implémentation des fonctions publiques
 * ------------------------------------------------------------------------- */

bool app_odometry_Init(int32_t track_gauge_mm) {
    if (track_gauge_mm > 10) {
        s_track_gauge_mm = track_gauge_mm;
    } else {
        s_track_gauge_mm = ODOMETRY_DEFAULT_TRACK_GAUGE_MM;
    }

    app_odometry_Reset();
    s_initialized = true;
    return true;
}

void app_odometry_Reset(void) {
    bsp_encoder_ResetAll();

    taskENTER_CRITICAL();
    s_pose.x_mm                = 0;
    s_pose.y_mm                = 0;
    s_pose.theta_deg           = 0;
    s_pose.theta_tenth_deg     = 0;
    s_pose.distance_mm         = 0;
    s_pose.linear_speed_mm_s   = 0;
    s_pose.angular_speed_deg_s = 0;
    s_pose.left_dist_mm        = 0;
    s_pose.right_dist_mm       = 0;

    s_x_um                     = 0;
    s_y_um                     = 0;
    s_dist_um                  = 0;
    s_theta_udeg               = 0;
    s_prev_left_ticks          = 0;
    s_prev_right_ticks         = 0;
    taskEXIT_CRITICAL();
}

void app_odometry_SetPose(int32_t x_mm, int32_t y_mm, int16_t theta_deg) {
    while (theta_deg > 180)  theta_deg -= 360;
    while (theta_deg < -180) theta_deg += 360;

    taskENTER_CRITICAL();
    s_pose.x_mm            = x_mm;
    s_pose.y_mm            = y_mm;
    s_x_um                 = (int64_t)x_mm * 1000LL;
    s_y_um                 = (int64_t)y_mm * 1000LL;

    s_pose.theta_deg       = theta_deg;
    s_pose.theta_tenth_deg = (int16_t)(theta_deg * 10);
    s_theta_udeg           = (int64_t)theta_deg * 1000000LL;
    taskEXIT_CRITICAL();
}

void app_odometry_SetTrackGauge(int32_t track_gauge_mm) {
    if (track_gauge_mm > 10) {
        s_track_gauge_mm = track_gauge_mm;
    }
}

void app_odometry_SetLeftTrim(int32_t permille) {
    if (permille < 900)  permille = 900;
    if (permille > 1100) permille = 1100;
    s_left_trim_permille = permille;
}

int32_t app_odometry_GetLeftTrim(void) {
    return s_left_trim_permille;
}

void app_odometry_SetRightTrim(int32_t permille) {
    if (permille < 900)  permille = 900;
    if (permille > 1100) permille = 1100;
    s_right_trim_permille = permille;
}

int32_t app_odometry_GetRightTrim(void) {
    return s_right_trim_permille;
}

void app_odometry_Process(void) {
    if (!s_initialized) {
        return;
    }

    /* 1. Lecture des ticks cumulés et intégration protégée */
    int64_t curr_left_ticks  = bsp_encoder_GetTicks(ENCODER_LEFT);
    int64_t curr_right_ticks = bsp_encoder_GetTicks(ENCODER_RIGHT);
    int32_t left_dist_mm     = bsp_encoder_GetDistanceMm(ENCODER_LEFT);
    int32_t right_dist_mm    = bsp_encoder_GetDistanceMm(ENCODER_RIGHT);
    int32_t v_left           = bsp_encoder_GetSpeedMmS(ENCODER_LEFT);
    int32_t v_right          = bsp_encoder_GetSpeedMmS(ENCODER_RIGHT);

    taskENTER_CRITICAL();
    int64_t delta_left_ticks  = curr_left_ticks - s_prev_left_ticks;
    int64_t delta_right_ticks = curr_right_ticks - s_prev_right_ticks;

    s_prev_left_ticks  = curr_left_ticks;
    s_prev_right_ticks = curr_right_ticks;

    /* 2. Conversion en micromètres (um) + facteurs de trim gauche/droite */
    int64_t delta_left_um  = (delta_left_ticks * (int64_t)ENCODER_WHEEL_CIRC_UM) / (int64_t)ENCODER_TICKS_PER_REV;
    int64_t delta_right_um = (delta_right_ticks * (int64_t)ENCODER_WHEEL_CIRC_UM) / (int64_t)ENCODER_TICKS_PER_REV;
    delta_left_um  = (delta_left_um * (int64_t)s_left_trim_permille) / 1000LL;
    delta_right_um = (delta_right_um * (int64_t)s_right_trim_permille) / 1000LL;

    /* 3. Déplacement linéaire moyen (um) */
    int64_t delta_dist_um = (delta_right_um + delta_left_um) / 2LL;

    /* 4. Rotation élémentaire en microdegrés (évite toute troncature sur ticks 10 ms) */
    int64_t turn_circ_um = (2LL * PI_NUM_355 * (int64_t)s_track_gauge_mm * 1000LL) / PI_DEN_113;
    int64_t delta_theta_udeg = 0;
    if (turn_circ_um > 0) {
        delta_theta_udeg = ((delta_right_um - delta_left_um) * 360000000LL) / turn_circ_um;
    }

    /* 5. Intégration Runge-Kutta 2 (Point milieu) */
    int64_t theta_mid_udeg = s_theta_udeg + (delta_theta_udeg / 2LL);
    int16_t theta_mid_tenth = (int16_t)(theta_mid_udeg / 100000LL);
    int32_t cos_val = prv_cos_tenth_deg(theta_mid_tenth);
    int32_t sin_val = prv_sin_tenth_deg(theta_mid_tenth);

    s_x_um    += (delta_dist_um * (int64_t)cos_val) / 10000LL;
    s_y_um    += (delta_dist_um * (int64_t)sin_val) / 10000LL;
    s_dist_um += delta_dist_um;

    s_theta_udeg += delta_theta_udeg;
    while (s_theta_udeg > 180000000LL)  s_theta_udeg -= 360000000LL;
    while (s_theta_udeg < -180000000LL) s_theta_udeg += 360000000LL;

    s_pose.theta_tenth_deg = (int16_t)(s_theta_udeg / 100000LL);
    s_pose.theta_deg       = (int16_t)(s_theta_udeg / 1000000LL);
    s_pose.x_mm          = (int32_t)(s_x_um / 1000LL);
    s_pose.y_mm          = (int32_t)(s_y_um / 1000LL);
    s_pose.distance_mm   = (int32_t)(s_dist_um / 1000LL);

    s_pose.left_dist_mm  = left_dist_mm;
    s_pose.right_dist_mm = right_dist_mm;

    /* 6. Vitesses instantanées fournies par bsp_encoder */
    s_pose.linear_speed_mm_s = (v_right + v_left) / 2;

    int64_t omega_num = ((int64_t)(v_right - v_left) * 180LL * PI_DEN_113);
    int64_t omega_den = (PI_NUM_355 * (int64_t)s_track_gauge_mm);
    if (omega_den > 0) {
        s_pose.angular_speed_deg_s = (int16_t)(omega_num / omega_den);
    } else {
        s_pose.angular_speed_deg_s = 0;
    }
    taskEXIT_CRITICAL();
}

void app_odometry_GetPose(odometry_pose_t *pose) {
    if (pose != NULL) {
        taskENTER_CRITICAL();
        *pose = s_pose;
        taskEXIT_CRITICAL();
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
    int16_t tenths = s_pose.theta_tenth_deg % 10;
    if (tenths < 0) tenths = -tenths;
    printf("[ODO] X=%ld mm | Y=%ld mm | Th=%d.%d deg | Dist=%ld mm | Vit=%ld mm/s\r\n",
           (long)s_pose.x_mm,
           (long)s_pose.y_mm,
           (int)s_pose.theta_deg,
           (int)tenths,
           (long)s_pose.distance_mm,
           (long)s_pose.linear_speed_mm_s);
}
