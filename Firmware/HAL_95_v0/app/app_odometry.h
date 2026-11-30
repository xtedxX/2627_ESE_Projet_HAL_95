/*
 * app_odometry.h
 *
 * Module d'odométrie différentielle pour le robot mobile autonome HAL_95.
 * Calcule la pose 2D du robot (X, Y, Theta) ainsi que la distance curviligne
 * et les vitesses linéaire et angulaire à partir des mesures encodeurs
 * (bsp_encoder).
 *
 * Paramètres mécaniques :
 * - Entraxe des roues (Track Gauge L) : 108.12 mm (mesuré sur HAL_95)
 * - Diamètre des roues (FIT0494 D)    : 43.00 mm
 * - Résolution encodeur              : 2800 ticks/tour (7 PPR x 4 [TI12] x 100)
 *
 * Directives architecturales (EMBEDDED_ARCHITECTURE_SKILL.md) :
 * - Couche APP : aucune dépendance matérielle STM32 / HAL
 * - Zéro allocation dynamique
 * - Exécution 100% non-bloquante
 * - Arithmétique 100% entière (Zéro flottant, Zéro FPU)
 */

#ifndef APP_ODOMETRY_H_
#define APP_ODOMETRY_H_

#include <stdbool.h>
#include <stdint.h>

/* -------------------------------------------------------------------------
 * Constantes mécaniques & géométriques (Arithmétique 100% entière)
 * ------------------------------------------------------------------------- */
#define ODOMETRY_DEFAULT_TRACK_GAUGE_MM                                        \
  108U /* Entraxe réel mesuré des roues HAL_95 (108.12 mm) */
#define ODOMETRY_DEFAULT_WHEEL_DIAMETER_MM                                     \
  43U /* Diamètre roue FIT0494 (43 mm) */

/**
 * @brief Pose 2D et cinématique complète du robot (Arithmétique 100% entière)
 */
typedef struct {
  int32_t x_mm;      /* Position X dans le repère local (mm) */
  int32_t y_mm;      /* Position Y dans le repère local (mm) */
  int16_t theta_deg; /* Orientation en degrés (-180 à +180 deg) */
  int16_t
      theta_tenth_deg; /* Orientation en dixièmes de degrés (-1800 à +1800) */
  int32_t distance_mm; /* Distance curviligne totale signée parcourue (mm) */
  int32_t
      linear_speed_mm_s; /* Vitesse linéaire d'avancement du centre (mm/s) */
  int16_t angular_speed_deg_s; /* Vitesse de rotation (deg/s) */
  int32_t left_dist_mm;        /* Distance cumulée roue gauche (mm) */
  int32_t right_dist_mm;       /* Distance cumulée roue droite (mm) */
} odometry_pose_t;

/**
 * @brief Initialise le module d'odométrie avec l'entraxe spécifié.
 * @param track_gauge_mm Entraxe des roues en mm (passer <= 0 pour 108 mm).
 * @return true si l'initialisation a réussi.
 */
bool app_odometry_Init(int32_t track_gauge_mm);

/**
 * @brief Réinitialise la pose à l'origine (x=0, y=0, theta=0, distance=0)
 *        et remet à zéro les encodeurs matériels.
 */
void app_odometry_Reset(void);

/**
 * @brief Force la pose du robot à des coordonnées et orientation données.
 * @param x_mm Nouvelle coordonnée X (mm).
 * @param y_mm Nouvelle coordonnée Y (mm).
 * @param theta_deg Nouvelle orientation en degrés (-180 à +180).
 */
void app_odometry_SetPose(int32_t x_mm, int32_t y_mm, int16_t theta_deg);

/**
 * @brief Modifie l'entraxe des roues utilisé dans les calculs cinématiques.
 * @param track_gauge_mm Nouvel entraxe (mm).
 */
void app_odometry_SetTrackGauge(int32_t track_gauge_mm);
void app_odometry_SetLeftTrim(int32_t permille);
int32_t app_odometry_GetLeftTrim(void);
void app_odometry_SetRightTrim(int32_t permille);
int32_t app_odometry_GetRightTrim(void);

/**
 * @brief Met à jour l'odométrie à partir des distances fournies par le BSP
 * encodeur. Intégration différentielle Runge-Kutta 2 en pur arithmétique
 * entière. À appeler périodiquement dans la super-boucle.
 */
void app_odometry_Process(void);

/**
 * @brief Récupère une copie instantanée de la pose du robot.
 * @param pose Pointeur vers la structure de destination.
 */
void app_odometry_GetPose(odometry_pose_t *pose);

/**
 * @brief Retourne la distance curviligne cumulée parcourue par le robot (mm).
 */
int32_t app_odometry_GetDistanceMm(void);

/**
 * @brief Retourne la coordonnée X actuelle (mm).
 */
int32_t app_odometry_GetX(void);

/**
 * @brief Retourne la coordonnée Y actuelle (mm).
 */
int32_t app_odometry_GetY(void);

/**
 * @brief Retourne le cap actuel en degrés (-180 à +180 deg).
 */
int16_t app_odometry_GetThetaDeg(void);

/**
 * @brief Retourne la vitesse linéaire instantanée (mm/s).
 */
int32_t app_odometry_GetLinearSpeedMmS(void);

/**
 * @brief Affiche la pose odométrique formatée sur USART3 (compatible
 * newlib-nano).
 */
void app_odometry_PrintStatus(void);

#endif /* APP_ODOMETRY_H_ */
