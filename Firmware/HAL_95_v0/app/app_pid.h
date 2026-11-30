/*
 * app_pid.h
 *
 * Régulateur PID et contrôleur de mouvement différentiel pour HAL_95.
 * Arithmétique 100% ENTIÈRE (Zéro FPU, Zéro float).
 * - Asservissement en distance linéaire (mm entiers)
 * - Asservissement en cap angulaire (degrés entiers)
 * - Gains normalisés par 1000 (ex: Kp=1000 équivaut à 1.0)
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Couche APP : zéro dépendance STM32 / HAL
 * - Zéro allocation dynamique
 */

#ifndef APP_PID_H_
#define APP_PID_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Structure générique d'un contrôleur PID entier avec anti-windup
 *        Tous les gains sont scalés x1000.
 */
typedef struct {
  int32_t kp;      /* Gain proportionnel (scalé x1000) */
  int32_t ki;      /* Gain intégral (scalé x1000) */
  int32_t kd;      /* Gain dérivé (scalé x1000) */
  int32_t out_min; /* Seuil minimum de sortie (pourcentage PWM -100 à +100) */
  int32_t out_max; /* Seuil maximum de sortie (pourcentage PWM -100 à +100) */
  int32_t integral_limit; /* Saturation de l'intégrale (anti-windup scalé) */
  int32_t integral;       /* Somme accumulée de l'erreur */
  int32_t prev_error;     /* Erreur au cycle précédent */
  bool has_prev;          /* Indicateur d'initialisation de prev_error */
} pid_controller_t;

/**
 * @brief Paramètres d'un ordre de déplacement pour le contrôleur de mouvement
 */
typedef struct {
  int32_t target_dist_mm;     /* Distance cible cumulée (mm entiers) */
  int16_t target_heading_deg; /* Cap cible (degrés entiers) */
  int16_t max_speed_pct;      /* Vitesse max autorisée (pourcentage 0-100%) */
  int16_t min_speed_pct; /* Vitesse min pour vaincre le frottement statique */
  int32_t tolerance_dist_mm; /* Tolérance d'arrivée (mm entiers) */
  bool active;               /* true si l'asservissement est en cours */
  bool target_reached;       /* true si la cible est atteinte */
} motion_cmd_t;

/**
 * @brief Initialise les régulateurs PID et le contrôleur de mouvement.
 */
void app_pid_Init(void);

/**
 * @brief Réinitialise l'état interne (intégrateurs à zéro, commandes stoppées).
 */
void app_pid_Reset(void);

/**
 * @brief Configure une consigne de déplacement rectiligne (distance + cap).
 * @param target_dist_mm Distance odométrique cible (mm).
 * @param target_heading_deg Cap souhaité (0° pour aller tout droit).
 * @param max_speed_pct Plafond de vitesse moteur en pourcentage (ex: 30%).
 */
void app_pid_SetTarget(int32_t target_dist_mm, int16_t target_heading_deg,
                       int16_t max_speed_pct);

/**
 * @brief Interrompt l'asservissement en cours.
 */
void app_pid_Stop(void);

/**
 * @brief Indique si la consigne courante a été atteinte dans la tolérance
 * définie.
 */
bool app_pid_IsTargetReached(void);
bool app_pid_IsActive(void);
void app_pid_SetMinPwm(uint8_t min_pwm_pct);
uint8_t app_pid_GetMinPwm(void);

/**
 * @brief Calcule les consignes PWM gauche et droite à partir de la pose
 * odométrique. À appeler périodiquement (ex: toutes les 20 ms).
 * @param dt_ms Intervalle de temps écoulé en millisecondes (ex: 20).
 * @param out_pwm_left Pointeur vers la consigne PWM moteur gauche résultante
 * (-100 à +100).
 * @param out_pwm_right Pointeur vers la consigne PWM moteur droit résultante
 * (-100 à +100).
 */
void app_pid_Process(uint32_t dt_ms, int16_t *out_pwm_left,
                     int16_t *out_pwm_right);

#endif /* APP_PID_H_ */
