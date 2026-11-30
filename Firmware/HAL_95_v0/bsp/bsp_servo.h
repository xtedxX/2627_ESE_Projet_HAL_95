/*
 * bsp_servo.h
 *
 * Driver BSP pour le servomoteur de pince du robot HAL_95 (DMS-MG90).
 * PC6 pilotée par TIM8 Channel 1 (50 Hz / 20 ms).
 *
 * SÉCURITÉ THERMIQUE STRICTE (ANTI-SURCHAUFFE) :
 * - Le signal PWM n'est envoyé que pendant le mouvement (timeout 500 ms),
 *   puis le PWM est AUTOMATIQUEMENT COUPÉ (CCR1 = 0).
 * - Consommation nulle au repos, aucune chauffe possible même en cas de butée mécanique.
 *
 * PLAGE ANGULAIRE & BALAYAGE (0° à 180°) :
 * - Position initiale au boot : 90° (neutre / 1500 µs).
 * - Balayage et pilotage complet autorisés de 0° à 180° (1000 µs à 2000 µs).
 * - Mâchoires inversées : OUVRIR = 75°, FERMER/SAISIR = 105°.
 */

#ifndef BSP_SERVO_H_
#define BSP_SERVO_H_

#include <stdbool.h>
#include <stdint.h>

/* Plage angulaire complète 0° à 180° avec centrage initial à 90° */
#define SERVO_SAFE_MIN_ANGLE_DEG       0U   /* Butée mini absolue (0°) */
#define SERVO_SAFE_MAX_ANGLE_DEG     180U   /* Butée maxi absolue (180°) */

/* Angles de repère mécaniques calibrés */
#define SERVO_ANGLE_CENTER_DEG        90U   /* Point milieu neutre (1500 µs) */
#define SERVO_ANGLE_OPEN_DEG          50U   /* Angle ouverture pince large (1277 µs) */
#define SERVO_ANGLE_CLOSE_DEG        162U   /* Angle fermeture / saisie canette avec tension légère (1900 µs) */

/* Rétro-compatibilité macros de test */
#define SERVO_ANGLE_TEST_MIN_DEG     SERVO_ANGLE_OPEN_DEG
#define SERVO_ANGLE_TEST_MAX_DEG     SERVO_ANGLE_CLOSE_DEG

/* Durée max d'activation du PWM par mouvement (en ms) avant coupure anti-chauffe */
#define SERVO_PWM_TIMEOUT_MS         1200U

/* Paramètres du balayage automatique progressif (0° <-> 180°) */
#define SERVO_SWEEP_STEP_MS           20U   /* Intervalle entre chaque pas (ms) */
#define SERVO_SWEEP_STEP_DEG           2U   /* Incrément angulaire par pas (2° pour mouvement ultra-doux) */

/**
 * @brief Initialise le servomoteur, le place au centre neutre (90°) puis coupe le PWM après 500 ms.
 */
bool bsp_servo_Init(void);

/**
 * @brief Tâche de fond périodique non-bloquante du servomoteur.
 *        Gère le balayage doux non-bloquant et coupe automatiquement le PWM après chaque mouvement.
 */
void bsp_servo_Process(void);

/**
 * @brief Positionne le servo à un angle donné (bridé entre 0° et 180°).
 *        Active le PWM pendant 500 ms puis coupe automatiquement.
 */
void bsp_servo_SetAngle(uint8_t angle_deg);

/**
 * @brief Lance un balayage automatique doux : 90° -> 0° -> 180° -> 90° avec coupure PWM finale.
 */
void bsp_servo_StartSweep(void);

/**
 * @brief Arrête immédiatement le balayage automatique en cours et coupe le PWM.
 */
void bsp_servo_StopSweep(void);

/**
 * @brief Indique si un balayage automatique est en cours d'exécution.
 */
bool bsp_servo_IsSweeping(void);

/**
 * @brief Raccourcis de positionnement
 */
void bsp_servo_GoCenter(void);
void bsp_servo_GoMin(void);
void bsp_servo_GoMax(void);
void bsp_servo_GripperOpen(void);
void bsp_servo_GripperClose(void);

/**
 * @brief Retourne le dernier angle consigné.
 */
uint8_t bsp_servo_GetAngle(void);

/**
 * @brief Coupe immédiatement le signal PWM (roue libre / sécurité).
 */
void bsp_servo_Disable(void);

#endif /* BSP_SERVO_H_ */
