/*
 * bsp_encoder.h
 *
 * Driver BSP pour les encodeurs incrémentaux en quadrature (mode x4 TI12)
 * des motoréducteurs DFRobot FIT0483 (7 paires de pôles, réducteur 100:1)
 * équipés des roues FIT0494 (Ø 43 mm).
 *
 * Affectation matérielle (STM32G431) :
 * - ENCODER_LEFT  (ENCODER_1) : TIM2 (32 bits) sur PA0 (CH1) / PA1 (CH2)
 * - ENCODER_RIGHT (ENCODER_2) : TIM3 (16 bits) sur PA6 (CH1) / PA4 (CH2)
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune dépendance STM32 / HAL exposée dans ce header
 * - Zéro allocation dynamique, exécution 100% non-bloquante
 * - Odométrie (x, y, theta) volontairement exclue (couche APP)
 */

#ifndef BSP_ENCODER_H_
#define BSP_ENCODER_H_

#include <stdbool.h>
#include <stdint.h>

/* -------------------------------------------------------------------------
 * Paramètres mécaniques (Roues FIT0494 + Motoréducteurs FIT0483)
 * Arithmétique 100% entière (micromètres et entiers signés)
 * ------------------------------------------------------------------------- */
#define ENCODER_WHEEL_DIAMETER_MM   44U
#define ENCODER_WHEEL_CIRC_UM       139279U /* Calibré avec TRIM 985/993 (136816 * 1018 / 1000) */
#define ENCODER_TICKS_PER_REV       2800U   /* 7 PPR x 4 (TI12) x 100 (réducteur) */
#define ENCODER_SPEED_WINDOW_MS     50U     /* Fenêtre de calcul vitesse (20 Hz) */

/**
 * @brief Identifiant d'un encodeur de roue
 */
typedef enum {
    ENCODER_LEFT  = 0,  /* ENCODER_1 (TIM2 : PA0 / PA1) */
    ENCODER_RIGHT = 1,  /* ENCODER_2 (TIM3 : PA6 / PA4) */
    ENCODER_COUNT
} encoder_id_t;

/**
 * @brief Données cinématiques d'une roue (en entiers)
 */
typedef struct {
    int64_t total_ticks;   /* Ticks cumulés signés depuis Init/Reset */
    int32_t delta_ticks;   /* Ticks mesurés sur la dernière fenêtre vitesse */
    int32_t distance_mm;   /* Distance cumulée parcourue (mm entiers) */
    int32_t speed_mm_s;    /* Vitesse linéaire instantanée (mm/s entiers) */
    int16_t speed_rpm;     /* Vitesse de rotation de la roue (tr/min entiers) */
} encoder_wheel_data_t;

/**
 * @brief Copie instantanée de l'état des deux encodeurs
 */
typedef struct {
    encoder_wheel_data_t left;
    encoder_wheel_data_t right;
    uint32_t             timestamp_ms;
} encoder_status_t;

/**
 * @brief  Démarre les timers TIM2 et TIM3 en mode encodeur quadrature TI12.
 * @return true si l'initialisation a réussi, false sinon.
 */
bool bsp_encoder_Init(void);

/**
 * @brief  Mise à jour coopérative non-bloquante (à appeler dans while(1)).
 *         Lit les compteurs matériels (gestion wraparound 16/32 bits)
 *         et calcule la vitesse sur une fenêtre fixe de 50 ms.
 */
void bsp_encoder_Process(void);

/**
 * @brief  Réinitialise le compteur et la distance d'un encodeur à 0.
 */
void bsp_encoder_Reset(encoder_id_t enc);

/**
 * @brief  Réinitialise les deux encodeurs à 0.
 */
void bsp_encoder_ResetAll(void);

/**
 * @brief  Inverse logiciellement le signe d'un encodeur (montage symétrique).
 */
void bsp_encoder_SetInverted(encoder_id_t enc, bool inverted);

/**
 * @brief  Retourne le nombre total de ticks cumulés (signés) d'un encodeur.
 */
int64_t bsp_encoder_GetTicks(encoder_id_t enc);

/**
 * @brief  Retourne la distance cumulée parcourue par une roue (en mm entiers).
 */
int32_t bsp_encoder_GetDistanceMm(encoder_id_t enc);

/**
 * @brief  Retourne la vitesse linéaire d'une roue (en mm/s entiers).
 */
int32_t bsp_encoder_GetSpeedMmS(encoder_id_t enc);

/**
 * @brief  Retourne la vitesse angulaire d'une roue (en tr/min, RPM entiers).
 */
int16_t bsp_encoder_GetSpeedRpm(encoder_id_t enc);

/**
 * @brief  Récupère une copie complète de l'état des deux encodeurs.
 */
void bsp_encoder_GetStatus(encoder_status_t *status);

/**
 * @brief  Affiche l'état des deux encodeurs sur la console ST-LINK (USART3).
 */
void bsp_encoder_PrintStatus(void);

#endif /* BSP_ENCODER_H_ */

