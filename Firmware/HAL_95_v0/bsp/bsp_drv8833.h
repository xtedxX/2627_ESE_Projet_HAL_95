/*
 * bsp_drv8833.h
 *
 * Driver BSP pour le pont en H double DRV8833 (Texas Instruments).
 * Commande des 2 moteurs DC FIT0483 (roues Gauche et Droite du robot HAL_95).
 * Découpage PWM à 20 kHz sur TIM1 (CH1..CH4) en mode Slow Decay (Drive-Brake).
 *
 * Conforme aux directives d'architecture embarquée (EMBEDDED_ARCHITECTURE_SKILL.md) :
 * - Aucune dépendance matérielle STM32 / HAL exposée dans ce header
 * - Exécution 100% non-bloquante (zéro HAL_Delay)
 * - Zéro allocation dynamique
 * - Unités physiques réelles (pourcentages entiers signés -100% à +100%)
 */

#ifndef BSP_DRV8833_H_
#define BSP_DRV8833_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/**
 * @brief Identifiant des moteurs du robot
 */
typedef enum {
    DRV8833_MOTOR_LEFT  = 0,  /* Moteur A (connecteur J2, roue Gauche) */
    DRV8833_MOTOR_RIGHT = 1,  /* Moteur B (connecteur J4, roue Droite) */
    DRV8833_MOTOR_COUNT
} drv8833_motor_id_t;

/**
 * @brief Mode d'arrêt du moteur
 */
typedef enum {
    DRV8833_STOP_BRAKE = 0,   /* Freinage actif (court-circuit d'induit à la masse) */
    DRV8833_STOP_COAST = 1    /* Roue libre (sorties en haute impédance Hi-Z) */
} drv8833_stop_mode_t;

/**
 * @brief Mode de découpage PWM
 */
typedef enum {
    DRV8833_DECAY_SLOW = 0,   /* Slow Decay (Drive-Brake : recommandé pour asservissement) */
    DRV8833_DECAY_FAST = 1    /* Fast Decay (Drive-Coast) */
} drv8833_decay_mode_t;

/**
 * @brief Structure de statut et télémétrie du sous-système de propulsion
 */
typedef struct {
    bool                 enabled;          /* true si le driver est réveillé (nSLEEP = 1) */
    bool                 fault;            /* true si un défaut OCP/TSD/UVLO est détecté (nFAULT = 0) */
    int16_t              speed_left_pct;   /* Consigne actuelle moteur gauche (-100% à +100%) */
    int16_t              speed_right_pct;  /* Consigne actuelle moteur droit (-100% à +100%) */
    drv8833_stop_mode_t  stop_mode;        /* Mode d'arrêt par défaut (Brake ou Coast) */
    drv8833_decay_mode_t decay_mode;       /* Mode de découpage (Slow ou Fast Decay) */
} drv8833_status_t;

/**
 * @brief Initialise le driver DRV8833 et les 4 canaux PWM de TIM1.
 *        Configure les sorties à l'arrêt (Brake), réveille le driver (nSLEEP = 1)
 *        et active le MOE (Main Output Enable).
 * @return true si l'initialisation a réussi, false sinon.
 */
bool bsp_drv8833_Init(void);

/**
 * @brief Active ou met en veille le DRV8833 (broche nSLEEP).
 * @param enable true pour réveiller le driver, false pour le mettre en veille (< 2.5 µA).
 */
void bsp_drv8833_Enable(bool enable);

/**
 * @brief Indique si le driver est actuellement actif (nSLEEP = 1).
 */
bool bsp_drv8833_IsEnabled(void);

/**
 * @brief Vérifie si un défaut est actif sur le DRV8833 (nFAULT = 0).
 * @return true si un défaut est présent (surintensité OCP, surchauffe TSD, sous-tension UVLO).
 */
bool bsp_drv8833_IsFault(void);

/**
 * @brief Acquitte et réinitialise l'indicateur de défaut logiciel.
 */
void bsp_drv8833_ClearFault(void);

/**
 * @brief Configure l'inversion logique de rotation d'un moteur.
 *        Permet d'ajuster le sens sans modifier le câblage.
 * @param motor Identifiant du moteur (LEFT ou RIGHT).
 * @param inverted true pour inverser le sens de rotation, false pour le sens direct.
 */
void bsp_drv8833_SetInverted(drv8833_motor_id_t motor, bool inverted);

/**
 * @brief Définit le mode d'arrêt par défaut lorsque la vitesse est nulle.
 * @param stop_mode DRV8833_STOP_BRAKE (freinage actif) ou DRV8833_STOP_COAST (roue libre).
 */
void bsp_drv8833_SetDefaultStopMode(drv8833_stop_mode_t stop_mode);

/**
 * @brief Définit le mode de découpage PWM (Slow Decay par défaut).
 * @param decay_mode DRV8833_DECAY_SLOW ou DRV8833_DECAY_FAST.
 */
void bsp_drv8833_SetDecayMode(drv8833_decay_mode_t decay_mode);

/**
 * @brief Définit la consigne de vitesse d'un moteur.
 * @param motor Identifiant du moteur (LEFT ou RIGHT).
 * @param speed_pct Vitesse en pourcentage signé de -100 à +100%.
 *                  > 0 : Marche avant
 *                  < 0 : Marche arrière
 *                  0 : Arrêt selon le stop_mode configuré (Brake par défaut)
 */
void bsp_drv8833_SetSpeed(drv8833_motor_id_t motor, int16_t speed_pct);

/**
 * @brief Définit simultanément la consigne de vitesse des deux roues (propulsion différentielle).
 * @param speed_left_pct Consigne moteur gauche (-100 à +100%).
 * @param speed_right_pct Consigne moteur droit (-100 à +100%).
 */
void bsp_drv8833_SetSpeeds(int16_t speed_left_pct, int16_t speed_right_pct);

/**
 * @brief Arrête immédiatement un moteur avec le mode d'arrêt spécifié.
 * @param motor Identifiant du moteur.
 * @param stop_mode Mode d'arrêt (BRAKE ou COAST).
 */
void bsp_drv8833_Stop(drv8833_motor_id_t motor, drv8833_stop_mode_t stop_mode);

/**
 * @brief Arrête immédiatement tous les moteurs du robot.
 * @param stop_mode Mode d'arrêt (BRAKE ou COAST).
 */
void bsp_drv8833_StopAll(drv8833_stop_mode_t stop_mode);

/**
 * @brief Indique si les moteurs sont actuellement freinés (arrêt actif).
 * @return true si les consignes de vitesse sont à 0 et en mode STOP_BRAKE.
 */
bool bsp_drv8833_IsBraked(void);

/**
 * @brief Récupère une copie de l'état actuel du système de motorisation.
 * @param status Pointeur vers la structure de destination.
 */
void bsp_drv8833_GetStatus(drv8833_status_t *status);

/**
 * @brief Affiche un rapport d'état formaté sur le port série (USART3 ST-LINK).
 */
void bsp_drv8833_PrintStatus(void);

/**
 * @brief Renseigne un buffer texte avec l'état matériel bas-niveau complet (pins, CCR, MOE).
 */
void bsp_drv8833_GetDiagnostics(char *buf, size_t max_len);

/**
 * @brief Routine de service d'interruption appelée lors d'un front descendant sur nFAULT.
 *        À appeler depuis HAL_GPIO_EXTI_Callback(DRV_nFAULT_Pin).
 *        Exécution ultra-rapide (< 1 µs) : coupe le driver et arme le drapeau de défaut.
 */
void bsp_drv8833_OnInterrupt(void);

/**
 * @brief Traitement périodique non-bloquant du sous-système moteur.
 *        À appeler dans la boucle principale. Surveille la broche nFAULT
 *        et gère le délai de réveil post-sleep (tWAKE = 1 ms).
 */
void bsp_drv8833_Process(void);

#endif /* BSP_DRV8833_H_ */
