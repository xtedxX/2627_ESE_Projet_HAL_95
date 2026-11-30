/*
 * bsp_drv8833.c
 *
 * Driver BSP pour le pont en H double DRV8833 (Texas Instruments).
 * Commande des 2 moteurs DC FIT0483 (roues Gauche et Droite du robot HAL_95).
 * Découpage PWM à 20 kHz sur TIM1 (CH1..CH4) en mode Slow Decay (Drive-Brake).
 *
 * Conforme aux directives d'architecture embarquée (EMBEDDED_ARCHITECTURE_SKILL.md) :
 * - Aucune attente active (zéro HAL_Delay)
 * - Encapsulation stricte par static
 * - Variables partagées avec l'ISR protégées par volatile
 * - Pas d'allocation dynamique
 */

#include "bsp_drv8833.h"
#include "bsp_esp32_bt.h"
#include "main.h"
#include "tim.h"
#include <stdio.h>

#define printf(...) ((void)0)

/* --- Structure de description matérielle d'un moteur --- */
typedef struct {
    uint32_t ch_pos;      /* Canal TIM1 relié au pôle + du moteur */
    uint32_t ch_neg;      /* Canal TIM1 relié au pôle - du moteur */
    bool     inverted;    /* Inversion logique du sens de rotation */
    int16_t  speed_pct;   /* Consigne actuelle (-100% à +100%) */
} motor_hw_t;

/* --- Variables d'état privées du driver --- */
static bool                 s_enabled          = false;
static volatile bool        s_fault            = false;
static bool                 s_fault_pin_active = false;
static uint32_t             s_fault_since_ms   = 0;
static drv8833_stop_mode_t  s_stop_mode        = DRV8833_STOP_BRAKE;
static drv8833_decay_mode_t s_decay_mode       = DRV8833_DECAY_SLOW;

/*
 * Affectation matérielle des canaux de TIM1 :
 * - Moteur A (Gauche, Connecteur J2) :
 *     Pin 1 (Motor +) -> AOUT1 -> AIN1 -> TIM1_CH1 (ch_pos)
 *     Pin 6 (Motor -) -> AOUT2 -> AIN2 -> TIM1_CH2 (ch_neg)
 *
 * - Moteur B (Droit, Connecteur J4) :
 *     Pin 1 (Motor +) -> BOUT2 -> BIN2 -> TIM1_CH4 (ch_pos)  <-- Correction câblage J4
 *     Pin 6 (Motor -) -> BOUT1 -> BIN1 -> TIM1_CH3 (ch_neg)  <-- Correction câblage J4
 */
static motor_hw_t s_motors[DRV8833_MOTOR_COUNT] = {
    [DRV8833_MOTOR_LEFT] = {
        .ch_pos    = TIM_CHANNEL_1,
        .ch_neg    = TIM_CHANNEL_2,
        .inverted  = false,
        .speed_pct = 0
    },
    [DRV8833_MOTOR_RIGHT] = {
        .ch_pos    = TIM_CHANNEL_4, /* Corrigé : J4 Pin 1 = BOUT2 / BIN2 */
        .ch_neg    = TIM_CHANNEL_3, /* Corrigé : J4 Pin 6 = BOUT1 / BIN1 */
        .inverted  = true,          /* Montage symétrique roue droite sur le châssis */
        .speed_pct = 0
    }
};

/* --- Prototypes des fonctions statiques privées --- */
static void apply_motor_pwm(drv8833_motor_id_t motor);

/* --- Implémentation des fonctions publiques --- */

bool bsp_drv8833_Init(void) {
    if (htim1.Instance == NULL) {
        return false;
    }

    /* 1. Mettre les registres de comparaison CCR à 0 avant démarrage */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);

    /* 2. Démarrer les 4 canaux PWM une fois pour toutes */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    /* 3. Activer explicitement le Main Output Enable (MOE) pour TIM1 */
    __HAL_TIM_MOE_ENABLE(&htim1);

    /* 4. Réveiller le DRV8833 (nSLEEP = 1) */
    HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_SET);
    s_enabled = true;
    s_fault = false;

    /* 5. Initialiser les moteurs à l'arrêt en mode Brake (identique HAL_95) */
    s_stop_mode = DRV8833_STOP_BRAKE;
    s_decay_mode = DRV8833_DECAY_SLOW;
    bsp_drv8833_StopAll(s_stop_mode);

    return true;
}

void bsp_drv8833_Enable(bool enable) {
    if (enable) {
        HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_SET);
        s_enabled = true;
        __HAL_TIM_MOE_ENABLE(&htim1);

        /* Réappliquer les consignes courantes */
        apply_motor_pwm(DRV8833_MOTOR_LEFT);
        apply_motor_pwm(DRV8833_MOTOR_RIGHT);
    } else {
        /* Couper les sorties PWM et passer en veille basse consommation */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);

        HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_RESET);
        s_enabled = false;
    }
}

bool bsp_drv8833_IsEnabled(void) {
    return s_enabled;
}

bool bsp_drv8833_IsFault(void) {
    return s_fault;
}

void bsp_drv8833_ClearFault(void) {
    s_fault = false;
    /* Vérifier si la broche physique est redevenue haute */
    if (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_SET) {
        if (s_enabled) {
            apply_motor_pwm(DRV8833_MOTOR_LEFT);
            apply_motor_pwm(DRV8833_MOTOR_RIGHT);
        }
    }
}

void bsp_drv8833_SetInverted(drv8833_motor_id_t motor, bool inverted) {
    if (motor < DRV8833_MOTOR_COUNT) {
        s_motors[motor].inverted = inverted;
        apply_motor_pwm(motor);
    }
}

void bsp_drv8833_SetDefaultStopMode(drv8833_stop_mode_t stop_mode) {
    s_stop_mode = stop_mode;
    if (s_motors[DRV8833_MOTOR_LEFT].speed_pct == 0) {
        apply_motor_pwm(DRV8833_MOTOR_LEFT);
    }
    if (s_motors[DRV8833_MOTOR_RIGHT].speed_pct == 0) {
        apply_motor_pwm(DRV8833_MOTOR_RIGHT);
    }
}

void bsp_drv8833_SetDecayMode(drv8833_decay_mode_t decay_mode) {
    s_decay_mode = decay_mode;
    apply_motor_pwm(DRV8833_MOTOR_LEFT);
    apply_motor_pwm(DRV8833_MOTOR_RIGHT);
}

void bsp_drv8833_SetSpeed(drv8833_motor_id_t motor, int16_t speed_pct) {
    if (motor >= DRV8833_MOTOR_COUNT) {
        return;
    }

    /* Auto-réarmement du driver si nFAULT est au repos (HIGH) */
    if (s_fault && (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_SET)) {
        s_fault = false;
        HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_SET);
        s_enabled = true;
    }

    /* Saturation de la consigne [-100, +100] */
    if (speed_pct > 100) {
        speed_pct = 100;
    } else if (speed_pct < -100) {
        speed_pct = -100;
    }

    s_motors[motor].speed_pct = speed_pct;
    apply_motor_pwm(motor);
}

void bsp_drv8833_SetSpeeds(int16_t speed_left_pct, int16_t speed_right_pct) {
    bsp_drv8833_SetSpeed(DRV8833_MOTOR_LEFT, speed_left_pct);
    bsp_drv8833_SetSpeed(DRV8833_MOTOR_RIGHT, speed_right_pct);
}

void bsp_drv8833_Stop(drv8833_motor_id_t motor, drv8833_stop_mode_t stop_mode) {
    if (motor >= DRV8833_MOTOR_COUNT) {
        return;
    }

    s_motors[motor].speed_pct = 0;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    motor_hw_t *hw = &s_motors[motor];

    if (stop_mode == DRV8833_STOP_BRAKE) {
        /* Freinage actif : les deux entrées à 100% (court-circuit d'induit à GND) */
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, arr + 1);
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, arr + 1);
    } else {
        /* Roue libre : les deux entrées à 0 (Hi-Z) */
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, 0);
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, 0);
    }
}

void bsp_drv8833_StopAll(drv8833_stop_mode_t stop_mode) {
    bsp_drv8833_Stop(DRV8833_MOTOR_LEFT, stop_mode);
    bsp_drv8833_Stop(DRV8833_MOTOR_RIGHT, stop_mode);
}

bool bsp_drv8833_IsBraked(void) {
    return (s_motors[DRV8833_MOTOR_LEFT].speed_pct == 0 &&
            s_motors[DRV8833_MOTOR_RIGHT].speed_pct == 0 &&
            s_stop_mode == DRV8833_STOP_BRAKE);
}

void bsp_drv8833_GetStatus(drv8833_status_t *status) {
    if (status == NULL) {
        return;
    }
    status->enabled         = s_enabled;
    status->fault           = s_fault;
    status->speed_left_pct  = s_motors[DRV8833_MOTOR_LEFT].speed_pct;
    status->speed_right_pct = s_motors[DRV8833_MOTOR_RIGHT].speed_pct;
    status->stop_mode       = s_stop_mode;
    status->decay_mode      = s_decay_mode;
}

void bsp_drv8833_PrintStatus(void) {
    drv8833_status_t st;
    bsp_drv8833_GetStatus(&st);
    printf("[DRV8833] Alimentation : %s | Defaut : %s | Mode : %s | Arret : %s\r\n",
           st.enabled ? "ACTIF (nSLEEP=1)" : "VEILLE (nSLEEP=0)",
           st.fault ? "OUI (ALARME OCP/TSD/UVLO !)" : "NON (Normal)",
           st.decay_mode == DRV8833_DECAY_SLOW ? "Slow Decay (Drive-Brake)" : "Fast Decay (Drive-Coast)",
           st.stop_mode == DRV8833_STOP_BRAKE ? "Brake (Court-circuit)" : "Coast (Roue libre)");
    printf("[DRV8833] Vitesse Roue GAUCHE : %d %% | Roue DROITE : %d %%\r\n",
           st.speed_left_pct, st.speed_right_pct);
}

void bsp_drv8833_GetDiagnostics(char *buf, size_t max_len) {
    if (buf == NULL || max_len == 0) return;

    bool pin_fault = (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET);
    bool pin_sleep = (HAL_GPIO_ReadPin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) == GPIO_PIN_SET);
    bool moe = (htim1.Instance != NULL && (htim1.Instance->BDTR & TIM_BDTR_MOE) != 0);
    bool cen = (htim1.Instance != NULL && (htim1.Instance->CR1 & TIM_CR1_CEN) != 0);
    uint32_t c1 = (htim1.Instance != NULL) ? htim1.Instance->CCR1 : 0;
    uint32_t c2 = (htim1.Instance != NULL) ? htim1.Instance->CCR2 : 0;
    uint32_t c3 = (htim1.Instance != NULL) ? htim1.Instance->CCR3 : 0;
    uint32_t c4 = (htim1.Instance != NULL) ? htim1.Instance->CCR4 : 0;

    snprintf(buf, max_len,
             "[DRV] FAULT_PIN:%u(1=ERR) SLEEP:%u EN:%u FAULT_FLAG:%u MOE:%u CEN:%u CCR:[%lu,%lu,%lu,%lu]\r\n",
             pin_fault ? 1U : 0U,
             pin_sleep ? 1U : 0U,
             s_enabled ? 1U : 0U,
             s_fault ? 1U : 0U,
             moe ? 1U : 0U,
             cen ? 1U : 0U,
             (unsigned long)c1, (unsigned long)c2, (unsigned long)c3, (unsigned long)c4);
}

void bsp_drv8833_OnInterrupt(void) {
    /* Filtrage glitch : si moteurs à l'arrêt, laisser Process() débouncer (évite faux positifs USB/UVLO) */
    bool motors_idle = (s_motors[DRV8833_MOTOR_LEFT].speed_pct == 0 &&
                        s_motors[DRV8833_MOTOR_RIGHT].speed_pct == 0);
    if (!motors_idle && HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET) {
        s_fault = true;
        /* Couper immédiatement nSLEEP pour stopper l'auto-retry 1.35 ms du DRV8833 */
        HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_RESET);
        s_enabled = false;
    }
}

void bsp_drv8833_Process(void) {
    /* 1. Surveillance continue de la broche nFAULT (active basse) */
    bool pin_fault = (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET);
    bool motors_idle = (s_motors[DRV8833_MOTOR_LEFT].speed_pct == 0 &&
                        s_motors[DRV8833_MOTOR_RIGHT].speed_pct == 0);

    if (pin_fault) {
        if (!s_fault_pin_active) {
            s_fault_pin_active = true;
            s_fault_since_ms   = HAL_GetTick();
        }
        bool debounced = (!motors_idle) || ((HAL_GetTick() - s_fault_since_ms) >= 100U);
        if (!s_fault && debounced) {
            s_fault = true;
            /* Désactiver nSLEEP pour sécuriser l'étage de puissance */
            HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_RESET);
            s_enabled = false;
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
        }
    } else {
        s_fault_pin_active = false;
        /* 2. Auto-réarmement automatique dès que nFAULT est redevenu normal (3.3V) */
        if (s_fault) {
            s_fault = false;
            HAL_GPIO_WritePin(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, GPIO_PIN_SET);
            s_enabled = true;
            apply_motor_pwm(DRV8833_MOTOR_LEFT);
            apply_motor_pwm(DRV8833_MOTOR_RIGHT);
        }
    }
}

/* --- Implémentation des fonctions statiques privées --- */

/**
 * @brief Calcule et applique les registres CCR de TIM1 pour un moteur donné.
 */
static void apply_motor_pwm(drv8833_motor_id_t motor) {
    motor_hw_t *hw = &s_motors[motor];
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);

    /* Si le driver est désactivé ou en faute, sorties forcées à 0 */
    if (!s_enabled || s_fault) {
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, 0);
        __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, 0);
        return;
    }

    int16_t speed = hw->speed_pct;
    if (hw->inverted) {
        speed = -speed;
    }

    /* Arrêt (speed == 0) */
    if (speed == 0) {
        if (s_stop_mode == DRV8833_STOP_BRAKE) {
            /* Freinage actif : sorties court-circuitées à GND (xIN1=1, xIN2=1) */
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, arr + 1);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, arr + 1);
        } else {
            /* Roue libre : sorties Hi-Z (xIN1=0, xIN2=0) */
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, 0);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, 0);
        }
        return;
    }

    /* Marche Avant (speed > 0) */
    if (speed > 0) {
        if (speed > 100) {
            speed = 100;
        }
        uint32_t ccr = ((uint32_t)speed * arr + 50U) / 100U;

        if (s_decay_mode == DRV8833_DECAY_SLOW) {
            /* Slow Decay : Pôle positif à 100%, Pôle négatif modulé avec (ARR - CCR) */
            uint32_t ccr_neg = (arr >= ccr) ? (arr - ccr) : 0;
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, arr + 1);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, ccr_neg);
        } else {
            /* Fast Decay : Pôle positif modulé avec CCR, Pôle négatif à 0 */
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, ccr);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, 0);
        }
    }
    /* Marche Arrière (speed < 0) */
    else {
        int16_t abs_speed = -speed;
        if (abs_speed > 100) {
            abs_speed = 100;
        }
        uint32_t ccr = ((uint32_t)abs_speed * arr + 50U) / 100U;

        if (s_decay_mode == DRV8833_DECAY_SLOW) {
            /* Slow Decay : Pôle négatif à 100%, Pôle positif modulé avec (ARR - CCR) */
            uint32_t ccr_pos = (arr >= ccr) ? (arr - ccr) : 0;
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, ccr_pos);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, arr + 1);
        } else {
            /* Fast Decay : Pôle négatif modulé avec CCR, Pôle positif à 0 */
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_pos, 0);
            __HAL_TIM_SET_COMPARE(&htim1, hw->ch_neg, ccr);
        }
    }
}
