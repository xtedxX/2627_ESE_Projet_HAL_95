/*
 * app.h
 *
 * Point d'entrée principal de l'application robotique autonome HAL_95.
 * Architecture événementielle Active Object sous FreeRTOS natif.
 *
 * STRICTEMENT CONFORME AUX RÈGLES ENSEA :
 * - ZÉRO dépendance matérielle (aucun #include stm32*.h)
 * - File d'événements privée (QueueHandle_t)
 * - Exécution non bloquante Run-to-Completion (RTC)
 * - Zéro allocation dynamique
 */

#ifndef APP_H_
#define APP_H_

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- Types d'événements de l'Active Object Applicatif --- */
typedef enum {
    EVT_NONE = 0,
    EVT_START,
    EVT_EMERGENCY_STOP,
    EVT_POWER_OFF_REQUEST,       /* Maintien bouton nQON >= 2.5 secondes avec verrou anti-allumage */

    /* Événements Bouton Utilisateur PA10 */
    EVT_USER_BTN_CLICK,          /* < 800 ms : Rouge en veille / Arrêt d'urgence en mission */
    EVT_USER_BTN_LONG_PRESS_1S,  /* 800 ms - 2.5 s : Vert en veille */
    EVT_USER_BTN_LONG_PRESS_3S,  /* > 2.5 s : Bleu/Combo en veille */

    /* Événements Bluetooth ESP32-C3 */
    EVT_BT_CONNECTED,
    EVT_BT_DISCONNECTED,
    EVT_BT_CMD_START_MISSION,
    EVT_BT_CMD_STOP,
    EVT_BT_CMD_MODE_VISION,
    EVT_BT_CMD_MODE_AUTO,
    EVT_BT_CMD_MODE_MANUAL,
    EVT_BT_CMD_MOTORS,           /* param = vg, param2 = vd */
    EVT_BT_CMD_GRIPPER,          /* param = angle 0..180 */
    EVT_BT_CMD_BUZZER_MELODY,    /* param = buzzer_melody_id_t */
    EVT_BT_CMD_BUZZER_TONE,      /* param = freq_hz, param2 = duration_ms */
    EVT_BT_CMD_BUZZER_STOP,
    EVT_BT_CMD_MANUAL_COLOR,     /* param = (r << 16) | (g << 8) | b, param2 = active (1 ou 0) */
    EVT_BT_CMD_SPECTRO,
    EVT_BT_CMD_CAN_APPROACH,
    EVT_BT_CMD_ENC_RESET,
    EVT_BT_CMD_STREAM_ON,
    EVT_BT_CMD_STREAM_OFF,
    EVT_BT_CMD_SENS_QUERY,
    EVT_BT_CMD_INFO,             /* param = bsp_info_target_t (sous-système interrogé) */
    EVT_BT_CMD_OLED_PAGE,        /* param = oled_page_t */
    EVT_BT_CMD_OLED_EYE,         /* param = 0 (HAL-9000) ou 1 (Yeux animés) */
    EVT_BT_CMD_OLED_POWER,       /* param = 0 (OFF) ou 1 (ON) */
    EVT_BT_CMD_OLED_MSG,         /* Affiche s_oled_custom_msg pendant 4s */
    EVT_BT_CMD_TARGET_MASK,      /* param = masque cible R/G/B (TARGET_MASK_*) */

    /* Événements Capteurs Optiques & Canettes */
    EVT_TOF_OBSTACLE_DETECTED,
    EVT_TOF_CAN_DETECTED_LEFT,
    EVT_TOF_CAN_DETECTED_RIGHT,
    EVT_CAN_DETECTED_IN_GRIPPER,
    EVT_CAN_DEPOSITED,
    EVT_MISSION_COMPLETE,
    EVT_BATTERY_LOW,

    /* Événements Timers Logiciels FreeRTOS */
    EVT_OLED_MENU_TIMEOUT,       /* Retour automatique du GROS MENU vers HAL 95 après 3s */
    EVT_MOTOR_WATCHDOG           /* Timeout 500 ms sans consigne M,vg,vd */
} app_event_type_t;

typedef struct {
    app_event_type_t type;
    uint32_t         param;
    int32_t          param2;
} app_event_t;

/**
 * @brief Initialise les modules métier et instancie les tâches FreeRTOS natives.
 * @return true si l'initialisation a réussi.
 */
bool app_init(void);

/**
 * @brief Poste un événement dans la file de l'Active Object (depuis une tâche).
 *        Timeout strictement à 0 pour éviter tout interblocage (règle RTC ENSEA).
 */
bool app_post_event(const app_event_t *evt);

/**
 * @brief Poste un événement dans la file de l'Active Object (depuis une routine d'interruption ISR).
 */
bool app_post_event_from_isr(const app_event_t *evt, BaseType_t *pxHigherPriorityTaskWoken);

/**
 * @brief Indique si l'anneau NeoPixel est verrouillé par la séquence d'approche / spectrométrie.
 */
bool app_is_neopixel_locked(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H_ */
