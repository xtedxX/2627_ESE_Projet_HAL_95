/**
 * @file    bsp_buzzer.h
 * @brief   Driver BSP pour Buzzer Piezo 3 pins (Signal PWM sur PB15 / TIM15_CH2)
 * @target  STM32G431RBT6 (Projet Robot HAL_95)
 *
 * Câblage Buzzer 3 pins :
 *   - VCC    ---> 3.3V ou 5V
 *   - GND    ---> GND
 *   - I/O    ---> PB15 (TIM15_CH2 PWM)
 *
 * Directives architecturales :
 *   - Zéro allocation dynamique.
 *   - API non-bloquante avec gestion de durée via bsp_buzzer_Process().
 *   - Commutateur matériel FEATURE_BUZZER_INSTALLED (1 = actif).
 */

#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* =========================================================================
 * CONFIGURATION DU COMPOSANT
 * ========================================================================= */
/**
 * @brief 1 = Buzzer physiquement soudé et actif, 0 = Code prêt mais PWM désactivé
 */
#define FEATURE_BUZZER_INSTALLED   1

/* Fréquences musicales standard (en Hz) pour jingles, thèmes et alertes */
#define BUZZER_NOTE_G3    196U   /*!< Sol3 */
#define BUZZER_NOTE_A3    220U   /*!< La3 */
#define BUZZER_NOTE_B3    247U   /*!< Si3 */
#define BUZZER_NOTE_C4    262U   /*!< Do4 */
#define BUZZER_NOTE_CS4   277U   /*!< Do#4 */
#define BUZZER_NOTE_D4    294U   /*!< Ré4 */
#define BUZZER_NOTE_DS4   311U   /*!< Mi bémol 4 */
#define BUZZER_NOTE_E4    330U   /*!< Mi4 */
#define BUZZER_NOTE_F4    349U   /*!< Fa4 */
#define BUZZER_NOTE_FS4   370U   /*!< Fa#4 */
#define BUZZER_NOTE_G4    392U   /*!< Sol4 */
#define BUZZER_NOTE_GS4   415U   /*!< Sol#4 */
#define BUZZER_NOTE_A4    440U   /*!< La4 */
#define BUZZER_NOTE_AS4   466U   /*!< Si bémol 4 */
#define BUZZER_NOTE_B4    494U   /*!< Si4 */
#define BUZZER_NOTE_C5    523U   /*!< Do5 (Do aigu) */
#define BUZZER_NOTE_CS5   554U   /*!< Do#5 */
#define BUZZER_NOTE_D5    587U   /*!< Ré5 */
#define BUZZER_NOTE_DS5   622U   /*!< Mi bémol 5 */
#define BUZZER_NOTE_E5    659U   /*!< Mi5 (Mi aigu) */
#define BUZZER_NOTE_F5    698U   /*!< Fa5 */
#define BUZZER_NOTE_FS5   740U   /*!< Fa#5 */
#define BUZZER_NOTE_G5    784U   /*!< Sol5 (Sol aigu) */
#define BUZZER_NOTE_A5    880U   /*!< La5 */
#define BUZZER_NOTE_B5    988U   /*!< Si5 */
#define BUZZER_NOTE_C6    1047U  /*!< Do6 (Do suraigu) */

/* =========================================================================
 * API PUBLIQUE BSP BUZZER
 * ========================================================================= */

/**
 * @brief  Initialise le timer PWM TIM15 pour le buzzer sur PB15.
 */
void bsp_buzzer_Init(void);

/**
 * @brief  Tâche coopérative non-bloquante à appeler dans la boucle ou tâche BSP
 *         pour couper automatiquement le son après expiration de sa durée.
 */
void bsp_buzzer_Process(void);

/**
 * @brief  Émet un son continu à une fréquence donnée.
 * @param  frequency_hz : Fréquence du son en Hertz (typiquement 200 à 5000 Hz, 0 = arrêt).
 */
void bsp_buzzer_PlayTone(uint16_t frequency_hz);

/**
 * @brief  Joue un bip sonore minuté de manière non-bloquante.
 * @param  frequency_hz : Fréquence en Hz.
 * @param  duration_ms  : Durée du bip en millisecondes.
 */
void bsp_buzzer_Beep(uint16_t frequency_hz, uint32_t duration_ms);

/**
 * @brief  Coupe immédiatement toute émission sonore.
 */
void bsp_buzzer_Stop(void);

/**
 * @brief  Bip d'avertissement de recul (marche arrière du robot, 800 Hz / 70 ms).
 */
void bsp_buzzer_PlayReverseBeep(void);

/**
 * @brief  Carillon joyeux confirmant la détection d'une bonne canette cible (Mi5 -> Sol5).
 */
void bsp_buzzer_PlayTargetDetected(void);

/**
 * @brief  Alerte sonore de canette interdite / piège (son grave dissonant).
 */
void bsp_buzzer_PlayErrorAlert(void);

/**
 * @brief  Joue le jingle de victoire (Mission Finished / Sing state dans la FSM).
 */
void bsp_buzzer_PlayVictoryJingle(void);

/**
 * @brief  Joue la célèbre Marche Impériale (Star Wars).
 */
void bsp_buzzer_PlayImperialMarch(void);

/**
 * @brief  Joue la chanson mythique de HAL 9000 : Daisy Bell.
 */
void bsp_buzzer_PlayDaisyBell(void);

/**
 * @brief  Joue le début de "We Wish You a Merry Christmas".
 */
void bsp_buzzer_PlayMerryChristmas(void);

/**
 * @brief  Indique si le buzzer est en train de jouer un son ou une mélodie.
 * @return true si actif, false sinon.
 */
bool bsp_buzzer_IsPlaying(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUZZER_H */
