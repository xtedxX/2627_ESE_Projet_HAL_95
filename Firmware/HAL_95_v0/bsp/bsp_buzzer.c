/**
 * @file    bsp_buzzer.c
 * @brief   Implémentation du driver BSP Buzzer (Signal PWM sur PB15 /
 * TIM15_CH2)
 * @target  STM32G431RBT6 (Projet Robot HAL_95)
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 *   - Zéro allocation dynamique.
 *   - Encapsulation statique stricte.
 *   - Exécution non-bloquante (zéro boucle d'attente active).
 *   - Gestion MOE (Main Output Enable) pour le timer TIM15.
 */

#include "bsp_buzzer.h"
#include "main.h"

/* Timer matériel configuré par CubeMX pour le buzzer sur PB15 */
extern TIM_HandleTypeDef htim15;

/* Fréquence de l'horloge interne fournie au Timer (170 MHz en Scale 1 Boost) */
#define TIM15_INPUT_CLOCK_HZ 170000000UL
/* Horloge intermédiaire de comptage visée : 1 MHz (1 tick = 1 µs) */
#define TIM15_PRESCALER_VALUE 169U

/* État interne du buzzer (statique, encapsulé) */
static volatile bool s_is_playing = false;
static volatile uint32_t s_stop_tick = 0U;

/* Gestion des mélodies séquentielles non-bloquantes */
typedef struct {
  uint16_t freq_hz;
  uint16_t duration_ms;
} buzzer_note_t;

/* 1. Jingle Victoire (Célébration fin de mission) */
static const buzzer_note_t s_victory_melody[] = {{BUZZER_NOTE_C5, 120},
                                                 {BUZZER_NOTE_E5, 120},
                                                 {BUZZER_NOTE_G5, 120},
                                                 {BUZZER_NOTE_C6, 350},
                                                 {0, 0}};

/* 2. Bip Canette Cible Validée (Carillon joyeux montant Mi5 -> Sol5) */
static const buzzer_note_t s_target_melody[] = {
    {BUZZER_NOTE_E5, 90}, {0, 20}, {BUZZER_NOTE_G5, 160}, {0, 0}};

/* 3. Alerte Canette Interdite / Piège (Dissonance grave saccadée Ré4 -> Do#4)
 */
static const buzzer_note_t s_error_melody[] = {
    {BUZZER_NOTE_D4, 160}, {0, 40}, {BUZZER_NOTE_CS4, 250}, {0, 0}};

/* 4. Marche Impériale (Star Wars) */
static const buzzer_note_t s_imperial_march[] = {
    {BUZZER_NOTE_G4, 350},  {0, 30}, {BUZZER_NOTE_G4, 350},  {0, 30},
    {BUZZER_NOTE_G4, 350},  {0, 30}, {BUZZER_NOTE_DS4, 250}, {0, 10},
    {BUZZER_NOTE_AS4, 120}, {0, 10}, {BUZZER_NOTE_G4, 350},  {0, 30},
    {BUZZER_NOTE_DS4, 250}, {0, 10}, {BUZZER_NOTE_AS4, 120}, {0, 10},
    {BUZZER_NOTE_G4, 550},  {0, 60}, {BUZZER_NOTE_D5, 350},  {0, 30},
    {BUZZER_NOTE_D5, 350},  {0, 30}, {BUZZER_NOTE_D5, 350},  {0, 30},
    {BUZZER_NOTE_DS5, 250}, {0, 10}, {BUZZER_NOTE_AS4, 120}, {0, 10},
    {BUZZER_NOTE_FS4, 350}, {0, 30}, {BUZZER_NOTE_DS4, 250}, {0, 10},
    {BUZZER_NOTE_AS4, 120}, {0, 10}, {BUZZER_NOTE_G4, 600},  {0, 0}};

/* 5. Daisy Bell (La chanson culte de HAL 9000) */
static const buzzer_note_t s_daisy_bell[] = {
    {BUZZER_NOTE_E4, 350}, {0, 30}, {BUZZER_NOTE_C4, 350}, {0, 30},
    {BUZZER_NOTE_G3, 350}, {0, 40}, {BUZZER_NOTE_C4, 350}, {0, 30},
    {BUZZER_NOTE_D4, 250}, {0, 20}, {BUZZER_NOTE_E4, 250}, {0, 20},
    {BUZZER_NOTE_F4, 250}, {0, 20}, {BUZZER_NOTE_D4, 450}, {0, 50},
    {BUZZER_NOTE_E4, 300}, {0, 30}, {BUZZER_NOTE_G4, 300}, {0, 30},
    {BUZZER_NOTE_D4, 450}, {0, 0}};

/* 6. We Wish You a Merry Christmas (Début) */
static const buzzer_note_t s_merry_christmas[] = {
    {BUZZER_NOTE_G4, 260}, {0, 20}, {BUZZER_NOTE_C5, 260}, {0, 20},
    {BUZZER_NOTE_C5, 130}, {0, 15}, {BUZZER_NOTE_D5, 130}, {0, 15},
    {BUZZER_NOTE_C5, 130}, {0, 15}, {BUZZER_NOTE_B4, 130}, {0, 15},
    {BUZZER_NOTE_A4, 260}, {0, 20}, {BUZZER_NOTE_A4, 260}, {0, 20},
    {BUZZER_NOTE_A4, 260}, {0, 20}, {BUZZER_NOTE_D5, 260}, {0, 20},
    {BUZZER_NOTE_D5, 130}, {0, 15}, {BUZZER_NOTE_E5, 130}, {0, 15},
    {BUZZER_NOTE_D5, 130}, {0, 15}, {BUZZER_NOTE_C5, 130}, {0, 15},
    {BUZZER_NOTE_B4, 260}, {0, 20}, {BUZZER_NOTE_G4, 260}, {0, 20},
    {BUZZER_NOTE_G4, 260}, {0, 20}, {BUZZER_NOTE_E5, 260}, {0, 20},
    {BUZZER_NOTE_E5, 130}, {0, 15}, {BUZZER_NOTE_F5, 130}, {0, 15},
    {BUZZER_NOTE_E5, 130}, {0, 15}, {BUZZER_NOTE_D5, 130}, {0, 15},
    {BUZZER_NOTE_C5, 260}, {0, 20}, {BUZZER_NOTE_A4, 260}, {0, 20},
    {BUZZER_NOTE_G4, 130}, {0, 15}, {BUZZER_NOTE_G4, 130}, {0, 15},
    {BUZZER_NOTE_A4, 260}, {0, 20}, {BUZZER_NOTE_D5, 260}, {0, 20},
    {BUZZER_NOTE_B4, 260}, {0, 20}, {BUZZER_NOTE_C5, 520}, {0, 0}};

static const buzzer_note_t *s_current_melody = NULL;
static uint8_t s_melody_step = 0U;
static uint32_t s_step_end_tick = 0U;

void bsp_buzzer_Init(void) {
  s_is_playing = false;
  s_stop_tick = 0U;
  s_current_melody = NULL;
  s_melody_step = 0U;

#if FEATURE_BUZZER_INSTALLED
  /* Configuration du prescaler pour avoir une base de temps à 1 MHz (1 µs) */
  __HAL_TIM_SET_PRESCALER(&htim15, TIM15_PRESCALER_VALUE);
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, 0U);
  __HAL_TIM_MOE_ENABLE(&htim15);
  HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
#endif
}

void bsp_buzzer_PlayTone(uint16_t frequency_hz) {
  if (frequency_hz == 0U) {
    bsp_buzzer_Stop();
    return;
  }

  s_is_playing = true;

#if FEATURE_BUZZER_INSTALLED
  /* Calcul de la période ARR pour une fréquence donnée (base de comptage 1 MHz)
   */
  uint32_t arr = (1000000UL / frequency_hz) - 1UL;
  if (arr > 65535UL)
    arr = 65535UL;

  /* Rapport cyclique à 50% pour un volume acoustique optimal */
  uint32_t pulse = (arr + 1UL) / 2UL;

  __HAL_TIM_SET_AUTORELOAD(&htim15, arr);
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, pulse);
  __HAL_TIM_SET_COUNTER(&htim15, 0U);
  __HAL_TIM_MOE_ENABLE(&htim15);
  HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
#endif
}

void bsp_buzzer_Beep(uint16_t frequency_hz, uint32_t duration_ms) {
  s_current_melody = NULL; /* Annule toute mélodie en cours */
  bsp_buzzer_PlayTone(frequency_hz);
  s_stop_tick = HAL_GetTick() + duration_ms;
}

void bsp_buzzer_Stop(void) {
  s_is_playing = false;
  s_stop_tick = 0U;
  s_current_melody = NULL;
  s_melody_step = 0U;
  s_step_end_tick = 0U;

#if FEATURE_BUZZER_INSTALLED
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, 0U);
  HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_2);
  __HAL_TIM_MOE_DISABLE(&htim15);
#endif
}

void bsp_buzzer_PlayReverseBeep(void) {
  /* Bip camion d'avertissement de recul (880 Hz / 350 ms) */
  bsp_buzzer_Beep(BUZZER_NOTE_A5, 500U);
}

void bsp_buzzer_PlayTargetDetected(void) {
  s_current_melody = s_target_melody;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

void bsp_buzzer_PlayErrorAlert(void) {
  s_current_melody = s_error_melody;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

void bsp_buzzer_PlayVictoryJingle(void) {
  s_current_melody = s_victory_melody;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

void bsp_buzzer_PlayImperialMarch(void) {
  s_current_melody = s_imperial_march;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

void bsp_buzzer_PlayDaisyBell(void) {
  s_current_melody = s_daisy_bell;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

void bsp_buzzer_PlayMerryChristmas(void) {
  s_current_melody = s_merry_christmas;
  s_melody_step = 0U;
  s_step_end_tick = 0U;
}

bool bsp_buzzer_IsPlaying(void) {
  return s_is_playing || (s_current_melody != NULL);
}

void bsp_buzzer_Process(void) {
  uint32_t now = HAL_GetTick();

  /* 1. Gestion du bip simple minuté */
  if (s_current_melody == NULL) {
    if (s_is_playing && s_stop_tick != 0U &&
        (int32_t)(now - s_stop_tick) >= 0) {
      bsp_buzzer_Stop();
    }
    return;
  }

  /* 2. Gestion de la mélodie séquentielle (Machine à états non-bloquante) */
  if (s_step_end_tick == 0U || (int32_t)(now - s_step_end_tick) >= 0) {
    const buzzer_note_t *note = &s_current_melody[s_melody_step];

    /* Fin de la partition */
    if (note->duration_ms == 0U && note->freq_hz == 0U) {
      bsp_buzzer_Stop();
      return;
    }

    if (note->freq_hz > 0U) {
      bsp_buzzer_PlayTone(note->freq_hz);
    } else {
      /* Silence entre deux notes */
#if FEATURE_BUZZER_INSTALLED
      __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, 0U);
      __HAL_TIM_MOE_DISABLE(&htim15);
#endif
    }

    s_step_end_tick = now + note->duration_ms;
    s_melody_step++;
  }
}
