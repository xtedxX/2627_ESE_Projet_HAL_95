/*
 * bsp_encoder.c
 *
 * Driver BSP pour les encodeurs incrémentaux en quadrature (TIM2 32 bits & TIM3 16 bits).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Zéro allocation dynamique (structures statiques)
 * - Zéro attente active (100% non-bloquant)
 * - Encapsulation stricte par 'static'
 */

#include "bsp_encoder.h"
#include "bsp_esp32_bt.h"
#include "main.h"
#include "tim.h"
#include <stdio.h>

#define printf(...) ((void)0)

typedef struct {
    TIM_HandleTypeDef *htim;
    bool               is_32bit;
    bool               inverted;
    uint32_t           prev_raw_cnt;
    int64_t            total_ticks;
    int64_t            window_start_ticks;
    int32_t            last_window_delta;
    int32_t            speed_mm_s;
    int16_t            speed_rpm;
} encoder_hw_t;

static encoder_hw_t s_encoders[ENCODER_COUNT] = {
    [ENCODER_LEFT] = {
        .htim               = &htim2,
        .is_32bit           = true,
        .inverted           = false,
        .prev_raw_cnt       = 0U,
        .total_ticks        = 0,
        .window_start_ticks = 0,
        .last_window_delta  = 0,
        .speed_mm_s         = 0,
        .speed_rpm          = 0
    },
    [ENCODER_RIGHT] = {
        .htim               = &htim3,
        .is_32bit           = false, /* TIM3 est un timer 16 bits (ARR = 65535) */
        .inverted           = true,  /* Montage symétrique roue droite : +ticks en marche avant */
        .prev_raw_cnt       = 0U,
        .total_ticks        = 0,
        .window_start_ticks = 0,
        .last_window_delta  = 0,
        .speed_mm_s         = 0,
        .speed_rpm          = 0
    }
};

static uint32_t s_last_speed_tick = 0U;
static bool     s_initialized     = false;

static void prv_sample_raw_ticks(encoder_hw_t *enc)
{
    uint32_t raw = __HAL_TIM_GET_COUNTER(enc->htim);
    int32_t delta = 0;

    if (enc->is_32bit) {
        delta = (int32_t)(raw - enc->prev_raw_cnt);
    } else {
        uint16_t raw16  = (uint16_t)raw;
        uint16_t prev16 = (uint16_t)enc->prev_raw_cnt;
        delta = (int32_t)((int16_t)(raw16 - prev16));
    }

    enc->prev_raw_cnt = raw;

    if (enc->inverted) {
        delta = -delta;
    }

    enc->total_ticks += (int64_t)delta;
}

bool bsp_encoder_Init(void)
{
    if (htim2.Instance == NULL || htim3.Instance == NULL) {
        return false;
    }

    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK) {
        return false;
    }
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) {
        return false;
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);

    for (uint8_t i = 0U; i < (uint8_t)ENCODER_COUNT; i++) {
        s_encoders[i].prev_raw_cnt       = 0U;
        s_encoders[i].total_ticks        = 0;
        s_encoders[i].window_start_ticks = 0;
        s_encoders[i].last_window_delta  = 0;
        s_encoders[i].speed_mm_s         = 0;
        s_encoders[i].speed_rpm          = 0;
    }

    s_last_speed_tick = HAL_GetTick();
    s_initialized     = true;
    return true;
}

void bsp_encoder_Process(void)
{
    if (!s_initialized) {
        return;
    }

    /* 1. Lecture systématique des compteurs pour éviter tout débordement 16 bits */
    for (uint8_t i = 0U; i < (uint8_t)ENCODER_COUNT; i++) {
        prv_sample_raw_ticks(&s_encoders[i]);
    }

    /* 2. Calcul périodique des vitesses sur fenêtre fixe (50 ms = 20 Hz) */
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms = now - s_last_speed_tick;

    if (dt_ms >= ENCODER_SPEED_WINDOW_MS) {
        s_last_speed_tick = now;

        for (uint8_t i = 0U; i < (uint8_t)ENCODER_COUNT; i++) {
            encoder_hw_t *enc = &s_encoders[i];
            int64_t diff = enc->total_ticks - enc->window_start_ticks;
            enc->window_start_ticks = enc->total_ticks;
            enc->last_window_delta  = (int32_t)diff;

            /* Vitesse en mm/s : diff * 135088 um / (2800 * 50 ms) = diff * 135088 / 140000 */
            enc->speed_mm_s = (int32_t)((diff * 135088LL) / 140000LL);
            /* Vitesse en RPM : (diff * 600) / 1400 = (diff * 3) / 7 */
            enc->speed_rpm  = (int16_t)((diff * 3) / 7);
        }
    }
}

void bsp_encoder_Reset(encoder_id_t enc)
{
    if (enc >= ENCODER_COUNT) {
        return;
    }

    __HAL_TIM_SET_COUNTER(s_encoders[enc].htim, 0U);
    s_encoders[enc].prev_raw_cnt       = 0U;
    s_encoders[enc].total_ticks        = 0;
    s_encoders[enc].window_start_ticks = 0;
    s_encoders[enc].last_window_delta  = 0;
    s_encoders[enc].speed_mm_s         = 0;
    s_encoders[enc].speed_rpm          = 0;
}

void bsp_encoder_ResetAll(void)
{
    bsp_encoder_Reset(ENCODER_LEFT);
    bsp_encoder_Reset(ENCODER_RIGHT);
    s_last_speed_tick = HAL_GetTick();
}

void bsp_encoder_SetInverted(encoder_id_t enc, bool inverted)
{
    if (enc < ENCODER_COUNT) {
        s_encoders[enc].inverted = inverted;
    }
}

int64_t bsp_encoder_GetTicks(encoder_id_t enc)
{
    if (enc >= ENCODER_COUNT) {
        return 0;
    }
    return s_encoders[enc].total_ticks;
}

int32_t bsp_encoder_GetDistanceMm(encoder_id_t enc)
{
    if (enc >= ENCODER_COUNT) {
        return 0;
    }
    /* distance en micromètres divisée par 1000 */
    int64_t dist_um = (s_encoders[enc].total_ticks * (int64_t)ENCODER_WHEEL_CIRC_UM) / (int64_t)ENCODER_TICKS_PER_REV;
    return (int32_t)(dist_um / 1000LL);
}

int32_t bsp_encoder_GetSpeedMmS(encoder_id_t enc)
{
    if (enc >= ENCODER_COUNT) {
        return 0;
    }
    return s_encoders[enc].speed_mm_s;
}

int16_t bsp_encoder_GetSpeedRpm(encoder_id_t enc)
{
    if (enc >= ENCODER_COUNT) {
        return 0;
    }
    return s_encoders[enc].speed_rpm;
}

void bsp_encoder_GetStatus(encoder_status_t *status)
{
    if (status == NULL) {
        return;
    }

    status->left.total_ticks  = s_encoders[ENCODER_LEFT].total_ticks;
    status->left.delta_ticks  = s_encoders[ENCODER_LEFT].last_window_delta;
    status->left.distance_mm  = bsp_encoder_GetDistanceMm(ENCODER_LEFT);
    status->left.speed_mm_s   = s_encoders[ENCODER_LEFT].speed_mm_s;
    status->left.speed_rpm    = s_encoders[ENCODER_LEFT].speed_rpm;

    status->right.total_ticks = s_encoders[ENCODER_RIGHT].total_ticks;
    status->right.delta_ticks = s_encoders[ENCODER_RIGHT].last_window_delta;
    status->right.distance_mm = bsp_encoder_GetDistanceMm(ENCODER_RIGHT);
    status->right.speed_mm_s  = s_encoders[ENCODER_RIGHT].speed_mm_s;
    status->right.speed_rpm   = s_encoders[ENCODER_RIGHT].speed_rpm;

    status->timestamp_ms = HAL_GetTick();
}

void bsp_encoder_PrintStatus(void)
{
    encoder_status_t st;
    bsp_encoder_GetStatus(&st);

    printf("[ENC G | TIM2] ticks=%ld | dist=%ld mm | vit=%ld mm/s (%d RPM)\r\n",
           (long)st.left.total_ticks, (long)st.left.distance_mm, (long)st.left.speed_mm_s, st.left.speed_rpm);
    printf("[ENC D | TIM3] ticks=%ld | dist=%ld mm | vit=%ld mm/s (%d RPM)\r\n",
           (long)st.right.total_ticks, (long)st.right.distance_mm, (long)st.right.speed_mm_s, st.right.speed_rpm);
}

