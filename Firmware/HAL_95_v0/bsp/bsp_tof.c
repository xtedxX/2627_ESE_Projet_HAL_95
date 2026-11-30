/*
 * bsp_tof.c
 *
 * Implémentation du driver double ToF VL53L0X pour HAL_95.
 * Séquencement XSHUT pour changement d'adresse dynamique I2C sans collision.
 */

#include "bsp_tof.h"
#include "bsp_esp32_bt.h"
#include "VL53L0X.h"
#include "main.h"
#include <stdio.h>

#define printf(...) ((void)0)

extern I2C_HandleTypeDef hi2c1;

#define TOF_1_NEW_ADDR_8BIT  0x60 /* Adresse 7-bit 0x30 pour ToF 1 (Droit) */
#define TOF_2_NEW_ADDR_8BIT  0x62 /* Adresse 7-bit 0x31 pour ToF 2 (Gauche) */
#define TOF_3_DEFAULT_ADDR   0x52 /* Adresse 7-bit 0x29 pour ToF 3 (Centre) */

static vl53l0x_t          s_vl53_dev[TOF_COUNT];
static tof_sensor_data_t  s_tof_data[TOF_COUNT] = {0};
static bool               s_tof_ready[TOF_COUNT] = {false, false, false};
static volatile uint32_t  s_tof_sample_seq[TOF_COUNT] = {0U, 0U, 0U};

bool bsp_tof_Init(void) {
    /* 1. Mettre les 3 ToF en RESET matériel simultané (XSHUT = 0) */
    HAL_GPIO_WritePin(TOF_1_XSHUT_GPIO_Port, TOF_1_XSHUT_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TOF_2_XSHUT_GPIO_Port, TOF_2_XSHUT_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TOF_3_XSHUT_GPIO_Port, TOF_3_XSHUT_Pin, GPIO_PIN_RESET);
    HAL_Delay(15);

    /* 2. Réveiller uniquement ToF 1 (Droit) sur PC12 */
    HAL_GPIO_WritePin(TOF_1_XSHUT_GPIO_Port, TOF_1_XSHUT_Pin, GPIO_PIN_SET);
    HAL_Delay(15);

    /* Initialisation de ToF 1 à l'adresse par défaut 0x52 */
    if (VL53L0X_Init(&s_vl53_dev[TOF_RIGHT], &hi2c1)) {
        /* Reprogrammer immédiatement son adresse à 0x60 pour libérer 0x52 */
        VL53L0X_SetAddress(&s_vl53_dev[TOF_RIGHT], TOF_1_NEW_ADDR_8BIT);
        VL53L0X_SetTimeout(&s_vl53_dev[TOF_RIGHT], 45);
        VL53L0X_SetMeasurementTimingBudget(&s_vl53_dev[TOF_RIGHT], 20000);
        VL53L0X_StartContinuous(&s_vl53_dev[TOF_RIGHT], 0);
        s_tof_ready[TOF_RIGHT] = true;
    } else {
        s_tof_ready[TOF_RIGHT] = false;
    }

    /* 3. Réveiller ToF 2 (Gauche) sur PB3 */
    HAL_GPIO_WritePin(TOF_2_XSHUT_GPIO_Port, TOF_2_XSHUT_Pin, GPIO_PIN_SET);
    HAL_Delay(15);

    /* Initialisation de ToF 2 à 0x52 puis reprogrammation à 0x62 */
    if (VL53L0X_Init(&s_vl53_dev[TOF_LEFT], &hi2c1)) {
        VL53L0X_SetAddress(&s_vl53_dev[TOF_LEFT], TOF_2_NEW_ADDR_8BIT);
        VL53L0X_SetTimeout(&s_vl53_dev[TOF_LEFT], 45);
        VL53L0X_SetMeasurementTimingBudget(&s_vl53_dev[TOF_LEFT], 20000);
        VL53L0X_StartContinuous(&s_vl53_dev[TOF_LEFT], 0);
        s_tof_ready[TOF_LEFT] = true;
    } else {
        s_tof_ready[TOF_LEFT] = false;
    }

    /* 4. Réveiller ToF 3 (Centre) sur PA7 : conserve l'adresse par défaut 0x52 */
    HAL_GPIO_WritePin(TOF_3_XSHUT_GPIO_Port, TOF_3_XSHUT_Pin, GPIO_PIN_SET);
    HAL_Delay(15);

    if (VL53L0X_Init(&s_vl53_dev[TOF_CENTER], &hi2c1)) {
        VL53L0X_SetTimeout(&s_vl53_dev[TOF_CENTER], 45);
        VL53L0X_SetMeasurementTimingBudget(&s_vl53_dev[TOF_CENTER], 20000);
        VL53L0X_StartContinuous(&s_vl53_dev[TOF_CENTER], 0);
        s_tof_ready[TOF_CENTER] = true;
    } else {
        s_tof_ready[TOF_CENTER] = false;
    }

    return (s_tof_ready[TOF_RIGHT] || s_tof_ready[TOF_LEFT] || s_tof_ready[TOF_CENTER]);
}

bool bsp_tof_IsReady(tof_id_t id) {
    if (id < TOF_COUNT) {
        return s_tof_ready[id];
    }
    return false;
}

void bsp_tof_Process(void) {
    /* Si aucun ToF n'a repondu a l'init, abandonner pour ne pas bloquer les taches */
    if (!s_tof_ready[TOF_RIGHT] && !s_tof_ready[TOF_LEFT] && !s_tof_ready[TOF_CENTER]) {
        return;
    }

    for (uint8_t i = 0; i < TOF_COUNT; i++) {
        if (!s_tof_ready[i]) {
            s_tof_data[i].status = BSP_TOF_ERROR;
            s_tof_data[i].valid  = false;
            continue;
        }

        uint16_t dist = 0;
        if (!VL53L0X_ReadDistanceIfReady(&s_vl53_dev[i], &dist)) {
            /* Mesure pas encore prête : ne pas bloquer le bus I2C ni FreeRTOS */
            continue;
        }

        if (dist >= 8190U || dist > 2000U) {
            s_tof_data[i].distance_mm = dist;
            s_tof_data[i].status      = BSP_TOF_OUT_OF_RANGE;
            s_tof_data[i].valid       = false;
        } else {
            s_tof_data[i].distance_mm = dist;
            s_tof_data[i].status      = BSP_TOF_OK;
            s_tof_data[i].valid       = true;
        }
        s_tof_sample_seq[i]++;
    }
}

uint32_t bsp_tof_GetSampleSeq(tof_id_t id) {
    if (id < TOF_COUNT) {
        return s_tof_sample_seq[id];
    }
    return 0U;
}

uint16_t bsp_tof_GetDistance(tof_id_t id) {
    if (id < TOF_COUNT && s_tof_data[id].valid) {
        return s_tof_data[id].distance_mm;
    }
    return 0xFFFFU;
}

uint16_t bsp_tof_GetDistanceRight(void) {
    return bsp_tof_GetDistance(TOF_RIGHT);
}

uint16_t bsp_tof_GetDistanceLeft(void) {
    return bsp_tof_GetDistance(TOF_LEFT);
}

uint16_t bsp_tof_GetDistanceCenter(void) {
    return bsp_tof_GetDistance(TOF_CENTER);
}

void bsp_tof_GetData(tof_id_t id, tof_sensor_data_t *data) {
    if (id < TOF_COUNT && data != NULL) {
        *data = s_tof_data[id];
    }
}

void bsp_tof_PrintStatus(void) {
    printf("[TOF] Droit: ");
    if (s_tof_ready[TOF_RIGHT] && s_tof_data[TOF_RIGHT].valid) {
        printf("%4u mm", s_tof_data[TOF_RIGHT].distance_mm);
    } else if (s_tof_data[TOF_RIGHT].status == BSP_TOF_OUT_OF_RANGE) {
        printf("HorsPortee");
    } else {
        printf("NonDetecte");
    }

    printf(" | Gauche: ");
    if (s_tof_ready[TOF_LEFT] && s_tof_data[TOF_LEFT].valid) {
        printf("%4u mm\r\n", s_tof_data[TOF_LEFT].distance_mm);
    } else if (s_tof_data[TOF_LEFT].status == BSP_TOF_OUT_OF_RANGE) {
        printf("HorsPortee\r\n");
    } else {
        printf("NonDetecte\r\n");
    }
}
