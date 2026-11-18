#include "bsp_tof.h"
#include "VL53L0X.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

/* Single hardware driver instance */
static vl53l0x_t s_tof_dev;
static bool s_is_initialized = false;

bsp_tof_status_t bsp_tof_Init(void)
{
	/* 1. Pull XSHUT pin LOW to reset the sensor */
	    HAL_GPIO_WritePin(TOF_1_XSHUT_GPIO_Port, TOF_1_XSHUT_Pin, GPIO_PIN_RESET);
	    HAL_Delay(10);

	    /* 2. Pull XSHUT pin HIGH to wake the sensor up */
	        HAL_GPIO_WritePin(TOF_1_XSHUT_GPIO_Port, TOF_1_XSHUT_Pin, GPIO_PIN_SET);
	        HAL_Delay(50);

    /* 3. Initialize using the default I2C address (0x52) */
    if (VL53L0X_Init(&s_tof_dev, &hi2c1))
    {
        VL53L0X_SetMeasurementTimingBudget(&s_tof_dev, 33000);
        VL53L0X_StartContinuous(&s_tof_dev, 0);

        s_is_initialized = true;
        return BSP_TOF_OK;
    }

    s_is_initialized = false;
    return BSP_TOF_ERROR;
}

bsp_tof_status_t bsp_tof_GetDistance(tof_t *p_tof)
{
    if (p_tof == NULL || !s_is_initialized)
    {
        if (p_tof != NULL) p_tof->status = BSP_TOF_ERROR;
        return BSP_TOF_ERROR;
    }

    /* Fetch from the single hardware instance */
    uint16_t dist = VL53L0X_ReadDistanceContinuous(&s_tof_dev, NULL);

    if (VL53L0X_TimeoutOccurred(&s_tof_dev))
    {
        p_tof->status = BSP_TOF_TIMEOUT;
        return BSP_TOF_TIMEOUT;
    }

    p_tof->proximity_val = dist;

    /* Typical VL53L0X out of bounds is 8190 or 65535 */
    if (dist > 2000)
    {
        p_tof->status = BSP_TOF_OUT_OF_RANGE;
        return BSP_TOF_OUT_OF_RANGE;
    }

    p_tof->status = BSP_TOF_OK;
    return BSP_TOF_OK;
}
