#ifndef HAL_APP_BSP_BSP_BSP_H_
#define HAL_APP_BSP_BSP_BSP_H_

#include "bsp_servo.h"
#include "bsp_neopixel.h"
#include "bsp_apds9960_color.h"
#include "bsp_tof.h"
#include <stdint.h>

typedef struct bsp_ctx_struct {
	volatile uint8_t bsp_Servo_angle;
	Servo_t myServo;

	// apds9960 Color Sensor
	volatile uint16_t bsp_APDS_integrationTimeMs;
	volatile uint8_t bsp_ADPS_detectedColor;
	apds9960AGain_t bsp_APDS_adcGain;
	color_t myColor;

	// ToF sensor
	uint16_t bsp_tof_distance_mm;

} bsp_ctx_t;

// Direct function prototypes
void bsp_init(void);
void bsp_process(void);
uint32_t bsp_get_tick_ms(void);

void bsp_SERVO_SetAngle(uint8_t bsp_Servo_angle);

void bsp_APDS9960_DetectColor(color_t myColor);
uint8_t bsp_APDS9960_getDetectColor(void);
uint16_t bsp_APDS9960_getProximity(void);
uint16_t bsp_TOF_getDistance(void);

// void bsp_APDS9960_DetectProximity(color_t myColor);

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);


#endif /* HAL_APP_BSP_BSP_BSP_H_ */
