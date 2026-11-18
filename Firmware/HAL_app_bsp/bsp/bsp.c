/*
 * bsp.c
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */
#include "bsp.h"
#include "main.h"
#include "usart.h"
#include "bsp_tof.h"

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim8;

// Singleton of context struct
bsp_ctx_t bsp_ctx;

// Instantiate the single ToF sensor struct
static tof_t tof_sensor = { .direction = 0 };

static void bsp_I2C_Scan(void) {
	char msg[80];
	snprintf(msg, sizeof(msg), "\r\n=== I2C1 Bus Scan ===\r\n");
	HAL_UART_Transmit(&hlpuart1, (uint8_t*)msg, strlen(msg), 100);

	uint8_t count = 0;
	for (uint8_t addr = 1; addr < 128; addr++) {
		if (HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 2, 10) == HAL_OK) {
			snprintf(msg, sizeof(msg), "  -> Found I2C device at 0x%02X\r\n", addr);
			HAL_UART_Transmit(&hlpuart1, (uint8_t*)msg, strlen(msg), 100);
			count++;
		}
	}
	snprintf(msg, sizeof(msg), "=== Scan Complete (%u found) ===\r\n\r\n", count);
	HAL_UART_Transmit(&hlpuart1, (uint8_t*)msg, strlen(msg), 100);
}

void bsp_init(void){
	// Initialize hardware settings
	bsp_ctx.myServo.htim = &htim8;
	bsp_ctx.myServo.channel = TIM_CHANNEL_1;

	bsp_ctx.myColor.blue_val = 0;
	bsp_ctx.myColor.red_val = 0;
	bsp_ctx.myColor.green_val = 0;
	bsp_ctx.myColor.clear_val = 0;
	bsp_ctx.bsp_APDS_integrationTimeMs = 27;
	bsp_ctx.bsp_APDS_adcGain = APDS9960_AGAIN_16X;
	bsp_ctx.bsp_tof_distance_mm = 0;

	// Initialize hardware components
	servo_Init(&bsp_ctx.myServo, bsp_ctx.myServo.htim, bsp_ctx.myServo.channel);
	APDS9960_Init(bsp_ctx.bsp_APDS_integrationTimeMs, bsp_ctx.bsp_APDS_adcGain);
	bsp_neopixel_Init();

	// Initialize single ToF sensor FIRST
	bsp_tof_Init();

	// Run bus scan AFTER ToF Init to see all active I2C devices
	bsp_I2C_Scan();
}

void bsp_process(void){
	// Watchdog: If APDS INT pin (PB5) is asserted LOW, ensure flag is set so it clears
	if (HAL_GPIO_ReadPin(COLOR_INT_GPIO_Port, COLOR_INT_Pin) == GPIO_PIN_RESET) {
		bsp_ctx.myColor.colorReady_flag = true;
	}

	bsp_APDS9960_DetectColor(bsp_ctx.myColor);

	// Poll ToF sensor periodically (every 100ms)
	static uint32_t last_tof_tick = 0;
	uint32_t now = bsp_get_tick_ms();
	if (now - last_tof_tick >= 100) {
		last_tof_tick = now;

		// Read single ToF Sensor
		bsp_tof_status_t status = bsp_tof_GetDistance(&tof_sensor);

		char tof_buf[128];

		if (status == BSP_TOF_OK) {
			bsp_ctx.bsp_tof_distance_mm = tof_sensor.proximity_val;

			snprintf(tof_buf, sizeof(tof_buf), "ToF Distance: %u mm\r\n", tof_sensor.proximity_val);
			HAL_UART_Transmit(&hlpuart1, (uint8_t*)tof_buf, strlen(tof_buf), 100);
		} else if (status == BSP_TOF_OUT_OF_RANGE) {
			snprintf(tof_buf, sizeof(tof_buf), "ToF Distance: Out of Range\r\n");
			HAL_UART_Transmit(&hlpuart1, (uint8_t*)tof_buf, strlen(tof_buf), 100);
		} else if (status == BSP_TOF_TIMEOUT) {
			snprintf(tof_buf, sizeof(tof_buf), "ToF Status: TIMEOUT\r\n");
			HAL_UART_Transmit(&hlpuart1, (uint8_t*)tof_buf, strlen(tof_buf), 100);
		} else {
			snprintf(tof_buf, sizeof(tof_buf), "ToF Status: ERROR/NOT_INITIALIZED\r\n");
			HAL_UART_Transmit(&hlpuart1, (uint8_t*)tof_buf, strlen(tof_buf), 100);
		}
	}
}

// Actual direct functions used by the app
uint32_t bsp_get_tick_ms(void) {
	return HAL_GetTick();
}

void bsp_SERVO_SetAngle(uint8_t angle) {
	servo_SetAngle(&bsp_ctx.myServo, angle);
}

void bsp_APDS9960_DetectColor(color_t myColor){

	if(bsp_ctx.myColor.colorReady_flag)
	{
		/* 1. Clear flag IMMEDIATELY so we don't miss new interrupts */
		bsp_ctx.myColor.colorReady_flag = false;

		/* 2. Read Color */
		APDS9960_GetColorData(&bsp_ctx.myColor.red_val, &bsp_ctx.myColor.green_val, &bsp_ctx.myColor.blue_val, &bsp_ctx.myColor.clear_val);
		APDS9960_DetectColor(bsp_ctx.myColor.red_val, bsp_ctx.myColor.green_val, bsp_ctx.myColor.blue_val, &bsp_ctx.bsp_ADPS_detectedColor);

		/* 3. Read Proximity opportunistically */
		APDS9960_ReadProximity(&bsp_ctx.myColor.proximity_val);

		/* 4. Execute Hardware Interrupt Clear (Sends STOP condition) */
		APDS9960_AIClearInterrupt();
	}
}

uint8_t bsp_APDS9960_getDetectColor(void){
	return bsp_ctx.bsp_ADPS_detectedColor;
}

uint16_t bsp_APDS9960_getProximity(void){
	return bsp_ctx.myColor.proximity_val;
}

uint16_t bsp_TOF_getDistance(void){
	return bsp_ctx.bsp_tof_distance_mm;
}

// Callbacks
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == GPIO_PIN_5) {
		bsp_ctx.myColor.colorReady_flag = true;
	}
}
