/*
 * ws2812.c
 */

#include "ws2812.h"

// Link to the TIM4 handle defined in main.c
extern TIM_HandleTypeDef htim4;
#define WS2812_TIMER_CHANNEL      TIM_CHANNEL_1

// --- Timings for STM32G4 at 170 MHz (ARR = 212) ---
// Logic '0' : ~32% of the period -> 0.32 * 212 = 68
// Logic '1' : ~64% of the period -> 0.64 * 212 = 136
#define WS2812_DUTY_LOW           68
#define WS2812_DUTY_HIGH          136

#define WS2812_COLOR_NUMBER       3
#define WS2812_BITS_PER_COLOR     8

#define WS2812_BUF_LEN  (WS2812_NUM_LEDS * WS2812_COLOR_NUMBER * WS2812_BITS_PER_COLOR + 1)

// DMA Buffer as uint16_t aligns perfectly with the Timer's CCR register
static uint16_t ws2812_buf[WS2812_BUF_LEN];
static uint8_t  ws2812_busy = 0;

void WS2812_Init(void)
{
	// Initialize the buffer to 0 (LEDs off)
	for (int i = 0; i < WS2812_BUF_LEN; i++) {
		ws2812_buf[i] = 0;
	}
}

void WS2812_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
	// Green
	for (int i = 0 ; i < WS2812_BITS_PER_COLOR ; i++) {
		ws2812_buf[i] = ((g >> (7-i)) & 0x01) ? WS2812_DUTY_HIGH : WS2812_DUTY_LOW;
	}
	// Red
	for (int i = 0 ; i < WS2812_BITS_PER_COLOR ; i++) {
		ws2812_buf[WS2812_BITS_PER_COLOR + i] = ((r >> (7-i)) & 0x01) ? WS2812_DUTY_HIGH : WS2812_DUTY_LOW;
	}
	// Blue
	for (int i = 0 ; i < WS2812_BITS_PER_COLOR ; i++) {
		ws2812_buf[2*WS2812_BITS_PER_COLOR + i] = ((b >> (7-i)) & 0x01) ? WS2812_DUTY_HIGH : WS2812_DUTY_LOW;
	}

	ws2812_buf[WS2812_BUF_LEN - 1] = 0;
}

void WS2812_Refresh(void)
{
	if (ws2812_busy) return;

	ws2812_busy = 1;

	if (HAL_TIM_PWM_Start_DMA(&htim4, WS2812_TIMER_CHANNEL, (uint32_t *)ws2812_buf, WS2812_BUF_LEN) != HAL_OK) {
		ws2812_busy = 0;
	}
}

// Callback called automatically when DMA finishes sending the buffer
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM4)
	{
		HAL_TIM_PWM_Stop_DMA(&htim4, WS2812_TIMER_CHANNEL);
		ws2812_busy = 0;
	}
}
