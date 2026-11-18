/*
 * bsp.c
 *
 *  Created on: 7 oct. 2026
 *      Author: yaya
 */
#include "main.h"
#include "bsp_neopixel.h"

#include "string.h"


extern TIM_HandleTypeDef htim4;


#define NEOPIXEL_RESET_SLOTS 50
#define NEOPIXEL_BUFFER_SIZE   ((NEOPIXEL_NUM_LEDS * 24) + NEOPIXEL_RESET_SLOTS)


/* --- Timings PWM pour horloge Timer à 170 MHz (ARR = 212) --- */
#define NEOPIXEL_PWM_HI        136
#define NEOPIXEL_PWM_LO        68

/* --- Variables privées du module --- */
static TIM_HandleTypeDef *neopixel_htim = NULL;
static uint32_t neopixel_channel = TIM_CHANNEL_1;

static uint8_t LED_Data[NEOPIXEL_NUM_LEDS][3];
static uint16_t pwmData[NEOPIXEL_BUFFER_SIZE];
static volatile bool s_is_busy = false;



void bsp_neopixel_Init(void)
{
	neopixel_htim = &htim4;
	neopixel_channel = TIM_CHANNEL_1;

	bsp_neopixel_Clear();
	bsp_neopixel_Send();
}


void bsp_neopixel_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue)
{
	if (led >= NEOPIXEL_NUM_LEDS) return;

	LED_Data[led][0] = green; // Format GRB
	LED_Data[led][1] = red;
	LED_Data[led][2] = blue;
}



/**
 * @brief  Remplit toutes les LEDs avec la même couleur
 */
void bsp_neopixel_Fill(uint8_t red, uint8_t green, uint8_t blue)
{
	for (int i = 0; i < NEOPIXEL_NUM_LEDS; i++)
	{
		bsp_neopixel_SetLED(i, red, green, blue);
	}
}

/**
 * @brief  Éteint toutes les LEDs (met le buffer à 0)
 */
void bsp_neopixel_Clear(void)
{
	bsp_neopixel_Fill(0, 0, 0);
}

/**
 * @brief  Convertit les couleurs en PWM et lance le transfert DMA
 */
void bsp_neopixel_Send(void)
{
	if (neopixel_htim == NULL) return;

	uint32_t indx = 0;
	uint32_t color;

	for (int i = 0; i < NEOPIXEL_NUM_LEDS; i++)
	{
		color = ((uint32_t)LED_Data[i][0] << 16) |
				((uint32_t)LED_Data[i][1] << 8)  |
				((uint32_t)LED_Data[i][2]);

		for (int bit = 23; bit >= 0; bit--)
		{
			if (color & (1UL << bit))
			{
				pwmData[indx] = NEOPIXEL_PWM_HI;
			}
			else
			{
				pwmData[indx] = NEOPIXEL_PWM_LO;
			}
			indx++;
		}
	}

	for (int i = 0; i < NEOPIXEL_RESET_SLOTS; i++)
	{
		pwmData[indx] = 0;
		indx++;
	}

	s_is_busy = true;
	HAL_TIM_PWM_Start_DMA(neopixel_htim, neopixel_channel, (uint32_t *)pwmData, indx);

	uint32_t wait_start = HAL_GetTick();
	while (s_is_busy) {
		if ((HAL_GetTick() - wait_start) > 5) {
			HAL_TIM_PWM_Stop_DMA(neopixel_htim, neopixel_channel);
			s_is_busy = false;
			break;
		}
	}
}


void NeoPixel_DMA_Callback(TIM_HandleTypeDef *htim)
{
	if (neopixel_htim != NULL && htim->Instance == neopixel_htim->Instance)
	{
		HAL_TIM_PWM_Stop_DMA(neopixel_htim, neopixel_channel);
		s_is_busy = false;
	}
}

/**
 * @brief  Callback d'interruption HAL (peut être déplacé dans main.c si besoin)
 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
	if (neopixel_htim != NULL && htim->Instance == neopixel_htim->Instance)
	{
		HAL_TIM_PWM_Stop_DMA(neopixel_htim, neopixel_channel);
		s_is_busy = false;
	}
}


bool bsp_neopixel_IsReady(void)
{
	return !s_is_busy;
}
