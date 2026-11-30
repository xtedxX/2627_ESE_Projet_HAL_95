/*
 * bsp_neopixel.c
 *
 * Driver BSP pour anneau de LEDs WS2812B (NeoPixel) via TIM4 PWM + DMA.
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 *  - Zéro allocation dynamique (tableaux statiques)
 *  - Exécution strictement non-bloquante (pas de boucle d'attente active while)
 *  - Encapsulation des données privées (static)
 *  - Sécurité mémoire et interruption (volatile sur s_is_busy)
 */

#include "bsp_neopixel.h"
#include "main.h"

extern TIM_HandleTypeDef htim4;

/* --- Configuration du protocole WS2812B --- */
#define NEOPIXEL_RESET_SLOTS   50
#define NEOPIXEL_BUFFER_SIZE   ((NEOPIXEL_NUM_LEDS * 24) + NEOPIXEL_RESET_SLOTS)

/* --- Timings PWM pour horloge Timer à 170 MHz (ARR = 212) --- */
/* Période = 213 ticks (1.25 µs -> 800 kHz)                      */
/* Bit '1' : T1H ~ 0.8 µs -> CCR = 136                          */
/* Bit '0' : T0H ~ 0.4 µs -> CCR = 68                           */
#define NEOPIXEL_PWM_HI        136
#define NEOPIXEL_PWM_LO        68

/* --- Variables privées du module (encapsulées statiquement) --- */
static TIM_HandleTypeDef *neopixel_htim = NULL;
static uint32_t neopixel_channel = TIM_CHANNEL_1;
static DMA_HandleTypeDef hdma_tim4_ch1;

static uint8_t LED_Data[NEOPIXEL_NUM_LEDS][3]; // [led][0:G, 1:R, 2:B]
static uint16_t pwmData[NEOPIXEL_BUFFER_SIZE];
static volatile bool s_is_busy = false;

void bsp_neopixel_Init(void)
{
    neopixel_htim = &htim4;
    neopixel_channel = TIM_CHANNEL_1;
    s_is_busy = false;

    /* 1. Activer les horloges DMAMUX1 et DMA1 */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 2. Configurer le canal DMA1 Channel 1 pour la requete TIM4_CH1 */
    hdma_tim4_ch1.Instance = DMA1_Channel1;
    hdma_tim4_ch1.Init.Request = DMA_REQUEST_TIM4_CH1;
    hdma_tim4_ch1.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tim4_ch1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tim4_ch1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tim4_ch1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_tim4_ch1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_tim4_ch1.Init.Mode = DMA_NORMAL;
    hdma_tim4_ch1.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_tim4_ch1);

    /* 3. Lier le handle DMA au canal Capture/Compare 1 du TIM4 */
    __HAL_LINKDMA(&htim4, hdma[TIM_DMA_ID_CC1], hdma_tim4_ch1);

    /* 4. Activer l'interruption DMA1 Channel 1 dans le NVIC */
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    bsp_neopixel_Clear();
    bsp_neopixel_Send();
}

/**
 * @brief Routine d'interruption pour DMA1 Channel 1 (surcharge le symbole weak du startup)
 */
void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_tim4_ch1);
}

void bsp_neopixel_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue)
{
    if (led >= NEOPIXEL_NUM_LEDS)
    {
        return;
    }

    /* Le protocole WS2812B attend l'ordre GRB */
    LED_Data[led][0] = green;
    LED_Data[led][1] = red;
    LED_Data[led][2] = blue;
}

void bsp_neopixel_SetLED_RGB(uint8_t led, uint32_t rgb)
{
    uint8_t r = (uint8_t)((rgb >> 16) & 0xFF);
    uint8_t g = (uint8_t)((rgb >> 8) & 0xFF);
    uint8_t b = (uint8_t)(rgb & 0xFF);
    bsp_neopixel_SetLED(led, r, g, b);
}

void bsp_neopixel_Fill(uint8_t red, uint8_t green, uint8_t blue)
{
    for (uint8_t i = 0; i < NEOPIXEL_NUM_LEDS; i++)
    {
        bsp_neopixel_SetLED(i, red, green, blue);
    }
}

void bsp_neopixel_Clear(void)
{
    bsp_neopixel_Fill(0, 0, 0);
}

bool bsp_neopixel_Send(void)
{
    if (neopixel_htim == NULL || s_is_busy)
    {
        return false;
    }

    uint32_t indx = 0;

    for (uint8_t i = 0; i < NEOPIXEL_NUM_LEDS; i++)
    {
        uint32_t color = ((uint32_t)LED_Data[i][0] << 16) |
                         ((uint32_t)LED_Data[i][1] << 8)  |
                         ((uint32_t)LED_Data[i][2]);

        for (int8_t bit = 23; bit >= 0; bit--)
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

    /* Slots de reset (> 50 µs au niveau bas) */
    for (uint8_t i = 0; i < NEOPIXEL_RESET_SLOTS; i++)
    {
        pwmData[indx] = 0;
        indx++;
    }

    s_is_busy = true;

    /* Démarrage du transfert PWM piloté par DMA */
    if (HAL_TIM_PWM_Start_DMA(neopixel_htim, neopixel_channel, (uint32_t *)pwmData, (uint16_t)indx) != HAL_OK)
    {
        s_is_busy = false;
        return false;
    }

    /* Rendu immédiat de la main (non-bloquant, aucune boucle d'attente) */
    return true;
}

bool bsp_neopixel_IsReady(void)
{
    return !s_is_busy;
}

/**
 * @brief  Callback d'interruption HAL appelé en fin de transfert DMA (Pulse Finished).
 * @note   Exécuté sous contexte ISR.
 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (neopixel_htim != NULL && htim->Instance == neopixel_htim->Instance)
    {
        HAL_TIM_PWM_Stop_DMA(neopixel_htim, neopixel_channel);
        __HAL_TIM_SET_COMPARE(neopixel_htim, neopixel_channel, 0);
        s_is_busy = false;
    }
}
