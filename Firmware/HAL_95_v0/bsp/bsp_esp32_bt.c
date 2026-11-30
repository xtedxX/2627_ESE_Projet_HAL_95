/**
 * @file    bsp_esp32_bt.c
 * @brief   BSP Communication ESP32-C3 SuperMini (BLE Gateway) — Robot Autonome "HAL 95"
 * @target  STM32G431RBT6 (USART1: PC4-TX / PC5-RX @ 460800 bauds)
 *
 * Implémentation selon les directives EMBEDDED_ARCHITECTURE_SKILL.md & RTOS_COURSE_SKILL.md :
 *   - Couche transport pure (zéro appel direct aux actionneurs : moteurs, servo, buzzer).
 *   - Toutes les commandes sont transmises à l'Active Object via s_cmd_callback.
 *   - Zéro allocation dynamique (malloc/free interdits).
 *   - Exécution non-bloquante (zéro HAL_Delay, dépilement coopératif).
 *   - Encapsulation stricte par 'static' au niveau fichier.
 *   - Réception continue par DMA circulaire (Ring Buffer 512 octets).
 *   - Émission non-bloquante par file FIFO (512 octets) et DMA.
 */

#include "bsp_esp32_bt.h"
#include "main.h"
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <ctype.h>

#define printf bsp_esp32_bt_printf

/* -------------------------------------------------------------------------
 * Variables d'état privées et buffers statiques (Zéro allocation dynamique)
 * ------------------------------------------------------------------------- */
static UART_HandleTypeDef *s_huart = NULL;

#ifdef HAL_95_FREERTOS_BUILD
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
#define s_hdma_usart1_rx hdma_usart1_rx
#define s_hdma_usart1_tx hdma_usart1_tx
#else
static DMA_HandleTypeDef   s_hdma_usart1_rx;
static DMA_HandleTypeDef   s_hdma_usart1_tx;
#endif

/* Buffer circulaire DMA RX */
static uint8_t           s_dma_rx_ring[BSP_ESP32_BT_DMA_RX_BUF_SIZE];
static volatile uint16_t s_dma_read_idx = 0U;
static volatile uint32_t s_rx_error_code = 0U;

/* Buffer de reconstitution de trame texte */
static char     s_line_buf[BSP_ESP32_BT_LINE_BUF_SIZE];
static uint8_t  s_line_idx = 0U;
static uint32_t s_last_rx_tick = 0U;

/* File d'attente FIFO d'émission DMA */
static uint8_t           s_tx_queue[BSP_ESP32_BT_TX_QUEUE_SIZE];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;
static volatile bool     s_tx_busy = false;
static uint8_t           s_tx_dma_buf[BSP_ESP32_BT_TX_DMA_CHUNK_SIZE];

/* Callback applicative (Active Object) pour dépiler les trames */
static bsp_esp32_bt_cmd_cb_t s_cmd_callback = NULL;

/* -------------------------------------------------------------------------
 * Fonctions d'aide internes (Encapsulation private / static)
 * ------------------------------------------------------------------------- */

/**
 * @brief  Dépile les octets de la file d'attente d'émission et lance un transfert DMA.
 */
static void prv_pump_tx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (s_huart == NULL || s_tx_busy)
    {
        __set_PRIMASK(primask);
        return;
    }

    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;

    if (head == tail)
    {
        __set_PRIMASK(primask);
        return; /* File vide */
    }

    uint16_t len = 0U;
    while (head != tail && len < BSP_ESP32_BT_TX_DMA_CHUNK_SIZE)
    {
        s_tx_dma_buf[len++] = s_tx_queue[tail];
        tail = (tail + 1U) % BSP_ESP32_BT_TX_QUEUE_SIZE;
    }
    s_tx_tail = tail;
    s_tx_busy = true;
    __set_PRIMASK(primask);

    if (HAL_UART_Transmit_DMA(s_huart, s_tx_dma_buf, len) != HAL_OK)
    {
        primask = __get_PRIMASK();
        __disable_irq();
        s_tx_busy = false;
        __set_PRIMASK(primask);
    }
}

/* Rétro-compatibilité des dénominations de broches entre Bare-metal et FreeRTOS CubeMX */
#ifndef HC05_TX_Pin
  #ifdef ESP32_C3_TX_Pin
    #define HC05_TX_Pin       ESP32_C3_TX_Pin
    #define HC05_TX_GPIO_Port ESP32_C3_TX_GPIO_Port
    #define HC05_RX_Pin       ESP32_C3_RX_Pin
    #define HC05_RX_GPIO_Port ESP32_C3_RX_GPIO_Port
  #else
    #define HC05_TX_Pin       GPIO_PIN_4
    #define HC05_TX_GPIO_Port GPIOC
    #define HC05_RX_Pin       GPIO_PIN_5
    #define HC05_RX_GPIO_Port GPIOC
  #endif
#endif

/**
 * @brief  Configure les broches, les canaux DMA1 CH2/CH3 et les interruptions USART1.
 */
static void prv_init_usart1_dma_and_gpio(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance != USART1)
    {
        return;
    }

    /* 1. Broches PC4 (TX) et PC5 (RX avec Pull-Up pour éviter le bruit si débranché) */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = HC05_TX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(HC05_TX_GPIO_Port, &gpio);

    gpio.Pin = HC05_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(HC05_RX_GPIO_Port, &gpio);

    /* 2. Activation horloges DMAMUX1 et DMA1 */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 3. DMA1 Channel 2 : USART1_RX en mode circulaire */
    s_hdma_usart1_rx.Instance = DMA1_Channel2;
    s_hdma_usart1_rx.Init.Request = DMA_REQUEST_USART1_RX;
    s_hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    s_hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    s_hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
    s_hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    s_hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
    s_hdma_usart1_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    HAL_DMA_Init(&s_hdma_usart1_rx);
    __HAL_LINKDMA(huart, hdmarx, s_hdma_usart1_rx);

    /* 4. DMA1 Channel 3 : USART1_TX en mode normal */
    s_hdma_usart1_tx.Instance = DMA1_Channel3;
    s_hdma_usart1_tx.Init.Request = DMA_REQUEST_USART1_TX;
    s_hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    s_hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
    s_hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    s_hdma_usart1_tx.Init.Priority = DMA_PRIORITY_LOW;
    HAL_DMA_Init(&s_hdma_usart1_tx);
    __HAL_LINKDMA(huart, hdmatx, s_hdma_usart1_tx);

    /* 5. Interruptions NVIC (DMA RX/TX + USART1 pour fin TC & erreurs) */
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/**
 * @brief  Traitement d'une trame complète reçue du terminal / ESP32-C3 via UART1.
 *         Respecte l'architecture Active Object : zéro actionnement direct,
 *         routage systématique vers la file de l'AO via s_cmd_callback.
 * @param  frame : Chaîne terminée par '\0'
 */
static void prv_handle_received_frame(const char *frame)
{
    if (frame == NULL || frame[0] == '\0')
    {
        return;
    }

    /* Trace console CubeIDE (USART3 VCP) */
    printf("[ESP32-BT RX] UART1 <- \"%s\"\r\n", frame);

    /* Réponse protocolaire bas niveau transport */
    if (strcmp(frame, "PING") == 0)
    {
        bsp_esp32_bt_send("PONG\r\n");
        return;
    }

    /* Transmission vers la couche applicative (Active Object) */
    if (s_cmd_callback != NULL)
    {
        s_cmd_callback(frame);
    }
}

/* -------------------------------------------------------------------------
 * API Publique BSP ESP32-C3 SuperMini
 * ------------------------------------------------------------------------- */

bsp_esp32_bt_status_t bsp_esp32_bt_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return BSP_ESP32_BT_ERROR;
    }

    s_huart         = huart;
    s_dma_read_idx  = 0U;
    s_line_idx      = 0U;
    s_tx_head       = 0U;
    s_tx_tail       = 0U;
    s_tx_busy       = false;
    s_rx_error_code = 0U;

    /* Initialisation DMA1 (CH2 RX, CH3 TX), NVIC et Pull-Up RX sur USART1 */
    prv_init_usart1_dma_and_gpio(s_huart);

    /* Démarrage de la réception continue par DMA circulaire */
    if (HAL_UART_Receive_DMA(s_huart, s_dma_rx_ring, BSP_ESP32_BT_DMA_RX_BUF_SIZE) != HAL_OK)
    {
        return BSP_ESP32_BT_ERROR;
    }

    /* Désactivation de l'interruption Half-Transfer pour économiser les cycles CPU */
    if (s_huart->hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(s_huart->hdmarx, DMA_IT_HT);
    }

    printf("[ESP32-BT BSP] Initialise sur USART1 (PC4-TX / PC5-RX) @ %u bauds\r\n", BSP_ESP32_BT_BAUD_RATE);
    printf("               Mode : DMA1_CH2 (RX circ.) + DMA1_CH3 (TX FIFO) -> Active Object\r\n");

    return BSP_ESP32_BT_OK;
}

void bsp_esp32_bt_process(void)
{
    if (s_huart == NULL || s_huart->hdmarx == NULL)
    {
        return;
    }

    /* ---- 0. Affichage et récupération hors ISR des erreurs UART ---- */
    if (s_rx_error_code != 0U)
    {
        uint32_t err = s_rx_error_code;
        s_rx_error_code = 0U;
        printf("[ESP32-BT WARN] Erreur UART1 (0x%02lX) -> rearmement RX DMA\r\n", (unsigned long)err);
    }

    if (__HAL_UART_GET_FLAG(s_huart, UART_FLAG_ORE) ||
        __HAL_UART_GET_FLAG(s_huart, UART_FLAG_FE)  ||
        __HAL_UART_GET_FLAG(s_huart, UART_FLAG_NE)  ||
        __HAL_UART_GET_FLAG(s_huart, UART_FLAG_PE)  ||
        s_huart->RxState != HAL_UART_STATE_BUSY_RX)
    {
        __HAL_UART_CLEAR_OREFLAG(s_huart);
        __HAL_UART_CLEAR_NEFLAG(s_huart);
        __HAL_UART_CLEAR_FEFLAG(s_huart);
        __HAL_UART_CLEAR_PEFLAG(s_huart);
        s_huart->ErrorCode = HAL_UART_ERROR_NONE;

        if (s_huart->RxState != HAL_UART_STATE_BUSY_RX)
        {
            if (s_huart->RxState != HAL_UART_STATE_READY)
            {
                HAL_UART_AbortReceive(s_huart);
            }
            if (HAL_UART_Receive_DMA(s_huart, s_dma_rx_ring, BSP_ESP32_BT_DMA_RX_BUF_SIZE) == HAL_OK)
            {
                __HAL_DMA_DISABLE_IT(s_huart->hdmarx, DMA_IT_HT);
                s_dma_read_idx = 0U;
            }
        }
    }

    /* ---- 1. Dépilement des octets reçus dans le buffer circulaire DMA ---- */
    uint16_t dma_write_idx = (uint16_t)(BSP_ESP32_BT_DMA_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(s_huart->hdmarx));

    while (s_dma_read_idx != dma_write_idx)
    {
        char c = (char)s_dma_rx_ring[s_dma_read_idx];
        s_dma_read_idx = (s_dma_read_idx + 1U) % BSP_ESP32_BT_DMA_RX_BUF_SIZE;
        s_last_rx_tick = HAL_GetTick();

        if (c == '\0')
        {
            continue;
        }
        else if (c == '\r' || c == '\n')
        {
            if (s_line_idx > 0U)
            {
                s_line_buf[s_line_idx] = '\0';
                prv_handle_received_frame(s_line_buf);
                s_line_idx = 0U;
            }
        }
        else
        {
            if (s_line_idx < (BSP_ESP32_BT_LINE_BUF_SIZE - 1U))
            {
                s_line_buf[s_line_idx++] = c;
            }
            else
            {
                /* Protection saturation de ligne : flush puis réinitialisation */
                s_line_buf[s_line_idx] = '\0';
                prv_handle_received_frame(s_line_buf);
                s_line_idx = 0U;
            }
        }
    }

    /* Dépilement sur timeout (au cas où l'ESP32 envoie sans \r ni \n) */
    if (s_line_idx > 0U && (HAL_GetTick() - s_last_rx_tick) > 50U)
    {
        s_line_buf[s_line_idx] = '\0';
        prv_handle_received_frame(s_line_buf);
        s_line_idx = 0U;
    }

    /* ---- 2. Dépilement continu de la transmission DMA ---- */
    prv_pump_tx();
}

bsp_esp32_bt_status_t bsp_esp32_bt_send(const char *str)
{
    if (str == NULL)
    {
        return BSP_ESP32_BT_ERROR;
    }
    return bsp_esp32_bt_send_bytes((const uint8_t *)str, (uint16_t)strlen(str));
}

void bsp_esp32_bt_printf(const char *fmt, ...)
{
    if (fmt == NULL)
    {
        return;
    }
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0)
    {
        bsp_esp32_bt_send(buf);
    }
}

bsp_esp32_bt_status_t bsp_esp32_bt_send_bytes(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U)
    {
        return BSP_ESP32_BT_ERROR;
    }

    bool overflow = false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint16_t i = 0U; i < len; i++)
    {
        uint16_t next_head = (s_tx_head + 1U) % BSP_ESP32_BT_TX_QUEUE_SIZE;
        if (next_head != s_tx_tail)
        {
            s_tx_queue[s_tx_head] = data[i];
            s_tx_head = next_head;
        }
        else
        {
            overflow = true;
            break;
        }
    }
    __set_PRIMASK(primask);

    prv_pump_tx();
    return overflow ? BSP_ESP32_BT_BUSY : BSP_ESP32_BT_OK;
}

bsp_esp32_bt_status_t bsp_esp32_bt_send_battery(uint8_t soc_pct, uint16_t voltage_mv, int16_t current_ma, bool is_charging, bool is_braked)
{
    uint8_t clamped_soc = (soc_pct > 100U) ? 100U : soc_pct;
    char batt_frame[64];
    snprintf(batt_frame, sizeof(batt_frame), "BAT:%u%%,V:%u,I:%d,CHG:%d,BRK:%d\r\n",
             (unsigned int)clamped_soc, (unsigned int)voltage_mv, (int)current_ma,
             is_charging ? 1 : 0, is_braked ? 1 : 0);

    return bsp_esp32_bt_send(batt_frame);
}

void bsp_esp32_bt_register_cmd_callback(bsp_esp32_bt_cmd_cb_t cb)
{
    s_cmd_callback = cb;
}

/* Fonctions de rétro-compatibilité neutres */
static bsp_bt_manual_color_t s_dummy_color = {0, 0, 0, false, "NOIR"};

void bsp_esp32_bt_get_manual_color(bsp_bt_manual_color_t *color)
{
    if (color != NULL)
    {
        *color = s_dummy_color;
    }
}

bool bsp_esp32_bt_is_manual_color_active(void)
{
    return s_dummy_color.active;
}

void bsp_esp32_bt_clear_manual_color(void)
{
    s_dummy_color.active = false;
}

/* -------------------------------------------------------------------------
 * Vecteurs d'interruptions DMA1 & USART1
 * ------------------------------------------------------------------------- */
#ifndef HAL_95_FREERTOS_BUILD
void DMA1_Channel2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart1_rx);
}

void DMA1_Channel3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart1_tx);
}

void USART1_IRQHandler(void)
{
    if (s_huart != NULL)
    {
        HAL_UART_IRQHandler(s_huart);
    }
}
#endif

/* -------------------------------------------------------------------------
 * Callbacks d'interruptions
 * ------------------------------------------------------------------------- */

void bsp_esp32_bt_rx_cplt_callback(UART_HandleTypeDef *huart)
{
    (void)huart;
}

void bsp_esp32_bt_tx_cplt_callback(UART_HandleTypeDef *huart)
{
    if (s_huart != NULL && huart->Instance == s_huart->Instance)
    {
        s_tx_busy = false;
        prv_pump_tx();
    }
}

void bsp_esp32_bt_error_callback(UART_HandleTypeDef *huart)
{
    if (s_huart != NULL && huart->Instance == s_huart->Instance)
    {
        /* ISR ultra-courte (< 1 µs) : mémorisation erreur, réarmement géré dans process() */
        s_rx_error_code |= huart->ErrorCode;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
    }
}

/* =========================================================================
 * Callbacks HAL standards STM32
 * ========================================================================= */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    bsp_esp32_bt_rx_cplt_callback(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    bsp_esp32_bt_tx_cplt_callback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    bsp_esp32_bt_error_callback(huart);
}
