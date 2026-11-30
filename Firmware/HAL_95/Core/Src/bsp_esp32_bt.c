/**
 * @file    bsp_esp32_bt.c
 * @brief   BSP Communication ESP32-C3 SuperMini (BLE Gateway) — Robot Autonome "HAL 95"
 * @target  STM32G431RBT6 (USART1: PC4-TX / PC5-RX @ 460800 bauds)
 *
 * Implémentation selon les directives EMBEDDED_ARCHITECTURE_SKILL.md :
 *   - Zéro allocation dynamique (malloc/free interdits).
 *   - Exécution non-bloquante (zéro HAL_Delay, dépilement coopératif).
 *   - Encapsulation stricte par 'static' au niveau fichier.
 *   - Réception continue par DMA circulaire (Ring Buffer).
 *   - Émission non-bloquante par file FIFO et DMA.
 */

#include "bsp_esp32_bt.h"
#include "bsp_fuel_gauge.h"
#include "bsp_drv8833.h"
#include "bsp_servo.h"
#include "bsp_tof.h"
#include "bsp_apds9960_color.h"
#include "bsp_buzzer.h"
#include "main.h"
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

/* =========================================================================
 * TELEMETRIE BATTERIE REELLE (Fuel Gauge BQ27220 -> ESP32-C3 via UART1)
 * ========================================================================= */
#define BSP_ESP32_BT_AUTO_SEND_FG_BAT 1  /* 1 = Envoie le SOC reel BQ27220 */
#define SIMULATE_BATTERY_TEST         0  /* 1 = Simulation sans batterie */

static uint32_t s_last_batt_tick = 0U;
static bool     s_first_batt_sent = false;

/* Streaming télémétrie capteurs */
static bool     s_telemetry_stream = false;
static uint32_t s_last_stream_tick = 0U;

/* Watchdog de sécurité téléopération moteurs (Dead-Man Switch) */
#define BSP_ESP32_BT_MOTOR_TIMEOUT_MS  500U   /*!< Si aucune consigne depuis 500 ms -> Arrêt automatique */
static uint32_t s_last_motor_cmd_tick = 0U;
static bool     s_motor_watchdog_active = false;

/* Couleur manuelle ordonnée par Bluetooth */
static bsp_bt_manual_color_t s_bt_manual_color = {
    .r = 0,
    .g = 0,
    .b = 0,
    .active = false,
    .name = "NOIR"
};

/* Angle de pince consigné (bridé 60°..120°, 90° au centre) */
static uint8_t s_gripper_angle = SERVO_ANGLE_CENTER_DEG;

#if SIMULATE_BATTERY_TEST
static int      s_sim_battery_pct = 100;
static void prv_simulate_battery_step(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - s_last_batt_tick) >= BSP_ESP32_BT_BAT_TX_PERIOD_MS)
    {
        s_last_batt_tick = now;
        bsp_esp32_bt_send_battery((uint8_t)s_sim_battery_pct);
        s_sim_battery_pct -= 10;
        if (s_sim_battery_pct < 0)
        {
            s_sim_battery_pct = 100;
        }
    }
}
#elif BSP_ESP32_BT_AUTO_SEND_FG_BAT
static void prv_send_fuel_gauge_battery_step(void)
{
    uint32_t now = HAL_GetTick();
    if (!s_first_batt_sent || (now - s_last_batt_tick) >= BSP_ESP32_BT_BAT_TX_PERIOD_MS)
    {
        s_first_batt_sent = true;
        s_last_batt_tick = now;
        bsp_fuel_gauge_status_t fg_status;
        bsp_fuel_gauge_GetStatus(&fg_status);
        uint8_t soc = (fg_status.soc_pct > 100U) ? 100U : fg_status.soc_pct;
        bsp_esp32_bt_send_battery(soc);
    }
}
#endif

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

/* Callback applicative optionnelle pour dépiler les trames */
static bsp_esp32_bt_cmd_cb_t s_cmd_callback = NULL;

/* -------------------------------------------------------------------------
 * Fonctions d'aide internes (Encapsulation private / static)
 * ------------------------------------------------------------------------- */

/**
 * @brief  Dépile les octets de la file d'attente d'émission et lance un transfert DMA.
 */
static void prv_pump_tx(void)
{
    if (s_huart == NULL || s_tx_busy)
    {
        return;
    }

    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;

    if (head == tail)
    {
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
    if (HAL_UART_Transmit_DMA(s_huart, s_tx_dma_buf, len) != HAL_OK)
    {
        s_tx_busy = false;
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

    /* 1. Broches PC4 (TX) et PC5 (RX avec Pull-Up pour eviter le bruit si debranche) */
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
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/**
 * @brief  Analyse une commande textuelle pour déterminer si c'est un ordre de couleur LED.
 *         Supporte: ORANGE, NOIR, ROUGE, VERT, BLEU, JAUNE, CYAN, VIOLET, BLANC...
 *         Avec ou sans préfixe "COLOR," ou "CMD,COLOR," ou "LED,".
 */
static bool prv_parse_color_command(const char *cmd, bsp_bt_manual_color_t *out_color)
{
    if (cmd == NULL || cmd[0] == '\0') {
        return false;
    }

    const char *p = cmd;
    if (strncasecmp(p, "CMD,COLOR,", 10) == 0) p += 10;
    else if (strncasecmp(p, "COLOR,", 6) == 0) p += 6;
    else if (strncasecmp(p, "CMD,LED,", 8) == 0) p += 8;
    else if (strncasecmp(p, "LED,", 4) == 0) p += 4;

    while (*p == ' ') p++;

    if (strcasecmp(p, "NOIR") == 0 || strcasecmp(p, "BLACK") == 0 ||
        strcasecmp(p, "OFF") == 0  || strcasecmp(p, "ETEINT") == 0) {
        out_color->r = 0;
        out_color->g = 0;
        out_color->b = 0;
        out_color->active = false;
        strncpy(out_color->name, "NOIR", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "ORANGE") == 0) {
        out_color->r = 30;
        out_color->g = 12;
        out_color->b = 0;
        out_color->active = true;
        strncpy(out_color->name, "ORANGE", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "MARRON") == 0 || strcasecmp(p, "BROWN") == 0) {
        out_color->r = 24;
        out_color->g = 8;
        out_color->b = 2;
        out_color->active = true;
        strncpy(out_color->name, "MARRON", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "ROSE") == 0 || strcasecmp(p, "PINK") == 0) {
        out_color->r = 30;
        out_color->g = 5;
        out_color->b = 10;
        out_color->active = true;
        strncpy(out_color->name, "ROSE", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "ROUGE") == 0 || strcasecmp(p, "RED") == 0) {
        out_color->r = 30;
        out_color->g = 0;
        out_color->b = 0;
        out_color->active = true;
        strncpy(out_color->name, "ROUGE", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "VERT") == 0 || strcasecmp(p, "GREEN") == 0) {
        out_color->r = 0;
        out_color->g = 30;
        out_color->b = 0;
        out_color->active = true;
        strncpy(out_color->name, "VERT", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "BLEU") == 0 || strcasecmp(p, "BLUE") == 0) {
        out_color->r = 0;
        out_color->g = 0;
        out_color->b = 30;
        out_color->active = true;
        strncpy(out_color->name, "BLEU", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "JAUNE") == 0 || strcasecmp(p, "YELLOW") == 0) {
        out_color->r = 25;
        out_color->g = 25;
        out_color->b = 0;
        out_color->active = true;
        strncpy(out_color->name, "JAUNE", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "CYAN") == 0) {
        out_color->r = 0;
        out_color->g = 25;
        out_color->b = 25;
        out_color->active = true;
        strncpy(out_color->name, "CYAN", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "MAGENTA") == 0 || strcasecmp(p, "VIOLET") == 0 || strcasecmp(p, "PURPLE") == 0) {
        out_color->r = 25;
        out_color->g = 0;
        out_color->b = 25;
        out_color->active = true;
        strncpy(out_color->name, "VIOLET", sizeof(out_color->name) - 1);
        return true;
    }
    else if (strcasecmp(p, "BLANC") == 0 || strcasecmp(p, "WHITE") == 0) {
        out_color->r = 25;
        out_color->g = 25;
        out_color->b = 25;
        out_color->active = true;
        strncpy(out_color->name, "BLANC", sizeof(out_color->name) - 1);
        return true;
    }

    return false;
}

/**
 * @brief  Traitement d'une trame complète reçue du terminal / ESP32-C3 via UART1.
 *         Compatible avec le Quantum Terminal ("C:\Users\Ted\Documents\Arduino\bsp_esp32_bt\terminal")
 * @param  frame : Chaîne terminée par '\0'
 */
static void prv_handle_received_frame(const char *frame)
{
    if (frame == NULL || frame[0] == '\0')
    {
        return;
    }

    /* Affichage brut sur la console CubeIDE (USART3 VCP) pour vérification */
    printf("[ESP32-BT RX] UART1 <- \"%s\"\r\n", frame);

    /* ---- 1. Commande de vitesse moteur : CMD,MOT,<Vg>,<Vd> (pilotage clavier ZQSD) ---- */
    if (strncmp(frame, "CMD,MOT,", 8) == 0)
    {
        int vg = 0;
        int vd = 0;
        if (sscanf(frame, "CMD,MOT,%d,%d", &vg, &vd) == 2)
        {
            if (vg < -100) vg = -100;
            if (vg > 100)  vg = 100;
            if (vd < -100) vd = -100;
            if (vd > 100)  vd = 100;
            bsp_drv8833_SetSpeeds((int16_t)vg, (int16_t)vd);
            if (vg != 0 || vd != 0) {
                s_last_motor_cmd_tick = HAL_GetTick();
                s_motor_watchdog_active = true;
            } else {
                s_motor_watchdog_active = false;
            }
            printf("              -> Moteurs : Vg = %d %%, Vd = %d %%\r\n", vg, vd);
        }
        else
        {
            printf("              -> Erreur format commande moteurs\r\n");
        }
    }
    /* ---- 2. Commande d'arrêt moteur d'urgence : MOTOR,STOP ou STOP ---- */
    else if (strcmp(frame, "MOTOR,STOP") == 0 || strcmp(frame, "STOP") == 0)
    {
        s_motor_watchdog_active = false;
        bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
        bsp_esp32_bt_send("[HAL-95] Motors STOP\r\n");
        printf("              -> Arret immediat des moteurs\r\n");
    }
    /* ---- 3. Macro PING ---- */
    else if (strcmp(frame, "PING") == 0)
    {
        bsp_esp32_bt_send("PONG\r\n");
        printf("              -> PING -> PONG repondu\r\n");
    }
    /* ---- 4. Macro INFO ---- */
    else if (strcmp(frame, "INFO") == 0)
    {
        bsp_esp32_bt_send("INFO,HAL-95,STM32G431,DRV8833,VL53L0X,APDS9960,BQ27220\r\n");
        printf("              -> INFO envoye\r\n");
    }
    /* ---- 5. Macro RESET ---- */
    else if (strcmp(frame, "RESET") == 0)
    {
        bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
        bsp_buzzer_Stop();
        s_telemetry_stream = false;
        s_bt_manual_color.active = false;
        bsp_esp32_bt_send("[HAL-95] Reset OK (Moteurs freines, LEDs neutres, Buzzer mute)\r\n");
        printf("              -> Reset securise execute\r\n");
    }
    /* ---- 5bis. Commandes Buzzer (BEEP, BUZZ, JINGLE) ---- */
    else if (strcmp(frame, "BEEP") == 0 || strcmp(frame, "BUZZ") == 0)
    {
        bsp_buzzer_Beep(BUZZER_NOTE_A4, 150); /* Bip 440 Hz pendant 150 ms */
        bsp_esp32_bt_send("[HAL-95] BEEP OK (440 Hz, 150 ms)\r\n");
        printf("              -> Buzzer : Bip 440 Hz (150 ms)\r\n");
    }
    else if (strncmp(frame, "BUZZ,", 5) == 0 || strncmp(frame, "BEEP,", 5) == 0)
    {
        const char *p = frame + 5;
        while (*p == ' ') p++;
        if (strcasecmp(p, "VICTORY") == 0 || strcasecmp(p, "JINGLE") == 0)
        {
            bsp_buzzer_PlayVictoryJingle();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Jingle Victoire\r\n");
            printf("              -> Buzzer : Jingle Victoire\r\n");
        }
        else if (strcasecmp(p, "ERROR") == 0 || strcasecmp(p, "ALERT") == 0)
        {
            bsp_buzzer_PlayErrorAlert();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Alerte Erreur\r\n");
            printf("              -> Buzzer : Alerte Erreur\r\n");
        }
        else if (strcasecmp(p, "TARGET") == 0)
        {
            bsp_buzzer_PlayTargetDetected();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Cible Detectee\r\n");
            printf("              -> Buzzer : Cible Detectee\r\n");
        }
        else if (strcasecmp(p, "REVERSE") == 0)
        {
            bsp_buzzer_PlayReverseBeep();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Bip Recul\r\n");
            printf("              -> Buzzer : Bip Recul\r\n");
        }
        else if (strcasecmp(p, "STARWARS") == 0 || strcasecmp(p, "IMPERIAL") == 0)
        {
            bsp_buzzer_PlayImperialMarch();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Marche Imperiale (Star Wars)\r\n");
            printf("              -> Buzzer : Marche Imperiale (Star Wars)\r\n");
        }
        else if (strcasecmp(p, "DAISY") == 0 || strcasecmp(p, "HAL") == 0)
        {
            bsp_buzzer_PlayDaisyBell();
            bsp_esp32_bt_send("[HAL-95] Buzzer : Daisy Bell (HAL 9000)\r\n");
            printf("              -> Buzzer : Daisy Bell (HAL 9000)\r\n");
        }
        else if (strcasecmp(p, "OFF") == 0 || strcasecmp(p, "STOP") == 0)
        {
            bsp_buzzer_Stop();
            bsp_esp32_bt_send("[HAL-95] Buzzer STOP\r\n");
            printf("              -> Buzzer : STOP\r\n");
        }
        else
        {
            int freq = 0, dur = 150;
            if (sscanf(p, "%d,%d", &freq, &dur) >= 1 && freq > 0)
            {
                if (dur <= 0) dur = 150;
                bsp_buzzer_Beep((uint16_t)freq, (uint32_t)dur);
                char bresp[64];
                snprintf(bresp, sizeof(bresp), "[HAL-95] BEEP OK (%d Hz, %d ms)\r\n", freq, dur);
                bsp_esp32_bt_send(bresp);
                printf("              -> Buzzer : Bip %d Hz (%d ms)\r\n", freq, dur);
            }
        }
    }
    else if (strcmp(frame, "JINGLE") == 0)
    {
        bsp_buzzer_PlayVictoryJingle();
        bsp_esp32_bt_send("[HAL-95] Buzzer : Jingle Victoire\r\n");
        printf("              -> Buzzer : Jingle Victoire\r\n");
    }
    /* ---- 5bis. Sélection du mode de navigation (MODE,VISION ou MODE,AUTO) ---- */
    else if (strcmp(frame, "MODE,VISION") == 0)
    {
        printf("              -> MODE NAVIGATION : VISION PAR ORDINATEUR (PC HSV)\r\n");
        bsp_esp32_bt_send("[HAL-95] MODE,VISION OK\r\n");
    }
    else if (strcmp(frame, "MODE,AUTO") == 0)
    {
        printf("              -> MODE NAVIGATION : 100%% AUTONOME STM32 (ToF/Odo)\r\n");
        bsp_esp32_bt_send("[HAL-95] MODE,AUTO OK\r\n");
    }
    /* ---- 6. Streaming télémétrie capteurs : STREAM,ON / STREAM,OFF ---- */
    else if (strcmp(frame, "STREAM,ON") == 0)
    {
        s_telemetry_stream = true;
        s_last_stream_tick = HAL_GetTick();
        bsp_esp32_bt_send("[HAL-95] Telemetry Stream ON (100 ms)\r\n");
        printf("              -> Telemetry Stream ON\r\n");
    }
    else if (strcmp(frame, "STREAM,OFF") == 0)
    {
        s_telemetry_stream = false;
        bsp_esp32_bt_send("[HAL-95] Telemetry Stream OFF\r\n");
        printf("              -> Telemetry Stream OFF\r\n");
    }
    /* ---- 7. Commande de couleur NeoPixels (ex: "ORANGE", "NOIR", "VERT", etc.) ---- */
    else if (prv_parse_color_command(frame, &s_bt_manual_color))
    {
        char resp[80];
        if (s_bt_manual_color.active) {
            snprintf(resp, sizeof(resp), "[HAL-95] LED Color set to %s (reste allumee jusqu'a NOIR)\r\n",
                     s_bt_manual_color.name);
            printf("              -> Couleur BT ordonnee : %s (R:%u G:%u B:%u)\r\n",
                   s_bt_manual_color.name, s_bt_manual_color.r, s_bt_manual_color.g, s_bt_manual_color.b);
        } else {
            snprintf(resp, sizeof(resp), "[HAL-95] LED Color eteinte (NOIR)\r\n");
            printf("              -> Couleur BT eteinte (NOIR)\r\n");
        }
        bsp_esp32_bt_send(resp);
    }
    /* ---- 8. Commande Pince Servomoteur (Saisie de canette & ajustement progressif) ---- */
    else if (strncmp(frame, "CMD,GRP,", 8) == 0 || strncmp(frame, "GRP,", 4) == 0)
    {
        const char *p = (strncmp(frame, "CMD,GRP,", 8) == 0) ? (frame + 8) : (frame + 4);
        while (*p == ' ') p++;

        char resp[80];

        if (strcasecmp(p, "OPEN") == 0)
        {
            s_gripper_angle = SERVO_ANGLE_OPEN_DEG; /* 50° : Ouverture large des pinces */
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper OPEN (%u deg)\r\n", s_gripper_angle);
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : OUVRIR (%u deg)\r\n", s_gripper_angle);
        }
        else if (strcasecmp(p, "CLOSE") == 0 || strcasecmp(p, "GRIP") == 0)
        {
            s_gripper_angle = SERVO_ANGLE_CLOSE_DEG; /* 155° : Prise canette validée empiriquement */
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper CLOSE / SAISIR (%u deg)\r\n", s_gripper_angle);
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : SAISIR CANETTE (%u deg)\r\n", s_gripper_angle);
        }
        else if (strcasecmp(p, "INC") == 0)
        {
            if (s_gripper_angle <= (SERVO_SAFE_MAX_ANGLE_DEG - 5U)) {
                s_gripper_angle += 5U;
            } else {
                s_gripper_angle = SERVO_SAFE_MAX_ANGLE_DEG;
            }
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper: %u deg\r\n", s_gripper_angle);
            bsp_esp32_bt_send(resp);
            printf("              -> Pince +5 deg (FERMER) -> %u deg\r\n", s_gripper_angle);
        }
        else if (strcasecmp(p, "DEC") == 0)
        {
            if (s_gripper_angle >= (SERVO_SAFE_MIN_ANGLE_DEG + 5U)) {
                s_gripper_angle -= 5U;
            } else {
                s_gripper_angle = SERVO_SAFE_MIN_ANGLE_DEG;
            }
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper: %u deg\r\n", s_gripper_angle);
            bsp_esp32_bt_send(resp);
            printf("              -> Pince -5 deg (OUVRIR) -> %u deg\r\n", s_gripper_angle);
        }
        else if (strcasecmp(p, "CENTER") == 0 || strcasecmp(p, "NEUTRAL") == 0)
        {
            s_gripper_angle = SERVO_ANGLE_CENTER_DEG; /* 90° */
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper CENTER (%u deg)\r\n", s_gripper_angle);
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : CENTRE (%u deg)\r\n", s_gripper_angle);
        }
        else if (strcasecmp(p, "SWEEP") == 0)
        {
            bsp_servo_StartSweep();
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper SWEEP 0-180 deg (doux, non-bloquant)\r\n");
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : BALAYAGE PROGRESSIF 0-180 deg lance\r\n");
        }
        else if (strcasecmp(p, "MIN") == 0)
        {
            s_gripper_angle = 0U;
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper MIN (0 deg)\r\n");
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : 0 deg\r\n");
        }
        else if (strcasecmp(p, "MAX") == 0)
        {
            s_gripper_angle = 180U;
            bsp_servo_SetAngle(s_gripper_angle);
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper MAX (180 deg)\r\n");
            bsp_esp32_bt_send(resp);
            printf("              -> Pince : 180 deg\r\n");
        }
        else if (strcasecmp(p, "RELAX") == 0 || strcasecmp(p, "OFF") == 0)
        {
            bsp_servo_Disable();
            bsp_esp32_bt_send("[HAL-95] Gripper RELAX (PWM desactive)\r\n");
            printf("              -> Pince : RELAX (roue libre)\r\n");
        }
        else if (strcasecmp(p, "?") == 0 || strcasecmp(p, "GET") == 0 || strcasecmp(p, "ANGLE") == 0)
        {
            snprintf(resp, sizeof(resp), "[HAL-95] Gripper: %u deg\r\n", bsp_servo_GetAngle());
            bsp_esp32_bt_send(resp);
            printf("              -> Pince retour angle actuel : %u deg\r\n", bsp_servo_GetAngle());
        }
        else
        {
            int val = 0;
            if (sscanf(p, "%d", &val) == 1)
            {
                if (val < 0) val = 0;
                if (val > 180) val = 180;
                s_gripper_angle = (uint8_t)val;
                bsp_servo_SetAngle(s_gripper_angle);
                snprintf(resp, sizeof(resp), "[HAL-95] Gripper: %u deg\r\n", s_gripper_angle);
                bsp_esp32_bt_send(resp);
                printf("              -> Pince consigne angulaire : %u deg\r\n", s_gripper_angle);
            }
            else
            {
                bsp_esp32_bt_send("[HAL-95] Gripper format inconnu (ex: GRP,OPEN / GRP,CLOSE / GRP,SWEEP / GRP,RELAX / GRP,<0..180>)\r\n");
            }
        }
    }
    /* ---- 9. Demande immédiate de télémétrie capteurs : SENS? ou STATUS ---- */
    else if (strcmp(frame, "SENS?") == 0 || strcmp(frame, "STATUS") == 0)
    {
        bsp_esp32_bt_send_sensors_telemetry();
    }

    /* Notification vers la couche applicative si une callback est enregistrée */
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

    s_huart            = huart;
    s_dma_read_idx     = 0U;
    s_line_idx         = 0U;
    s_tx_head          = 0U;
    s_tx_tail          = 0U;
    s_tx_busy          = false;
    s_rx_error_code    = 0U;
    s_last_batt_tick   = HAL_GetTick();
    s_first_batt_sent  = false;
    s_telemetry_stream = false;
    s_last_stream_tick = HAL_GetTick();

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
    printf("               Mode : DMA1_CH2 (RX circ.) + DMA1_CH3 (TX FIFO) + Teleoperation active\r\n");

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

    /* ---- 2. Envoi périodique du SOC Fuel Gauge vers l'ESP32-C3 / Terminal ---- */
#if SIMULATE_BATTERY_TEST
    prv_simulate_battery_step();
#elif BSP_ESP32_BT_AUTO_SEND_FG_BAT
    prv_send_fuel_gauge_battery_step();
#endif

    /* ---- 3. Streaming continu de télémétrie capteurs (10 Hz) si activé ---- */
    if (s_telemetry_stream)
    {
        uint32_t now = HAL_GetTick();
        if ((now - s_last_stream_tick) >= BSP_ESP32_BT_STREAM_PERIOD_MS)
        {
            s_last_stream_tick = now;
            bsp_esp32_bt_send_sensors_telemetry();
        }
    }

    /* ---- 3bis. Watchdog de sécurité moteurs (Dead-Man Switch / Arrêt automatique si perte trame) ---- */
    if (s_motor_watchdog_active)
    {
        if ((HAL_GetTick() - s_last_motor_cmd_tick) >= BSP_ESP32_BT_MOTOR_TIMEOUT_MS)
        {
            s_motor_watchdog_active = false;
            bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
            printf("[ESP32-BT SAFETY] Watchdog expire (500 ms sans consigne) -> Moteurs stoppes automatiquement !\r\n");
        }
    }

    /* ---- 3quater. Avertissement sonore de recul (Bip cadencé quand le robot recule) ---- */
    drv8833_status_t mot_stat;
    bsp_drv8833_GetStatus(&mot_stat);
    if (mot_stat.speed_left_pct < -5 && mot_stat.speed_right_pct < -5)
    {
        static uint32_t s_last_reverse_beep_tick = 0U;
        uint32_t now = HAL_GetTick();
        if ((now - s_last_reverse_beep_tick) >= 400U)
        {
            s_last_reverse_beep_tick = now;
            bsp_buzzer_PlayReverseBeep();
        }
    }

    /* ---- 3ter. Notification en temps réel de l'angle servo vers le terminal BT ---- */
    static uint8_t s_last_notified_angle = 255U;
    static uint32_t s_last_angle_notify_tick = 0U;
    uint8_t cur_angle = bsp_servo_GetAngle();
    if (cur_angle != s_last_notified_angle && (HAL_GetTick() - s_last_angle_notify_tick) >= 50U)
    {
        s_last_notified_angle = cur_angle;
        s_last_angle_notify_tick = HAL_GetTick();
        char grp_msg[32];
        snprintf(grp_msg, sizeof(grp_msg), "[HAL-95] Gripper: %u deg\r\n", cur_angle);
        bsp_esp32_bt_send(grp_msg);
    }

    /* ---- 4. Dépilement continu de la transmission DMA ---- */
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

bsp_esp32_bt_status_t bsp_esp32_bt_send_bytes(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U)
    {
        return BSP_ESP32_BT_ERROR;
    }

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
            /* Queue saturée : démarre l'envoi et signale l'erreur */
            prv_pump_tx();
            return BSP_ESP32_BT_BUSY;
        }
    }

    prv_pump_tx();
    return BSP_ESP32_BT_OK;
}

bsp_esp32_bt_status_t bsp_esp32_bt_send_battery(uint8_t soc_pct)
{
    uint8_t clamped_soc = (soc_pct > 100U) ? 100U : soc_pct;
    char batt_frame[24];
    snprintf(batt_frame, sizeof(batt_frame), "BAT:%u\r\n", (unsigned int)clamped_soc);

    bsp_esp32_bt_status_t st = bsp_esp32_bt_send(batt_frame);
    if (st == BSP_ESP32_BT_OK)
    {
        printf("[ESP32-BT TX] UART1 -> \"BAT:%u\" (Fuel Gauge)\r\n", (unsigned int)clamped_soc);
    }
    return st;
}

bsp_esp32_bt_status_t bsp_esp32_bt_send_sensors_telemetry(void)
{
    uint16_t dist_r = bsp_tof_GetDistanceRight();
    uint16_t dist_l = bsp_tof_GetDistanceLeft();
    color_sensor_data_t col_data;
    bsp_color_GetData(&col_data);
    const char *col_name = bsp_color_GetColorName(col_data.color);
    uint8_t grip_angle = bsp_servo_GetAngle();

    char buf[128];
    snprintf(buf, sizeof(buf), "SENS,D:%u,G:%u,P:%u,C:%s,R:%u,G:%u,B:%u,GRP:%u\r\n",
             (unsigned int)dist_r, (unsigned int)dist_l,
             (unsigned int)col_data.proximity, col_name,
             (unsigned int)col_data.red, (unsigned int)col_data.green,
             (unsigned int)col_data.blue,
             (unsigned int)grip_angle);

    return bsp_esp32_bt_send(buf);
}

void bsp_esp32_bt_set_telemetry_stream(bool enable)
{
    s_telemetry_stream = enable;
    if (enable)
    {
        s_last_stream_tick = HAL_GetTick();
    }
}

bool bsp_esp32_bt_is_telemetry_streaming(void)
{
    return s_telemetry_stream;
}

void bsp_esp32_bt_get_manual_color(bsp_bt_manual_color_t *color)
{
    if (color != NULL)
    {
        *color = s_bt_manual_color;
    }
}

bool bsp_esp32_bt_is_manual_color_active(void)
{
    return s_bt_manual_color.active;
}

void bsp_esp32_bt_clear_manual_color(void)
{
    s_bt_manual_color.active = false;
    s_bt_manual_color.r = 0;
    s_bt_manual_color.g = 0;
    s_bt_manual_color.b = 0;
    strncpy(s_bt_manual_color.name, "NOIR", sizeof(s_bt_manual_color.name) - 1);
}

uint8_t bsp_esp32_bt_get_gripper_angle(void)
{
    return s_gripper_angle;
}

void bsp_esp32_bt_register_cmd_callback(bsp_esp32_bt_cmd_cb_t cb)
{
    s_cmd_callback = cb;
}

/* -------------------------------------------------------------------------
 * Vecteurs d'interruptions DMA1 & USART1
 * En bare-metal (HAL_95), stm32g4xx_it.c ne définit pas ces vecteurs, donc ils
 * sont définis ici de manière forte.
 * En FreeRTOS (HAL_95_v0), stm32g4xx_it.c les définit déjà avec hdma_usart1_*.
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
    /* En DMA circulaire, le défilement se fait en continu dans bsp_esp32_bt_process() */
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
