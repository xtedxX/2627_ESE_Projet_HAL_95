/**
 * @file    bsp_esp32_bt.h
 * @brief   BSP Communication ESP32-C3 SuperMini (BLE Gateway) — Robot Autonome "HAL 95"
 * @target  STM32G431RBT6
 *
 * Architecture & Câblage (4 fils uniquement : TX, RX, 5V, GND) :
 *   - STM32 USART1 TX (PC4) ---> ESP32-C3 RX (ex: GPIO20)
 *   - STM32 USART1 RX (PC5) <--- ESP32-C3 TX (ex: GPIO21)
 *   - Débit : 460800 bauds (8N1)
 *   - Mode : Réception continue par DMA Circulaire + Émission non-bloquante par DMA
 *
 * Conformité : EMBEDDED_ARCHITECTURE_SKILL.md (Zéro allocation dynamique, non-bloquant)
 */

#ifndef BSP_ESP32_BT_H
#define BSP_ESP32_BT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* -------------------------------------------------------------------------
 * Configuration & Dimensionnement mémoire statique
 * ------------------------------------------------------------------------- */
#define BSP_ESP32_BT_BAUD_RATE           460800U
#define BSP_ESP32_BT_DMA_RX_BUF_SIZE     512U   /*!< Ring buffer circulaire DMA RX */
#define BSP_ESP32_BT_LINE_BUF_SIZE       128U   /*!< Taille max d'une trame texte reçue */
#define BSP_ESP32_BT_TX_QUEUE_SIZE       1024U  /*!< File FIFO statique pour émission DMA (permet les bursts INFO,ALL) */
#define BSP_ESP32_BT_TX_DMA_CHUNK_SIZE   128U   /*!< Taille d'un bloc de transmission DMA */
#define BSP_ESP32_BT_BAT_TX_PERIOD_MS    2000U  /*!< Période d'envoi télémétrie BAT:<soc> */
#define BSP_ESP32_BT_STREAM_PERIOD_MS    100U   /*!< Période streaming capteurs (10 Hz) */

/* -------------------------------------------------------------------------
 * Types de retour et statuts
 * ------------------------------------------------------------------------- */
typedef enum {
    BSP_ESP32_BT_OK    = 0,
    BSP_ESP32_BT_ERROR = 1,
    BSP_ESP32_BT_BUSY  = 2
} bsp_esp32_bt_status_t;

/**
 * @brief Structure décrivant une couleur manuelle ordonnée par Bluetooth
 */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    bool    active;    /*!< true si une couleur BT manuelle est demandée */
    char    name[16];  /*!< Nom textuel ("ORANGE", "ROUGE", etc.) */
} bsp_bt_manual_color_t;

/**
 * @brief Prototype de callback applicative optionnelle pour dépiler les trames
 */
typedef void (*bsp_esp32_bt_cmd_cb_t)(const char *line);

/* -------------------------------------------------------------------------
 * API Publique BSP ESP32-C3
 * ------------------------------------------------------------------------- */

/**
 * @brief  Initialise le pilote BSP ESP32-C3 et lance la réception continue en DMA circulaire.
 * @param  huart : Pointeur vers le handle UART configuré (typiquement &huart1 à 460800 bd)
 * @return BSP_ESP32_BT_OK en cas de succès, BSP_ESP32_BT_ERROR sinon.
 */
bsp_esp32_bt_status_t bsp_esp32_bt_init(UART_HandleTypeDef *huart);

/**
 * @brief  Tâche d'arrière-plan coopérative non-bloquante à appeler dans la boucle `while(1)`.
 *         Dépile les octets reçus dans le buffer circulaire DMA, assemble les trames
 *         terminées par '\r' ou '\n', et pompe la file d'émission DMA.
 */
void bsp_esp32_bt_process(void);

/**
 * @brief  Envoie une chaîne de caractères via la file d'attente DMA non-bloquante.
 * @param  str : Chaîne terminée par '\0'
 * @return BSP_ESP32_BT_OK si inséré dans la file, BSP_ESP32_BT_ERROR en cas de saturation.
 */
bsp_esp32_bt_status_t bsp_esp32_bt_send(const char *str);
void bsp_esp32_bt_printf(const char *fmt, ...);

/**
 * @brief  Envoie des octets bruts via la file d'attente DMA non-bloquante.
 * @param  data : Pointeur vers le buffer de données
 * @param  len  : Nombre d'octets à émettre
 * @return BSP_ESP32_BT_OK si inséré, BSP_ESP32_BT_ERROR en cas de saturation.
 */
bsp_esp32_bt_status_t bsp_esp32_bt_send_bytes(const uint8_t *data, uint16_t len);

/**
 * @brief  Envoie les informations batterie vers l'ESP32-C3 au format "BAT:<soc>%,V:<mv>,I:<ma>,CHG:<0|1>\r\n".
 * @param  soc_pct     : État de charge en pourcents (0..100).
 * @param  voltage_mv  : Tension batterie en mV.
 * @param  current_ma  : Courant instantané en mA (signé : positif = charge, négatif = décharge).
 * @param  is_charging : true si en charge, false sur batterie.
 * @param  is_braked   : true si moteurs freinés (Brake actif), false sinon.
 * @return BSP_ESP32_BT_OK si inséré dans la file DMA, BSP_ESP32_BT_BUSY/ERROR sinon.
 */
bsp_esp32_bt_status_t bsp_esp32_bt_send_battery(uint8_t soc_pct, uint16_t voltage_mv, int16_t current_ma, bool is_charging, bool is_braked);

/**
 * @brief  Envoie immédiatement une trame complète de télémétrie capteurs au terminal :
 *         "SENS,D:<tofD>,G:<tofG>,P:<prox>,C:<col>,R:<r>,G:<g>,B:<b>\r\n"
 * @return BSP_ESP32_BT_OK si inséré, BSP_ESP32_BT_BUSY/ERROR sinon.
 */
bsp_esp32_bt_status_t bsp_esp32_bt_send_sensors_telemetry(void);

/**
 * @brief  Active ou désactive l'envoi périodique en streaming de la télémétrie capteurs (10 Hz).
 * @param  enable : true pour activer, false pour couper.
 */
void bsp_esp32_bt_set_telemetry_stream(bool enable);

/**
 * @brief  Indique si le streaming de télémétrie est actif.
 */
bool bsp_esp32_bt_is_telemetry_streaming(void);

/**
 * @brief  Récupère la couleur manuelle couramment ordonnée par Bluetooth.
 * @param  color : Pointeur vers la structure recevant la couleur et son statut.
 */
void bsp_esp32_bt_get_manual_color(bsp_bt_manual_color_t *color);

/**
 * @brief  Indique si une couleur manuelle ordonnée par Bluetooth est active.
 */
bool bsp_esp32_bt_is_manual_color_active(void);

/**
 * @brief  Désactive la couleur manuelle (équivalent à recevoir "NOIR").
 */
void bsp_esp32_bt_clear_manual_color(void);

/**
 * @brief  Récupère le dernier angle consigné pour la pince (60°..120°).
 */
uint8_t bsp_esp32_bt_get_gripper_angle(void);

/**
 * @brief  Enregistre une fonction de rappel appelée dès qu'une trame valide est reçue.
 * @param  cb : Pointeur de fonction (ou NULL pour désactiver)
 */
void bsp_esp32_bt_register_cmd_callback(bsp_esp32_bt_cmd_cb_t cb);

/* -------------------------------------------------------------------------
 * Callbacks d'interruptions (à relier aux callbacks HAL UART correspondantes)
 * ------------------------------------------------------------------------- */
void bsp_esp32_bt_rx_cplt_callback(UART_HandleTypeDef *huart);
void bsp_esp32_bt_tx_cplt_callback(UART_HandleTypeDef *huart);
void bsp_esp32_bt_error_callback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ESP32_BT_H */
