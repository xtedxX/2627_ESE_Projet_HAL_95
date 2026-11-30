/*
 * bsp_neopixel.h
 *
 * Driver BSP pour anneau de LEDs WS2812B (NeoPixel).
 * Conforme aux directives d'architecture embarquée :
 * - Aucune dépendance matérielle STM32 exposée (isolation BSP / APP)
 * - API non-bloquante
 */

#ifndef BSP_NEOPIXEL_H_
#define BSP_NEOPIXEL_H_

#include <stdint.h>
#include <stdbool.h>

#define NEOPIXEL_NUM_LEDS      12

/**
 * @brief Initialise le pilote NeoPixel (liaison timer/DMA et reset initial).
 */
void bsp_neopixel_Init(void);

/**
 * @brief Définit la couleur d'une LED spécifique (format RGB).
 * @param led Index de la LED (0 à NEOPIXEL_NUM_LEDS - 1).
 * @param red Composante rouge (0-255).
 * @param green Composante verte (0-255).
 * @param blue Composante bleue (0-255).
 */
void bsp_neopixel_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue);

/**
 * @brief Définit la couleur d'une LED via une valeur RGB 24 bits (0x00RRGGBB).
 */
void bsp_neopixel_SetLED_RGB(uint8_t led, uint32_t rgb);

/**
 * @brief Remplit toutes les LEDs avec la même couleur RGB.
 */
void bsp_neopixel_Fill(uint8_t red, uint8_t green, uint8_t blue);

/**
 * @brief Éteint toutes les LEDs du buffer.
 */
void bsp_neopixel_Clear(void);

/**
 * @brief Définit le plafond global d'intensité R/G/B (0..30, défaut 30).
 */
void bsp_neopixel_SetMaxBrightness(uint8_t max_val);
uint8_t bsp_neopixel_GetMaxBrightness(void);

/**
 * @brief Lance l'envoi non-bloquant des données vers le bandeau par PWM + DMA.
 * @return true si le transfert DMA a démarré, false si le périphérique est occupé ou non prêt.
 */
bool bsp_neopixel_Send(void);

/**
 * @brief Indique si le périphérique a terminé son envoi et est prêt pour une nouvelle trame.
 * @return true si disponible, false si transmission en cours.
 */
bool bsp_neopixel_IsReady(void);

#endif /* BSP_NEOPIXEL_H_ */
