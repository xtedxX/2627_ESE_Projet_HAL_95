#ifndef BSP_OLED_H
#define BSP_OLED_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @file bsp_oled.h
 * @brief Pilote BSP pour l'écran OLED SBC-OLED01 (SSD1306/SH1106 128x64 I2C).
 *        Auto-détection d'adresse (0x3C / 0x3D) et de bus (I2C1 / I2C3),
 *        protégé par le Mutex FreeRTOS du bus I2C correspondant.
 */

typedef enum {
    BSP_OLED_FONT_SMALL  = 0,  /* 6x8 */
    BSP_OLED_FONT_MED    = 1,  /* 7x10 */
    BSP_OLED_FONT_LARGE  = 2,  /* 11x18 */
    BSP_OLED_FONT_XLARGE = 3   /* 16x26 */
} bsp_oled_font_t;

bool bsp_oled_Init(void);
bool bsp_oled_IsReady(void);
uint8_t bsp_oled_GetAddr7Bit(void);
uint8_t bsp_oled_GetBusId(void);

void bsp_oled_SetPower(bool on);
bool bsp_oled_IsPowerOn(void);

void bsp_oled_Clear(void);
void bsp_oled_Update(void);

void bsp_oled_DrawText(uint8_t x, uint8_t y, const char *str, bsp_oled_font_t font, bool white);
void bsp_oled_DrawRect(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white);
void bsp_oled_FillRect(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white);
void bsp_oled_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white);
void bsp_oled_DrawCircle(uint8_t xc, uint8_t yc, uint8_t r, bool white);
void bsp_oled_FillCircle(uint8_t xc, uint8_t yc, uint8_t r, bool white);
void bsp_oled_DrawProgressBar(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t pct);

/**
 * @brief Affiche l'écran d'accueil avec le logo HAL-95 + texte "HAL 95".
 */
void bsp_oled_DrawBootSplash(void);

/**
 * @brief Dessine l'œil iconique HAL-9000 animé (pulsation du halo).
 * @param phase Compteur d'animation (0..N).
 * @param show_label true pour afficher "HAL 95" dans le coin, false pour l'œil seul (mode HSV).
 */
void bsp_oled_DrawHal9000Eye(uint8_t phase, bool show_label);

/**
 * @brief Dessine une paire d'yeux expressifs qui suivent la direction des moteurs (Vg, Vd).
 * @param vg Vitesse moteur gauche (-100..+100).
 * @param vd Vitesse moteur droit (-100..+100).
 * @param blink true pour afficher les yeux fermés (clignement).
 */
void bsp_oled_DrawAnimatedEyes(int16_t vg, int16_t vd, bool blink);

#endif /* BSP_OLED_H */
