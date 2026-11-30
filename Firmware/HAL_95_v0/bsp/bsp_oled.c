#include "bsp_oled.h"
#include "bsp.h"
#include "bsp_oled_logo.h"
#include "sbc_oled/ssd1306.h"
#include "sbc_oled/ssd1306_fonts.h"
#include "i2c.h"

static bool    s_oled_ready   = false;
static bool    s_oled_power   = true;
static uint8_t s_oled_bus_id  = 1;
static uint8_t s_oled_addr_7b = 0x3C;

static bool prv_probe_and_select(void) {
    static const uint8_t addrs[2] = {0x3C, 0x3D};

    /* 1. Priorité au bus I2C1 (bus capteurs ToF/APDS-9960) */
    for (uint8_t i = 0; i < 2; i++) {
        uint8_t addr8 = (uint8_t)(addrs[i] << 1);
        if (HAL_I2C_IsDeviceReady(&hi2c1, addr8, 2, 15) == HAL_OK) {
            ssd1306_SetI2C(&hi2c1, addr8);
            s_oled_bus_id  = 1;
            s_oled_addr_7b = addrs[i];
            return true;
        }
    }

    /* 2. Fallback sur I2C3 (bus alimentation BQ25896/BQ27220) */
    for (uint8_t i = 0; i < 2; i++) {
        uint8_t addr8 = (uint8_t)(addrs[i] << 1);
        if (HAL_I2C_IsDeviceReady(&hi2c3, addr8, 2, 15) == HAL_OK) {
            ssd1306_SetI2C(&hi2c3, addr8);
            s_oled_bus_id  = 3;
            s_oled_addr_7b = addrs[i];
            return true;
        }
    }

    return false;
}

bool bsp_oled_Init(void) {
    if (!prv_probe_and_select()) {
        s_oled_ready = false;
        return false;
    }

    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_UpdateScreen();
    s_oled_ready = true;
    s_oled_power = true;
    return true;
}

bool bsp_oled_IsReady(void) {
    return s_oled_ready;
}

uint8_t bsp_oled_GetAddr7Bit(void) {
    return s_oled_addr_7b;
}

uint8_t bsp_oled_GetBusId(void) {
    return s_oled_bus_id;
}

void bsp_oled_SetPower(bool on) {
    if (!s_oled_ready) {
        return;
    }
    if (bsp_i2c_lock(s_oled_bus_id, 50)) {
        ssd1306_SetDisplayOn(on ? 1U : 0U);
        s_oled_power = on;
        bsp_i2c_unlock(s_oled_bus_id);
    }
}

bool bsp_oled_IsPowerOn(void) {
    return s_oled_power;
}

void bsp_oled_Clear(void) {
    ssd1306_Fill(Black);
}

void bsp_oled_Update(void) {
    if (!s_oled_ready || !s_oled_power) {
        return;
    }
    if (bsp_i2c_lock(s_oled_bus_id, 50)) {
        ssd1306_UpdateScreen();
        bsp_i2c_unlock(s_oled_bus_id);
    }
}

void bsp_oled_DrawText(uint8_t x, uint8_t y, const char *str, bsp_oled_font_t font, bool white) {
    if (str == NULL) {
        return;
    }
    const SSD1306_Font_t *f = &Font_6x8;
    switch (font) {
        case BSP_OLED_FONT_MED:    f = &Font_7x10;  break;
        case BSP_OLED_FONT_LARGE:  f = &Font_11x18; break;
        case BSP_OLED_FONT_XLARGE: f = &Font_16x26; break;
        case BSP_OLED_FONT_SMALL:
        default:                   f = &Font_6x8;   break;
    }
    ssd1306_SetCursor(x, y);
    ssd1306_WriteString((char *)str, *f, white ? White : Black);
}

void bsp_oled_DrawRect(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white) {
    ssd1306_DrawRectangle(x1, y1, x2, y2, white ? White : Black);
}

void bsp_oled_FillRect(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white) {
    ssd1306_FillRectangle(x1, y1, x2, y2, white ? White : Black);
}

void bsp_oled_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, bool white) {
    ssd1306_Line(x1, y1, x2, y2, white ? White : Black);
}

void bsp_oled_DrawCircle(uint8_t xc, uint8_t yc, uint8_t r, bool white) {
    ssd1306_DrawCircle(xc, yc, r, white ? White : Black);
}

void bsp_oled_FillCircle(uint8_t xc, uint8_t yc, uint8_t r, bool white) {
    ssd1306_FillCircle(xc, yc, r, white ? White : Black);
}

void bsp_oled_DrawProgressBar(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t pct) {
    if (pct > 100U) {
        pct = 100U;
    }
    uint8_t x2 = (uint8_t)(x + w - 1U);
    uint8_t y2 = (uint8_t)(y + h - 1U);
    ssd1306_DrawRectangle(x, y, x2, y2, White);
    if (w > 4U && h > 4U && pct > 0U) {
        uint8_t fill_w = (uint8_t)(((uint32_t)(w - 4U) * pct) / 100U);
        if (fill_w > 0U) {
            ssd1306_FillRectangle((uint8_t)(x + 2U), (uint8_t)(y + 2U),
                                  (uint8_t)(x + 1U + fill_w), (uint8_t)(y2 - 2U), White);
        }
    }
}

void bsp_oled_DrawBootSplash(void) {
    bsp_oled_Clear();
    /* Logo HAL-95 (50x58) à gauche */
    ssd1306_DrawBitmap(4, 3, HAL95_LOGO_BITMAP, HAL95_LOGO_WIDTH, HAL95_LOGO_HEIGHT, White);
    /* Texte "HAL 95" à droite */
    bsp_oled_DrawText(64, 6,  "HAL",    BSP_OLED_FONT_XLARGE, true);
    bsp_oled_DrawText(70, 34, "95",     BSP_OLED_FONT_XLARGE, true);
    bsp_oled_DrawLine(62, 31, 122, 31, true);
    bsp_oled_Update();
}

void bsp_oled_DrawHal9000Eye(uint8_t phase, bool show_label) {
    const uint8_t cx = 64;
    const uint8_t cy = 32;
    /* Cadre caméra */
    ssd1306_DrawCircle(cx, cy, 29, White);
    ssd1306_DrawCircle(cx, cy, 27, White);
    /* Halo pulsant */
    uint8_t halo_r = (uint8_t)(18U + (phase % 4U));
    ssd1306_DrawCircle(cx, cy, halo_r, White);
    /* Pupille centrale + reflet */
    ssd1306_FillCircle(cx, cy, 10, White);
    ssd1306_FillCircle(cx, cy, 4, Black);
    ssd1306_DrawPixel((uint8_t)(cx - 4U), (uint8_t)(cy - 4U), Black);
    ssd1306_DrawPixel((uint8_t)(cx - 5U), (uint8_t)(cy - 4U), Black);
    if (show_label) {
        bsp_oled_DrawText(2, 2, "HAL 95", BSP_OLED_FONT_SMALL, true);
    }
}

void bsp_oled_DrawAnimatedEyes(int16_t vg, int16_t vd, bool blink) {
    const uint8_t lx = 38;
    const uint8_t rx = 90;
    const uint8_t cy = 32;

    if (blink) {
        /* Paupières fermées */
        ssd1306_FillRectangle(18, 30, 58, 34, White);
        ssd1306_FillRectangle(70, 30, 110, 34, White);
        return;
    }

    /* Contours des 2 yeux */
    ssd1306_DrawCircle(lx, cy, 20, White);
    ssd1306_DrawCircle(rx, cy, 20, White);

    /* Calcul du regard selon Vg / Vd */
    int8_t dx = 0;
    int8_t dy = 0;
    int16_t diff = (int16_t)(vg - vd);
    int16_t avg  = (int16_t)((vg + vd) / 2);

    if (diff > 15) {
        dx = 7;   /* Tourne à droite */
    } else if (diff < -15) {
        dx = -7;  /* Tourne à gauche */
    }

    if (avg > 15) {
        dy = -4;  /* Avance */
    } else if (avg < -15) {
        dy = 5;   /* Recule */
    }

    /* Pupilles mobiles + reflets */
    ssd1306_FillCircle((uint8_t)(lx + dx), (uint8_t)(cy + dy), 8, White);
    ssd1306_FillCircle((uint8_t)(rx + dx), (uint8_t)(cy + dy), 8, White);
    ssd1306_FillCircle((uint8_t)(lx + dx - 3), (uint8_t)(cy + dy - 3), 2, Black);
    ssd1306_FillCircle((uint8_t)(rx + dx - 3), (uint8_t)(cy + dy - 3), 2, Black);
}
