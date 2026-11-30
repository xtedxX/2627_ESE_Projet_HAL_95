/*
 * bsp_apds9960_color.c
 *
 * Implémentation du driver BSP APDS-9960 pour HAL_95 sur I2C1.
 * Nettoyé de toute dépendance vers hlpuart1 et adapté pour exécution non-bloquante.
 */

#include "bsp_apds9960_color.h"
#include "bsp_esp32_bt.h"
#include "main.h"
#include <stdio.h>

#define printf(...) ((void)0)

extern I2C_HandleTypeDef hi2c1;

#define APDS9960_I2C_ADDR       (0x39 << 1) /* 0x72 en adresse 8 bits STM32 */

/* Registres APDS-9960 */
#define APDS9960_REG_ENABLE     0x80
#define APDS9960_REG_ATIME      0x81
#define APDS9960_REG_WTIME      0x83
#define APDS9960_REG_CONTROL    0x8F
#define APDS9960_REG_CONFIG2    0x90
#define APDS9960_REG_ID         0x92
#define APDS9960_REG_STATUS     0x93
#define APDS9960_REG_CDATAL     0x94
#define APDS9960_REG_PDATA      0x9C
#define APDS9960_REG_AICLEAR    0xE7

/* Bits du registre ENABLE */
#define APDS9960_PON            (1 << 0) /* Power ON */
#define APDS9960_AEN            (1 << 1) /* Color / ALS Enable */
#define APDS9960_PEN            (1 << 2) /* Proximity Enable */
#define APDS9960_WEN            (1 << 3) /* Wait Timer Enable */

/* Bits du registre STATUS */
#define APDS9960_AVALID         (1 << 0) /* Color Data Valid */
#define APDS9960_PVALID         (1 << 1) /* Proximity Data Valid */

static color_sensor_data_t s_color_data    = {0};
static bool                s_is_ready      = false;

static void prv_write8(uint8_t reg, uint8_t val) {
    HAL_I2C_Mem_Write(&hi2c1, APDS9960_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 50);
}

static uint8_t prv_read8(uint8_t reg) {
    uint8_t val = 0;
    HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 50);
    return val;
}

static detected_color_t prv_classify_color(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
    /* Si la luminosité globale est trop faible, impossible de discriminer avec certitude */
    if (c < 25U) {
        return COLOR_UNKNOWN;
    }

    /* 1. Normalisation spectrale équilibrée :
     * Léger ajustement de gain pour compenser la sensibilité relative des photodiodes
     * sous éclairage LED NeoPixel / lumière ambiante sans pénaliser le bleu. */
    uint32_t r_norm = (uint32_t)r;
    uint32_t g_norm = ((uint32_t)g * 11U) / 10U; /* +10% sur Vert */
    uint32_t b_norm = (uint32_t)b;               /* Pas d'atténuation artificielle sur Bleu */

    uint32_t sum = r_norm + g_norm + b_norm;
    if (sum < 30U) {
        return COLOR_UNKNOWN;
    }

    /* Coordonnées de chromaticité en pourcentages relatifs (0 à 100%) */
    uint32_t r_pct = (r_norm * 100U) / sum;
    uint32_t g_pct = (g_norm * 100U) / sum;
    uint32_t b_pct = (b_norm * 100U) / sum;

    /* 2. Filtrage des reflets spéculaires métalliques (Saturation / Chroma) :
     * Un reflet métallique pur ou surface neutre présente une chromaticité équilibrée. */
    uint32_t max_val = r_pct;
    if (g_pct > max_val) max_val = g_pct;
    if (b_pct > max_val) max_val = b_pct;

    uint32_t min_val = r_pct;
    if (g_pct < min_val) min_val = g_pct;
    if (b_pct < min_val) min_val = b_pct;

    uint32_t chroma = max_val - min_val;

    /* Reflet métallique / Surface neutre / Blanc : chroma très faible ou équilibre parfait */
    if (chroma <= 9U || (r_pct >= 29U && r_pct <= 37U &&
                         g_pct >= 29U && g_pct <= 37U &&
                         b_pct >= 29U && b_pct <= 37U)) {
        return COLOR_WHITE;
    }

    /* 3. Détection ROUGE :
     * La peinture rouge absorbe fortement le vert.
     * Le ROUGE domine nettement le vert et dépasse le bleu. */
    if (r_pct >= 38U && r_pct > (g_pct + 8U) && (r_pct > b_pct || r_pct >= (b_pct - 2U))) {
        if (g_pct <= 28U) {
            return COLOR_RED;
        }
    }

    /* 4. Détection VERT :
     * La peinture verte absorbe le rouge (rouge <= 28%).
     * Le vert domine nettement le rouge (> +8%) et dépasse le bleu. */
    if (g_pct >= 36U && g_pct > (r_pct + 8U) && g_pct >= (b_pct - 2U)) {
        if (r_pct <= 28U) {
            return COLOR_GREEN;
        }
    }

    /* 5. Détection BLEU :
     * Sur une canette bleue, le bleu domine nettement le rouge et dépasse le vert.
     * La peinture absorbe le rouge (r_pct <= 30%). */
    if (b_pct >= 37U && b_pct > (r_pct + 7U) && b_pct >= g_pct) {
        if (r_pct <= 30U && g_pct <= 37U) {
            return COLOR_BLUE;
        }
    }

    return COLOR_UNKNOWN;
}

bool bsp_color_Init(void) {
    /* 1. Vérification ID composant (doit valoir 0xAB) */
    uint8_t id = prv_read8(APDS9960_REG_ID);
    if (id != 0xAB) {
        s_is_ready = false;
        return false;
    }

    /* 2. Désactivation pour configuration */
    prv_write8(APDS9960_REG_ENABLE, 0x00);
    HAL_Delay(5);

    /* 3. Temps d'intégration ATIME = 27 ms (valeur = 246) */
    prv_write8(APDS9960_REG_ATIME, 246);

    /* 4. Gain ADC x16 (CONTROL[1:0] = 0x02) et LED Drive 100 mA (bits 7:6 = 0) */
    prv_write8(APDS9960_REG_CONTROL, 0x02);

    /* 5. Boost LED Proximité 100% (CONFIG2[5:4] = 0) */
    prv_write8(APDS9960_REG_CONFIG2, 0x00);

    /* 6. Activation Alimentation + ALS (Couleur) + Proximité */
    prv_write8(APDS9960_REG_ENABLE, APDS9960_PON | APDS9960_AEN | APDS9960_PEN);
    HAL_Delay(10);

    /* Acquitter les interruptions résiduelles */
    uint8_t clear_reg = APDS9960_REG_AICLEAR;
    HAL_I2C_Master_Transmit(&hi2c1, APDS9960_I2C_ADDR, &clear_reg, 1, 50);

    s_is_ready = true;
    return true;
}

bool bsp_color_IsReady(void) {
    return s_is_ready;
}

void bsp_color_Process(void) {
    if (!s_is_ready) {
        return;
    }

    uint8_t status = prv_read8(APDS9960_REG_STATUS);

    /* Lecture couleur si AVALID = 1 */
    if (status & APDS9960_AVALID) {
        uint8_t buf[8];
        if (HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, APDS9960_REG_CDATAL,
                             I2C_MEMADD_SIZE_8BIT, buf, 8, 50) == HAL_OK) {
            s_color_data.clear = (uint16_t)((buf[1] << 8) | buf[0]);
            s_color_data.red   = (uint16_t)((buf[3] << 8) | buf[2]);
            s_color_data.green = (uint16_t)((buf[5] << 8) | buf[4]);
            s_color_data.blue  = (uint16_t)((buf[7] << 8) | buf[6]);

            detected_color_t raw_col = prv_classify_color(s_color_data.red, s_color_data.green,
                                                          s_color_data.blue, s_color_data.clear);
            static detected_color_t s_cand = COLOR_UNKNOWN;
            static uint8_t s_cand_cnt = 0;
            if (raw_col == s_cand) {
                if (++s_cand_cnt >= 2) {
                    s_color_data.color = raw_col;
                }
            } else {
                s_cand = raw_col;
                s_cand_cnt = 1;
            }
            s_color_data.data_valid = true;
        }
    }

    /* Lecture proximité si PVALID = 1 */
    if (status & APDS9960_PVALID) {
        s_color_data.proximity = prv_read8(APDS9960_REG_PDATA);
    }
}

detected_color_t bsp_color_GetColor(void) {
    return s_color_data.color;
}

const char* bsp_color_GetColorName(detected_color_t col) {
    switch (col) {
    case COLOR_RED:   return "ROUGE";
    case COLOR_GREEN: return "VERT";
    case COLOR_BLUE:  return "BLEU";
    case COLOR_WHITE: return "BLANC";
    default:          return "INCONNU";
    }
}

void bsp_color_GetData(color_sensor_data_t *data) {
    if (data != NULL) {
        *data = s_color_data;
    }
}

uint16_t bsp_color_GetProximity(void) {
    return s_color_data.proximity;
}

detected_color_t bsp_color_ClassifyRGB(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
    return prv_classify_color(r, g, b, c);
}

detected_color_t bsp_color_ClassifyDifferential(uint16_t r_on, uint16_t g_on, uint16_t b_on, uint16_t c_on,
                                                uint16_t r_off, uint16_t g_off, uint16_t b_off, uint16_t c_off) {
    int32_t dr = (int32_t)r_on - (int32_t)r_off;
    int32_t dg = (int32_t)g_on - (int32_t)g_off;
    int32_t db = (int32_t)b_on - (int32_t)b_off;
    int32_t dc = (int32_t)c_on - (int32_t)c_off;

    uint16_t delta_r = (dr > 0) ? (uint16_t)dr : 0U;
    uint16_t delta_g = (dg > 0) ? (uint16_t)dg : 0U;
    uint16_t delta_b = (db > 0) ? (uint16_t)db : 0U;
    uint16_t delta_c = (dc > 0) ? (uint16_t)dc : 0U;

    return prv_classify_color(delta_r, delta_g, delta_b, delta_c);
}

bool bsp_color_ReadRawDirect(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint16_t *prox) {
    if (!s_is_ready) {
        return false;
    }
    uint8_t buf[8];
    if (HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, APDS9960_REG_CDATAL,
                         I2C_MEMADD_SIZE_8BIT, buf, 8, 50) != HAL_OK) {
        return false;
    }
    uint16_t clr = (uint16_t)((buf[1] << 8) | buf[0]);
    uint16_t red = (uint16_t)((buf[3] << 8) | buf[2]);
    uint16_t grn = (uint16_t)((buf[5] << 8) | buf[4]);
    uint16_t blu = (uint16_t)((buf[7] << 8) | buf[6]);
    uint8_t  prx = prv_read8(APDS9960_REG_PDATA);

    if (r != NULL) *r = red;
    if (g != NULL) *g = grn;
    if (b != NULL) *b = blu;
    if (c != NULL) *c = clr;
    if (prox != NULL) *prox = (uint16_t)prx;

    s_color_data.clear     = clr;
    s_color_data.red       = red;
    s_color_data.green     = grn;
    s_color_data.blue      = blu;
    s_color_data.proximity = (uint16_t)prx;
    s_color_data.data_valid = true;
    return true;
}

void bsp_color_PrintStatus(void) {
    if (!s_is_ready) {
        printf("[COLOR] Capteur non detecte sur I2C1\r\n");
        return;
    }
    printf("[COLOR] %s | R:%4u G:%4u B:%4u C:%4u | Prox: %3u\r\n",
           bsp_color_GetColorName(s_color_data.color),
           s_color_data.red, s_color_data.green, s_color_data.blue, s_color_data.clear,
           s_color_data.proximity);
}
