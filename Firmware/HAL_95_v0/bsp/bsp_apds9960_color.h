/*
 * bsp_apds9960_color.h
 *
 * Driver BSP pour le capteur de couleur et de proximité APDS-9960 de HAL_95.
 * Connecté sur le bus partagé I2C1 (adresse 0x39 / 8-bit 0x72).
 * Broche d'interruption matérielle : PB5 (COLOR_INT).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune dépendance matérielle STM32 / HAL exposée dans ce header
 * - Exécution 100% non-bloquante, zéro allocation dynamique
 */

#ifndef BSP_APDS9960_COLOR_H_
#define BSP_APDS9960_COLOR_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Classification de la couleur dominante détectée
 */
typedef enum {
    COLOR_UNKNOWN = 0,
    COLOR_RED     = 1,
    COLOR_GREEN   = 2,
    COLOR_BLUE    = 3,
    COLOR_WHITE   = 4
} detected_color_t;

/**
 * @brief Données brutes et calculées du capteur de couleur / proximité
 */
typedef struct {
    uint16_t         red;
    uint16_t         green;
    uint16_t         blue;
    uint16_t         clear;
    uint16_t         proximity;
    detected_color_t color;
    bool             data_valid;
} color_sensor_data_t;

/**
 * @brief Initialise le capteur APDS9960 sur I2C1 (active détection couleur et proximité).
 * @return true si le capteur a répondu avec l'ID valide (0xAB).
 */
bool bsp_color_Init(void);
bool bsp_color_IsReady(void);

/**
 * @brief Tâche de fond périodique non-bloquante pour lire les données RGBC et proximité.
 *        À appeler dans while(1).
 */
void bsp_color_Process(void);

/**
 * @brief Retourne la couleur dominante actuellement détectée.
 */
detected_color_t bsp_color_GetColor(void);

/**
 * @brief Retourne le nom textuel de la couleur ("ROUGE", "VERT", "BLEU", "BLANC", "INCONNU").
 */
const char* bsp_color_GetColorName(detected_color_t col);

/**
 * @brief Récupère une copie complète des données courantes du capteur.
 */
void bsp_color_GetData(color_sensor_data_t *data);

/**
 * @brief Retourne la valeur de proximité (0 à 255, plus la valeur est élevée plus l'objet est proche).
 */
uint16_t bsp_color_GetProximity(void);

/**
 * @brief Classifie une couleur à partir de composantes RGB brutes (normalisation et seuils).
 */
detected_color_t bsp_color_ClassifyRGB(uint16_t r, uint16_t g, uint16_t b, uint16_t c);

/**
 * @brief Spectrométrie différentielle : classifie la couleur en soustrayant le bruit ambiant (LEDs OFF)
 *        du signal éclairé (LEDs ON). Élimine 100% de la lumière parasite de la salle.
 */
detected_color_t bsp_color_ClassifyDifferential(uint16_t r_on, uint16_t g_on, uint16_t b_on, uint16_t c_on,
                                                uint16_t r_off, uint16_t g_off, uint16_t b_off, uint16_t c_off);

/**
 * @brief Lecture directe des registres RGBC et Proximité sans attendre le cycle de polling.
 */
bool bsp_color_ReadRawDirect(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint16_t *prox);

/**
 * @brief Affiche l'état du capteur couleur / proximité sur la console ST-LINK (USART3).
 */
void bsp_color_PrintStatus(void);

#endif /* BSP_APDS9960_COLOR_H_ */
