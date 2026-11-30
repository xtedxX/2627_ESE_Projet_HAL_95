/*
 * bsp_tof.h
 *
 * Driver BSP pour les 2 capteurs télémétriques Time-of-Flight VL53L0X de HAL_95.
 * Bus I2C1 partagé (PB8: SCL, PB9: SDA) :
 * - TOF_RIGHT (ToF 1) : XSHUT sur PC12, GPIO1 sur PD2, adresse reprogrammée à 0x30 (8-bit 0x60)
 * - TOF_LEFT  (ToF 2) : XSHUT sur PB3,  GPIO1 sur PB4, adresse par défaut 0x29 (8-bit 0x52)
 *
 * Montés à l'avant du robot inclinés de 20° vers l'extérieur :
 * - ToF Droit : faisceau émetteur vers le haut
 * - ToF Gauche : faisceau émetteur vers le bas
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune dépendance matérielle STM32 exposée
 * - Mesures non-bloquantes en continu
 */

#ifndef BSP_TOF_H_
#define BSP_TOF_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TOF_RIGHT  = 0, /* ToF 1 (Droit)  - XSHUT: PC12, addr 0x30 (8-bit 0x60) */
    TOF_LEFT   = 1, /* ToF 2 (Gauche) - XSHUT: PB3,  addr 0x31 (8-bit 0x62) */
    TOF_CENTER = 2, /* ToF 3 (Centre) - XSHUT: PA7,  addr 0x29 (8-bit 0x52) */
    TOF_COUNT
} tof_id_t;

typedef enum {
    BSP_TOF_OK = 0,
    BSP_TOF_ERROR,
    BSP_TOF_TIMEOUT,
    BSP_TOF_OUT_OF_RANGE
} bsp_tof_status_t;

typedef struct {
    uint16_t         distance_mm; /* Distance mesurée en mm */
    bsp_tof_status_t status;      /* Statut de la dernière mesure */
    bool             valid;       /* true si la mesure est valide et dans la plage */
} tof_sensor_data_t;

/**
 * @brief Initialise les deux capteurs ToF en séquençant les broches XSHUT
 *        pour attribuer une adresse I2C unique au ToF 1 (0x30) et conserver 0x29 pour ToF 2.
 * @return true si au moins un capteur ToF a été initialisé avec succès.
 */
bool bsp_tof_Init(void);

/**
 * @brief Tâche de fond périodique non-bloquante pour lire les distances VL53L0X.
 *        À appeler dans la super-boucle while(1).
 */
void bsp_tof_Process(void);

/**
 * @brief Retourne la dernière distance mesurée en mm pour le ToF demandé.
 */
uint16_t bsp_tof_GetDistance(tof_id_t id);

/**
 * @brief Retourne la distance mesurée par le ToF Droit (mm).
 */
uint16_t bsp_tof_GetDistanceRight(void);

/**
 * @brief Retourne la distance mesurée par le ToF Gauche (mm).
 */
uint16_t bsp_tof_GetDistanceLeft(void);

/**
 * @brief Retourne la distance mesurée par le ToF Centre (mm).
 */
uint16_t bsp_tof_GetDistanceCenter(void);

/**
 * @brief Vérifie si un capteur ToF est initialisé et opérationnel.
 */
bool bsp_tof_IsReady(tof_id_t id);

/**
 * @brief Récupère l'état complet et la validité d'un ToF.
 */
void bsp_tof_GetData(tof_id_t id, tof_sensor_data_t *data);

/**
 * @brief Retourne le compteur monotone de vrais nouveaux échantillons pour un ToF.
 */
uint32_t bsp_tof_GetSampleSeq(tof_id_t id);

/**
 * @brief Affiche l'état des 2 ToF sur la console ST-LINK (USART3).
 */
void bsp_tof_PrintStatus(void);

#endif /* BSP_TOF_H_ */
