#ifndef NEO_V1_BSP_BSP_TOF_H_
#define NEO_V1_BSP_BSP_TOF_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    BSP_TOF_OK = 0,
    BSP_TOF_ERROR,
    BSP_TOF_TIMEOUT,
    BSP_TOF_OUT_OF_RANGE,
} bsp_tof_status_t;

/* Add an ID to map the struct to the correct hardware sensor */
typedef enum {
    TOF_ID_1 = 0,
    TOF_ID_2
} tof_id_t;

typedef struct {
    tof_id_t id;             /* Identifies if this is TOF 1 or TOF 2 */
    uint8_t direction;
    uint16_t proximity_val;  /* Distance in mm */
    bsp_tof_status_t status; /* Stores the latest read status */
} tof_t;

bsp_tof_status_t bsp_tof_Init(void);

/* Now takes the struct directly and updates its internal values */
bsp_tof_status_t bsp_tof_GetDistance(tof_t *p_tof);

#endif /* NEO_V1_BSP_BSP_TOF_H_ */
