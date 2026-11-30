/*
 * app_bt.h
 *
 * Parseur de commandes Bluetooth/UART2 et émission de télémétrie HAL_95.
 */

#ifndef APP_BT_H_
#define APP_BT_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_bt_init(void);
void app_bt_send_target_mask(uint8_t mask);
void app_bt_send_mission_chrono(const char *prefix);
void app_bt_process_stream(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_BT_H_ */
