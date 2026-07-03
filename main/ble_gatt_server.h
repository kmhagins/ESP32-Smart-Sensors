#include <stdint.h>
#ifndef BLE_GATT_SERVER_H
#define BLE_GATT_SERVER_H

/**
 * @brief Initializes the NimBLE stack for advertising.
 */
void ble_gatt_server_init(void);

/**
 * @brief Triggers a BLE advertising burst with new sensor data.
 * @param new_value
 */
void ble_update_sensor_data(uint8_t new_value);

#endif // BLE_GATT_SERVER_H