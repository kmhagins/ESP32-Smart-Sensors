#include "nvs_flash.h"
#include "esp_log.h"
#include "ble_gatt_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_pm.h"
#include "thermal_sensor.h"
#include "motion_sensor.h"
#include "door_sensor.h"
#include "light_sensor.h"
#include "pressure_sensor.h"
#include "esp_sleep.h"

// -----[ High-Level Application Configuration ]-----
#define USE_THERMAL_SENSOR 0
#define USE_MOTION_SENSOR 0
#define USE_DOOR_SENSOR 1
#define USE_LIGHT_SENSOR 0
#define USE_PRESSURE_SENSOR 0

// Helper function for diagnosing power management blocks
void pm_monitor_task(void *arg) {
    while (1) {
        esp_pm_dump_locks(stdout);
        vTaskDelay(pdMS_TO_TICKS(5000)); // every 5 seconds
    }
}

void app_main(void) {
    esp_err_t ret;

    /* Initialize NVS */
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Initialize Bluetooth */
    ble_gatt_server_init();

    vTaskDelay(pdMS_TO_TICKS(100));

    /* Configure automatic light sleep */
    esp_pm_config_t pm_config = {
            .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
            .min_freq_mhz = 40, 
            .light_sleep_enable = false // LIGHT SLEEP DISABLED FOR NON-BATTERY USE
    };
    ESP_ERROR_CHECK(esp_pm_configure(&pm_config));
    
    // Light sleep interferes with console output, enable for more readable debugging
    // esp_sleep_enable_uart_wakeup(0); 

    /* Initialize the sensors based on configuration */
    #if USE_THERMAL_SENSOR 
        thermal_sensor_init();
    #endif

    #if USE_MOTION_SENSOR
        motion_sensor_init();
    #endif

    #if USE_DOOR_SENSOR
        door_sensor_init();
    #endif

    #if USE_LIGHT_SENSOR
        light_sensor_init();
    #endif

    #if USE_PRESSURE_SENSOR
        pressure_sensor_init();
    #endif

    ESP_LOGI("MAIN", "Initialization complete. Sensor tasks are running.");

    // Monitor Power Management Blocks
    // xTaskCreate(pm_monitor_task, "pm_monitor", 2048, NULL, 1, NULL);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000)); // Delay for 10 seconds
    }
}