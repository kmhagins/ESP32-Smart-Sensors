/*
 * Simple ADC Polling module for testing a pressure sensor.
 * Reads ADC1 Channels 1 and 2 every second and prints the raw values.
 */

#include "pressure_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "hal/adc_types.h"
#include "ble_gatt_server.h"

#define THRESHOLD 2700

static const char *TAG = "PRESSURE_SENSOR";
// We will store the handle for the ADC1 unit
static adc_oneshot_unit_handle_t adc1_handle;

/**
 * @brief Task that polls the ADC channels every second.
 */
static void pressure_sensor_task(void *arg)
{
    while (1)
    {
        int out_raw_ch1;
        int out_raw_ch2;

        // Read data from ADC1_CH1 (GPIO1)
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL_1, &out_raw_ch1));
        
        // Read data from ADC1_CH2 (GPIO2)
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL_2, &out_raw_ch2));

        // Log the raw values (0-4095)
        ESP_LOGI(TAG, "Raw ADC Values -> CH1 (GPIO1): %d  |  CH2 (GPIO2): %d", out_raw_ch1, out_raw_ch2);

        int level = (out_raw_ch1 > THRESHOLD || out_raw_ch2 > THRESHOLD);
        if (level) {
            ESP_LOGI(TAG, "Presence DETECTED");
            ble_update_sensor_data(level);
            // 60 second cooldown after hit
            vTaskDelay(pdMS_TO_TICKS(60000));
        }

        // Wait for 250 ms
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

/**
 * @brief Initializes the ADC and starts the polling task.
 */
void pressure_sensor_init(void)
{
    // --- ADC1 Unit Initialization ---
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE, // We're not using the Ultra-Low-Power co-processor
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    // --- ADC Channel Configuration ---
    // Same config for both channels
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT, // Default (12-bit, 0-4095)
        .atten = ADC_ATTEN_DB_11,         // 11dB attenuation. This allows you to read
                                          // the full voltage range (0 - 3.3V).
    };
    
    // Configure Channel 1
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_1, &config));
    
    // Configure Channel 2
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_2, &config));

    // --- Create polling task ---
    xTaskCreate(pressure_sensor_task, "pressure_sensor_task", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "Pressure sensor initialized (Polling ADC1_CH1 & ADC1_CH2).");
}