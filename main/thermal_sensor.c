#include "thermal_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>
#include "ble_gatt_server.h"
#include <stdint.h> 

// -----[ Thermal Sensor Specific Defines & Globals ]-----
#define I2C_MASTER_SCL_IO 2
#define I2C_MASTER_SDA_IO 1
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 100000
#define AMG8833_ADDRESS 0x69
#define TEMP_CHANGE_THRESHOLD 3.0
#define PIXEL_CHANGE_THRESHOLD 5 
#define BASELINE_UPDATE_INTERVAL_MS (3 * 60 * 1000)
#define BASELINE_COLLECTION_TIME_MS 10000
#define COOLDOWN_DURATION_MS 60000


static const char *TAG = "AMG8833";
static SemaphoreHandle_t baseline_mutex;
static float base_temperature_profile[64] = {0};
static bool baseline_established = false;

//I2C configuration for the ESP32-C3
static void i2c_master_init_internal() {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

//Function to configure the thermal sensor with I2C
esp_err_t amg8833_read_pixels(uint8_t *data, size_t length) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (AMG8833_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0x80, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (AMG8833_ADDRESS << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, length, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

// Function to periodically get a baseline temperature profile reading
void collect_baseline_temperature() {
    uint8_t pixels[128]; // Buffer for raw pixel data
    int64_t start_time = esp_timer_get_time() / 1000; // Start time in ms
    int sample_count = 0;

    memset(base_temperature_profile, 0, sizeof(base_temperature_profile));

    ESP_LOGI(TAG, "Collecting baseline temperature profile...");

    while ((esp_timer_get_time() / 1000 - start_time) < BASELINE_COLLECTION_TIME_MS) {
        if (amg8833_read_pixels(pixels, sizeof(pixels)) == ESP_OK) {
            for (int i = 0; i < 64; i++) {
                uint16_t temp_raw = pixels[2 * i] | (pixels[2 * i + 1] << 8);
                float temp_celsius = temp_raw * 0.25;
                base_temperature_profile[i] += temp_celsius; // Sum for averaging
            }
            sample_count++;
        }
        vTaskDelay(pdMS_TO_TICKS(300)); // 300ms delay between samples
    }

    // Compute the average baseline temperatures
    for (int i = 0; i < 64; i++) {
        base_temperature_profile[i] /= sample_count;
    }

    // Print the baseline profile as an 8x8 grid
    ESP_LOGI(TAG, "Baseline temperature profile established:");
    
    /*char output[1024] = "";
    char temp_str[16];

    for (int i = 0; i < 64; i++) {
        snprintf(temp_str, sizeof(temp_str), "%.2f°C ", base_temperature_profile[i]);
        strcat(output, temp_str);

        if ((i + 1) % 8 == 0) {
            strcat(output, "\n");
        }
    }

    ESP_LOGI(TAG, "\n%s", output);*/

    baseline_established = true;
}

// Function to know when to call the baseline collection
void update_baseline_task(void *arg) {
    while (1) {
        ESP_LOGI(TAG, "Waiting %d ms before next update...", BASELINE_UPDATE_INTERVAL_MS);
        vTaskDelay(pdMS_TO_TICKS(BASELINE_UPDATE_INTERVAL_MS));

        if (xSemaphoreTake(baseline_mutex, portMAX_DELAY)) {
            ESP_LOGI(TAG, "Starting baseline temperature update...");
            collect_baseline_temperature();
            xSemaphoreGive(baseline_mutex);
        }
    }
}

// Function to capture thermal data and process it
void scan_for_heat() {
    uint8_t pixels[128];  // Buffer for new sensor data
    int64_t test_start_time = esp_timer_get_time() / 1000; // Capture test start time
    int64_t current_time;

    /*if (TESTING_DATA_CAPTURE_MODE && USE_THERMAL_CAMERA) {
        ESP_LOGI(TAG, "=== TEST MODE ENABLED ===");
        ESP_LOGI(TAG, "Test Name: Thermal Sensor Test");
        ESP_LOGI(TAG, "Test Start Time: %lld ms", test_start_time);
        ESP_LOGI(TAG, "Test Description: Scanning expected at ~3.33Hz (every .33s), distance = 1 foot");
    }*/

    while (1) {
        current_time = esp_timer_get_time() / 1000; // Get current time in ms

        /* Stop test if duration exceeds 60 seconds
        if (TESTING_DATA_CAPTURE_MODE && (current_time - test_start_time) >= TEST_DURATION_TS) {
            ESP_LOGI(TAG, "Test completed. Total duration: %lld ms", current_time - test_start_time);
            vTaskDelete(NULL);
        }*/

        if (!baseline_established) {
            collect_baseline_temperature(); // Ensure baseline is collected first
        }

        if (amg8833_read_pixels(pixels, sizeof(pixels)) == ESP_OK) {
            int pixels_changed = 0;
            float current_temperatures[64];
            char output_baseline[1024] = "";
            char output_current[1024] = ""; 
            char temp_str[16];

            if (xSemaphoreTake(baseline_mutex, portMAX_DELAY)) {
                for (int i = 0; i < 64; i++) {
                    uint16_t temp_raw = pixels[2 * i] | (pixels[2 * i + 1] << 8);
                    current_temperatures[i] = temp_raw * 0.25;
            
                    float temp_delta = current_temperatures[i] - base_temperature_profile[i];
                    if (temp_delta > TEMP_CHANGE_THRESHOLD) {
                        pixels_changed++;
                    }
                    
                    /* snprintf(temp_str, sizeof(temp_str), "%.2f°C ", base_temperature_profile[i]);
                    strcat(output_baseline, temp_str);
            
                    snprintf(temp_str, sizeof(temp_str), "%.2f°C ", current_temperatures[i]);
                    strcat(output_current, temp_str);
            
                    if ((i + 1) % 8 == 0) {
                        strcat(output_baseline, "\n");
                        strcat(output_current, "\n");
                    } */
                }
                xSemaphoreGive(baseline_mutex);
            }

            int64_t timestamp = esp_timer_get_time() / 1000;  // Get timestamp
            ESP_LOGI(TAG, "Pixels changed: %d | Timestamp: %lld ms", pixels_changed, timestamp);

            // If significant temperature changes are detected, print baseline & current scans
            if (pixels_changed >= PIXEL_CHANGE_THRESHOLD) {
                int64_t timestamp = esp_timer_get_time() / 1000;  // Get timestamp
                ESP_LOGI(TAG, "Significant temperature change detected!");
                ESP_LOGI(TAG, "Pixels changed: %d | Timestamp: %lld ms", pixels_changed, timestamp);
                /* ESP_LOGI(TAG, "Baseline Profile:");
                ESP_LOGI(TAG, "\n%s", output_baseline);
                ESP_LOGI(TAG, "Current Frame:");
                ESP_LOGI(TAG, "\n%s", output_current); 
                ESP_LOGI(TAG, "Delta from Baseline:");

                char output_delta[1024] = "";
                char delta_str[16];

                for (int i = 0; i < 64; i++) {
                    float delta = current_temperatures[i] - base_temperature_profile[i];
                    snprintf(delta_str, sizeof(delta_str), "%+.2f ", delta);
                    strcat(output_delta, delta_str);
                    if ((i + 1) % 8 == 0) {
                        strcat(output_delta, "\n");
                    }
                }
                ESP_LOGI(TAG, "\n%s", output_delta); */
                ESP_LOGI(TAG, "Sending BLE update...");
                uint8_t adv_val = (pixels_changed > 255) ? 255 : (uint8_t)pixels_changed;
                ble_update_sensor_data(adv_val); 
                vTaskDelay(pdMS_TO_TICKS(COOLDOWN_DURATION_MS)); 
            }
        } else {
            ESP_LOGE(TAG, "Failed to read from AMG8833");
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

void thermal_sensor_init(void) {
    i2c_master_init_internal();
    ESP_LOGI(TAG, "Thermal Camera initialized.");

    baseline_mutex = xSemaphoreCreateMutex();
    if (baseline_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create baseline mutex");
        return;
    }

    xTaskCreate(scan_for_heat, "scan_for_heat", 8192, NULL, 4, NULL);
    xTaskCreate(update_baseline_task, "update_baseline_task", 4096, NULL, 4, NULL);
}