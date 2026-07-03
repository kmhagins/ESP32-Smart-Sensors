/*
 * TSL2591 Polling Light Sensor Module
 *
 * Logic:
 * 1. Set a new baseline.
 * 2. Poll every POLL_INTERVAL_MS seconds.
 * 3. Break if event threshold is crossed -> BLE Burst + Cooldown.
 * 4. Break if RECALIBRATE_INTERVAL_MS elapsed -> Recalibrate Baseline silently.
 */

#include "light_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "ble_gatt_server.h"
#include <math.h>
#include "driver/i2c.h"

// --- TSL2591 Specifics ---
#define I2C_MASTER_SCL_IO           2    
#define I2C_MASTER_SDA_IO           1
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_FREQ_HZ          100000
#define TSL2591_ADDRESS             0x29 

// Registers
#define TSL2591_COMMAND_BIT         0xA0
#define TSL2591_REGISTER_ENABLE     0x00
#define TSL2591_REGISTER_CONFIG     0x01
#define TSL2591_REGISTER_C0DATAL    0x14

// Values
#define TSL2591_ENABLE_POWERON      0x01
#define TSL2591_ENABLE_AEN          0x02

// Timing & Thresholds
#define POLL_INTERVAL_MS            1000
#define COOLDOWN_INTERVAL_MS        60000   // 1 minute
#define RECALIBRATE_INTERVAL_MS     600000  // 10 minutes

static const char *TAG = "LIGHT_POLLING";

// --- I2C Helpers (from original code) ---
static void i2c_master_init_internal() {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

static esp_err_t tsl2591_write_register(uint8_t reg, uint8_t value) {
    uint8_t data[2] = { (TSL2591_COMMAND_BIT | reg), value };
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (TSL2591_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write(cmd, data, 2, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

static uint16_t tsl2591_read_channel0() {
    uint8_t data_low = 0, data_high = 0;
    
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (TSL2591_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, (TSL2591_COMMAND_BIT | TSL2591_REGISTER_C0DATAL), true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (TSL2591_ADDRESS << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &data_low, I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, &data_high, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    return (data_high << 8) | data_low;
}

// --- Main Task ---
static void light_sensor_task(void *arg) {
    while (1) {
        // --- 1. SET BASELINE ---
        ESP_LOGI(TAG, "Establishing new baseline...");
        
        // Let sensor settle for a moment before reading baseline
        vTaskDelay(pdMS_TO_TICKS(500)); 
        
        uint16_t baseline_lux = tsl2591_read_channel0();
        
        /*
            IDEA FOR FUTURE IMPROVEMENT:
            Add trimpot input at ADC and use to adjust threshold sensitivity 
        */
        
        // Calculate trigger threshold (e.g., 50% increase)
        uint16_t high_thresh = baseline_lux + (baseline_lux / 2); 
        uint16_t low_thresh = baseline_lux - (baseline_lux / 2);
        if (high_thresh < 100) high_thresh = 100; // Minimum floor

        ESP_LOGI(TAG, "Baseline: %u, Low Thresh: %u, High Thresh: %u", baseline_lux, low_thresh, high_thresh);

        // Record the time we started this cycle
        TickType_t loop_start_ticks = xTaskGetTickCount();
        const TickType_t max_loop_duration_ticks = pdMS_TO_TICKS(RECALIBRATE_INTERVAL_MS);

        // --- 2. INNER POLLING LOOP ---
        while (1) {
            uint16_t current_lux = tsl2591_read_channel0();

            // EVENT CHECK: Did the light level cross the threshold?
            if (current_lux > high_thresh || current_lux < low_thresh) {
                ESP_LOGI(TAG, "Light event! Baseline: %u, Current: %u. Sending alert.", baseline_lux, current_lux);
                
                // Send '1' to indicate an event occurred
                ble_update_sensor_data(1);
                
                // --- 3. EVENT COOLDOWN ---
                ESP_LOGI(TAG, "Starting cool-down...");
                vTaskDelay(pdMS_TO_TICKS(COOLDOWN_INTERVAL_MS));
                ESP_LOGI(TAG, "Cool-down finished. Resetting baseline...");

                // Break out of the inner loop to go back to the outer loop (Step 1)
                break; 
            }

            // TIMEOUT CHECK
            if ((xTaskGetTickCount() - loop_start_ticks) >= max_loop_duration_ticks) {
                ESP_LOGI(TAG, "10 minutes elapsed. Breaking to recalibrate baseline...");
                // Break out of the inner loop to quietly reset the baseline (Step 1)
                break;
            }

            // Wait before polling again
            vTaskDelay(pdMS_TO_TICKS(POLL_INTERVAL_MS));
        }
    }
}

// --- Initialization ---
void light_sensor_init(void) {
    // 1. Initialize I2C Driver
    i2c_master_init_internal();
    ESP_LOGI(TAG, "I2C master driver initialized");

    // 2. Configure TSL2591 Sensor
    tsl2591_write_register(TSL2591_REGISTER_ENABLE, 
                           TSL2591_ENABLE_POWERON | TSL2591_ENABLE_AEN);
    
    // Medium Gain (0x10)
    tsl2591_write_register(TSL2591_REGISTER_CONFIG, 0x10); 

    // 3. Start Polling Task
    xTaskCreate(light_sensor_task, "light_sensor_task", 4096, NULL, 5, NULL);
}
