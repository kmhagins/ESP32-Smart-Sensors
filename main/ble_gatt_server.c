/*
 * NimBLE-based BLE Server (Advertisement-Only, Non-blocking)
 */

#include "ble_gatt_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "esp_nimble_hci.h"   
#include "host/ble_gap.h"        

#define TAG "BLE_GATT_SERVER"

// --- Burst Logic Variables ---
#define BURST_ADVERTISING_DURATION_MS 1000  // 1.0 sec
static bool is_advertising = false;

// --- 30-byte advertising packet ---
#define SENSOR_DATA_ADV_INDEX 29 // The last byte of the advertising data
static uint8_t raw_adv_data[] = {
    0x02, 0x01, 0x06,             // Flags
    0x02, 0x0a, 0xeb,             // TX Power
    0x03, 0x03, 0xFF, 0x00,       // Service UUID
    0x0d, 0x09, 'E', 'S', 'P', '_', 'R', 'E', 'C', '_', 'D','A', 'T', 'A', // Name
    0x05, 0xFF, 0x01, 0x00, 0x00, 0x00 // Manufacturer Data
};

static void start_adv_burst(void);
static int ble_gap_event(struct ble_gap_event *event, void *arg);

// --- BLE stack ready callback ---
static void on_sync(void) {
    ESP_LOGI(TAG, "NimBLE stack synced. Waiting for sensor events...");
}

// --- BLE reset event callback ---
static void ble_on_reset(int reason) {
    ESP_LOGE(TAG, "Resetting state; reason=%d", reason);
}

// --- NimBLE host FreeRTOS task ---
static void ble_host_task(void *param) {
    ESP_LOGI(TAG, "Starting NimBLE Host Task");
    
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// --- Initialization ---
void ble_gatt_server_init(void) {
       
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE("BLE_INIT", "nimble_port_init() failed: %s", esp_err_to_name(ret));
        return;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = ble_on_reset;

    ble_svc_gap_init();
    ble_svc_gap_device_name_set("ESP32 Server");

    // Start the NimBLE host in its own FreeRTOS task
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "BLE GATT Server initialized (advertisement-only mode).");
}

// --- BLE Advertising Event Handler ---
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "Advertising burst finished");
        is_advertising = false;
        break;

    default:
        break;
    }
    return 0;
}

// --- Burst Advertising ---
static void start_adv_burst(void) {
    /*
        Current is_advertising logic not implemented well.
        Commented out and needs adjustment.
        Only relevant for door sensor, all other sensors feature a cooldown period
        preventing overlapping calls for advertisement. 
    */
    
    // if (is_advertising) return; // Already advertising

    is_advertising = true;
    ESP_LOGI(TAG, "Sensor event: Starting advertising burst!");

    // Stop any existing advertising just in case (good practice)
    // ble_gap_adv_stop();

    // Set new advertisement data
    int rc = ble_gap_adv_set_data(raw_adv_data, sizeof(raw_adv_data));
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set adv data; rc=%d", rc);
        is_advertising = false;
        return;
    }

    // Configure advertising parameters
    struct ble_gap_adv_params adv_params = {
        .conn_mode = BLE_GAP_CONN_MODE_NON, // Non-connectable
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
        .itvl_min = 0x20, // 20ms
        .itvl_max = 0x40, // 40ms
    };

    // --- Start advertising with the native duration ---
    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BURST_ADVERTISING_DURATION_MS,
                           &adv_params, ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error starting advertising; rc=%d", rc);
        is_advertising = false;
        return;
    }

    ESP_LOGI(TAG, "Advertising burst started (will run for %d ms)", BURST_ADVERTISING_DURATION_MS);
}

// --- Public Update Function (trigger bursts) ---
void ble_update_sensor_data(uint8_t new_value) {
    raw_adv_data[SENSOR_DATA_ADV_INDEX] = new_value;
    start_adv_burst();
}
