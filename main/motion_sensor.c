#include "motion_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "ble_gatt_server.h"

// -----[ Motion Sensor Specific Defines & Globals ]-----
#define PIR_SENSOR_PIN GPIO_NUM_3
#define COOLDOWN_DURATION_SEC 60
#define ISR_DEBOUNCE_MS 2500

static const char *TAG2 = "PIR_MOTION_SENSOR";
static xQueueHandle gpio_evt_queue = NULL;
static esp_timer_handle_t cooldown_timer;
static volatile uint64_t last_interrupt_time = 0;

// --- ISR Handler ---
static void IRAM_ATTR pir_sensor_isr_handler(void *arg) {
    uint64_t current_time = esp_timer_get_time();
    if ((current_time - last_interrupt_time) > (ISR_DEBOUNCE_MS * 1000)) {
        gpio_intr_disable(PIR_SENSOR_PIN);
        gpio_wakeup_disable(PIR_SENSOR_PIN);
        uint32_t gpio_num = (uint32_t) arg;
        xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
        last_interrupt_time = current_time;
    }
}

// --- Timer Callback ---
// This function runs AFTER 60 seconds of cool-down.
static void cooldown_timer_callback(void *arg) {
    ESP_LOGI(TAG2, "Cool-down finished. Re-arming motion sensor.");
    // Re-enable interrupt and wakeup, making the sensor active again
    gpio_intr_enable(PIR_SENSOR_PIN);
    gpio_wakeup_enable(PIR_SENSOR_PIN, GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup();
}

// --- Motion Task ---
// This task wakes on an interrupt, sends the burst, and starts the timer.
static void pir_motion_task(void *arg) {
    uint32_t io_num;
    while (1) {
        // Sleep here, waiting for a message from the ISR
        if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY)) {
            
            // --- Motion Detected! ---
            ESP_LOGI(TAG2, "Motion detected!");
            
            // 1. Send the BLE burst
            ble_update_sensor_data(1); 
            
            // 2. Disable the interrupt (start cooldown)
            ESP_LOGI(TAG2, "Starting 60 second cooldown...");

            // 3. Start 60 second one-shot timer
            esp_timer_start_once(cooldown_timer, COOLDOWN_DURATION_SEC * 1000 * 1000);
            
            // The task loops back and sleeps on xQueueReceive,
            // allowing the system to go back into light sleep.
        }
    }
}

// --- Init Function ---
void motion_sensor_init(void) {
    // 1. Configure the 60-second one-shot timer
    const esp_timer_create_args_t timer_args = {
        .callback = &cooldown_timer_callback,
        .name = "motion_cooldown"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &cooldown_timer));

    // 2. Configure the GPIO pin
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_HIGH_LEVEL, // Wake on HIGH level
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PIR_SENSOR_PIN),
        .pull_down_en = GPIO_PULLDOWN_ENABLE, // Use internal pull-down
        .pull_up_en = GPIO_PULLUP_DISABLE, 
    };
    gpio_config(&io_conf);
    gpio_wakeup_enable(PIR_SENSOR_PIN, GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup();

    // 3. Create the queue and task
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
        xTaskCreate(pir_motion_task, "pir_motion_task", 2048, NULL, 4, NULL);

    // 4. Install the ISR
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIR_SENSOR_PIN, pir_sensor_isr_handler, (void *)PIR_SENSOR_PIN);

    ESP_LOGI(TAG2, "PIR Motion Sensor initialized");
}