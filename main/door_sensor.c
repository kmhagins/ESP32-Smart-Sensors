#include "door_sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "ble_gatt_server.h"

#define DOOR_SENSOR_PIN GPIO_NUM_3 // Same pin as motion sensor, use same trace on PCB
#define DEBOUNCE_TIME_MS 50

static const char *TAG = "DOOR_SENSOR";
static xQueueHandle gpio_evt_queue = NULL;
static int last_door_state = -1;

static void configure_door_wakeup(int current_level) {
    // Disable previous wake sources
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
   
    // Wake on the opposite level next time
    gpio_wakeup_enable(DOOR_SENSOR_PIN,
                       (current_level == 1) ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup();

    // Match the interrupt to the same level
    gpio_set_intr_type(DOOR_SENSOR_PIN,
                       (current_level == 1) ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    
    gpio_intr_enable(DOOR_SENSOR_PIN);
}

static void IRAM_ATTR door_sensor_isr_handler(void *arg) {
    static TickType_t last_interrupt_tick = 0;
    TickType_t current_tick = xTaskGetTickCountFromISR();
    if ((current_tick - last_interrupt_tick) > pdMS_TO_TICKS(DEBOUNCE_TIME_MS)) {
        uint32_t gpio_num = (uint32_t) arg;
        gpio_intr_disable(gpio_num);
        xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
        last_interrupt_tick = current_tick;
    }
}

static void door_sensor_task(void *arg) {
    uint32_t io_num;
    while (1) {
        if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY)) {
            int level = gpio_get_level(io_num);  
            if (level != last_door_state) {
                last_door_state = level;
                ble_update_sensor_data(level);
                ESP_LOGI("DOOR_SENSOR", "Door %s", level ? "OPEN" : "CLOSED");
            }
            configure_door_wakeup(level);
        }
    }
}

void door_sensor_init(void) {
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_HIGH_LEVEL,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << DOOR_SENSOR_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io_conf);

    int initial_level = gpio_get_level(DOOR_SENSOR_PIN);
    last_door_state = initial_level;
    configure_door_wakeup(initial_level);

    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));
    xTaskCreate(door_sensor_task, "door_sensor_task", 2048, NULL, 4, NULL);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(DOOR_SENSOR_PIN, door_sensor_isr_handler, (void *)DOOR_SENSOR_PIN);

    ESP_LOGI(TAG, "Door Sensor initialized on GPIO %d", DOOR_SENSOR_PIN);
}