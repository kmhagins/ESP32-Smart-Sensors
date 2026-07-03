# ESP-32-Sensors
This project was built in VS Code using the ESP-IDF extension.
It is developed to run on an ESP32-C3-DevKitM-1 connected to one of five different sensor modules using the "Fall 2025 Update" PCB design.  
-[Motion Sensor](https://www.adafruit.com/product/189)  
-[Thermal Sensor](https://www.adafruit.com/product/3538)  
-[Door Sensor](https://www.adafruit.com/product/375)  
-[Light Sensor](https://www.adafruit.com/product/1980)  
-[Pressure Sensor](https://buyinterlinkelectronics.com/collections/x-ux-force-sensors/products/fsr-ux-408-200mm-length)  

Assembled ESP32 + Sensor units function as non-connectable Bluetooth beacons.
When triggered, sensor data is encoded into the BLE advertising packet and broadcast in a one second burst.

### ble_gatt_server.c  
Fundamental functionality adapted from Fall 2024 team.  
*ble_gatt_server_init(): initializes ESP32 as BLE Gatt Server using NimBLE stack  
*start_adv_burst(): configures and initiates advertising burst, called by ble_update_sensor_data  
*ble_update_sensor_data(new_value): encodes sensor data into final byte of advertising packet and starts burst, called by sensor task  
  
### motion_sensor.c  
Fundamental functionality adapted from Fall 2024 team.  
motion_sensor_init(): configure GPIO input, wake on high, enable pulldown; create sensor task and event queue  
pir_motion_task(): when event received calls ble_update_sensor_data and starts cooldown timer
pir_sensor_isr_handler(): disables sensor pin, adds event to queue   
cooldown_timer_callback(): re-enables sensor pin for wakeup and interrupt  
    
### thermal_sensor.c  
Fundamental functionality adapted from Fall 2024 team.  
amg8833_read_pixels(): reads temperatures from amg8833 array over I2C  
collect_baseline_temperature(): reads amg8833 array, sets thresholds based on TEMP_CHANGE_THRESHOLD  
update_baseline_task(): calls collect_baseline_temperature every BASELINE_UPDATE_INTERVAL_MS  
scan_for_heat(): reads amg8833 array every 300 ms, counts values outside threshold, if PIXEL_CHANGE_THRESHOLD met calls ble_update_sensor_data and initiates delays for COOLDOWN_DURATION_MS  
thermal_sensor_init(): initialize I2C, create mutex for baseline task, create scan for heat task and update baseline task  
  
### door_sensor.c  
door_sensor_init(): configures GPIO input, enable pullup, interrupt and wakeup level; create event queue and door task   
door_sensor_task(): when event received and door status changed, calls ble_update_sensor_data and updates interrupt and wakeup levels  
door_sensor_isr_handler(): sends event to queue after debounce  
configure_door_wakeup(): flips interrupt and wakeup levels  
  
### light_sensor.c  
tsl2591_write_register(): I2C helper function for configuring tsl2591 settings  
tsl2591_read_channel0(): read light level from tsl2591  
light_sensor_task(): outer loop sets threshold levels +/-50% current level; inner loop reads tsl2591 every POLL_INTERVAL_MS, sends BLE update and waits COOLDOWN_INTERVAL_MS if threshold met, else resets thresholds after RECALIBRATE_INTERVAL_MS  
light_sensor_init(): configures I2C, initializes TSL2591 settings, creates light sensor task  
  
### pressure_sensor.c  
pressure_sensor_task(): reads value from ADC1 Channels 1 & 2 every 250 ms, sends BLE update if either value exceeds THRESHOLD and enters cooldown  
pressure_sensor_init(): configures and initializes ADC  

### main.c  
Fundamental functionality adapted from Fall 2024 team.  
Select which sensor by defining USE_***_SENSOR 1. (Only select one sensor at a time.)
app_main(): calls ble_gatt_server_init(), calls ***_sensor_init() depending on which is enabled, enter while(1) loop
