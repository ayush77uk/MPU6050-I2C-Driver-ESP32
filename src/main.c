#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050.h"
#include "esp_log.h"

static const char *TAG = "MAIN";

void app_main(void) {

    // Step 1 — start the I2C peripheral
    ESP_ERROR_CHECK(mpu6050_i2c_init());

    // Step 2 — wake and configure the sensor
    ESP_ERROR_CHECK(mpu6050_init());

    // Step 3 — read forever
    mpu6050_data_t data;

    while (1) {
        if (mpu6050_read(&data) == ESP_OK) {
            ESP_LOGI(TAG, "Accel [g]:   X=%.3f  Y=%.3f  Z=%.3f",
                     data.accel_x, data.accel_y, data.accel_z);
            ESP_LOGI(TAG, "Gyro  [d/s]: X=%.3f  Y=%.3f  Z=%.3f",
                     data.gyro_x, data.gyro_y, data.gyro_z);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}