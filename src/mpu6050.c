#include "mpu6050.h"
#include "esp_log.h"

static const char* TAG = "MPU6050";

//writing one byte to register
static esp_err_t i2c_reg_write(uint8_t reg, uint8_t data){
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return ret;
}

//reading multiple bytes
static esp_err_t i2c_reg_read(uint8_t reg, uint8_t* buf, size_t len){
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1)|I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR<<1)| I2C_MASTER_READ, true);
    i2c_master_read(cmd, buf, len, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return ret;
}


// ── Configure the I2C peripheral ───────────────────────────────────
esp_err_t mpu6050_i2c_init(void) {
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = I2C_MASTER_SDA_PIN,
        .scl_io_num       = I2C_MASTER_SCL_PIN,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    return i2c_driver_install(I2C_MASTER_NUM, I2C_MODE_MASTER, 0, 0, 0);
}

// ── Wake and configure the sensor ─────────────────────────────────
esp_err_t mpu6050_init(void) {
    uint8_t who_am_i = 0;

    ESP_ERROR_CHECK(i2c_reg_read(MPU6050_REG_WHO_AM_I, &who_am_i, 1));
    if (who_am_i != 0x68) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: got 0x%02X, expected 0x68", who_am_i);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "MPU6050 found (WHO_AM_I=0x%02X)", who_am_i);

    ESP_ERROR_CHECK(i2c_reg_write(MPU6050_REG_PWR_MGMT_1,  0x00));
    ESP_ERROR_CHECK(i2c_reg_write(MPU6050_REG_ACCEL_CONFIG, 0x00));
    ESP_ERROR_CHECK(i2c_reg_write(MPU6050_REG_GYRO_CONFIG,  0x00));

    ESP_LOGI(TAG, "MPU6050 initialised");
    return ESP_OK;
}

// ── Read all axes and convert to real units ────────────────────────
esp_err_t mpu6050_read(mpu6050_data_t *out) {
    uint8_t raw[14];
    ESP_ERROR_CHECK(i2c_reg_read(MPU6050_REG_ACCEL_XOUT_H, raw, 14));

    int16_t ax = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4]  << 8) | raw[5]);
    int16_t gx = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    out->accel_x = ax / ACCEL_SENSITIVITY;
    out->accel_y = ay / ACCEL_SENSITIVITY;
    out->accel_z = az / ACCEL_SENSITIVITY;
    out->gyro_x  = gx / GYRO_SENSITIVITY;
    out->gyro_y  = gy / GYRO_SENSITIVITY;
    out->gyro_z  = gz / GYRO_SENSITIVITY;

    return ESP_OK;
}