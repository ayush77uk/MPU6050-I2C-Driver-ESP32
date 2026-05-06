#pragma once 
#include <stdint.h>
#include "driver/i2c.h"

//I2C bus configuration------------------
#define I2C_MASTER_NUM        I2C_NUM_0
#define I2C_MASTER_SDA_PIN    21
#define I2C_MASTER_SCL_PIN    22
#define I2C_MASTER_FREQ_HZ    400000 //400kHz
#define I2C_MASTER_TIMEOUT_MS 1000

//mpu6050 address
#define MPU6050_ADDR 0x68

// ── Register addresses (from MPU6050 register map datasheet) ───────
#define MPU6050_REG_WHO_AM_I       0x75
#define MPU6050_REG_PWR_MGMT_1     0x6B
#define MPU6050_REG_ACCEL_CONFIG   0x1C
#define MPU6050_REG_GYRO_CONFIG    0x1B
#define MPU6050_REG_ACCEL_XOUT_H   0x3B  // 6 bytes: XH,XL,YH,YL,ZH,ZL

// ── Sensitivity (datasheet Table 1, default ±2g / ±250°/s) ────────
#define ACCEL_SENSITIVITY     16384.0f    // LSB per g
#define GYRO_SENSITIVITY      131.0f      // LSB per °/s

// ── Output data struct ─────────────────────────────────────────────
typedef struct {
    float accel_x, accel_y, accel_z;   // unit: g
    float gyro_x,  gyro_y,  gyro_z;    // unit: °/s
} mpu6050_data_t;

// ── Function declarations ──────────────────────────────────────────
esp_err_t mpu6050_i2c_init(void);
esp_err_t mpu6050_init(void);
esp_err_t mpu6050_read(mpu6050_data_t *out);