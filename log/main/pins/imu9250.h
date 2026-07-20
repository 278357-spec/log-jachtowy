// imu9250.h
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "driver/i2c.h"

#define IMU9250_ADDR 0x68
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_WHO_AM_I        0x75

typedef struct {
    float accel_x, accel_y, accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float temp;
} imu9250_data_t;

esp_err_t imu9250_init(i2c_port_t i2c_port);
esp_err_t imu9250_read(i2c_port_t i2c_port, imu9250_data_t *data);
esp_err_t imu9250_who_am_i(i2c_port_t i2c_port, uint8_t *who_am_i);

#ifdef __cplusplus
}
#endif