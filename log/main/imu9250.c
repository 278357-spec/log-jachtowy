// imu9250.c
#include "imu9250.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

#define ACCEL_SCALE (9.81f / 16384.0f)
#define GYRO_SCALE (1.0f / 131.0f) 
#define TEMP_SCALE (1.0f / 340.0f)
#define TEMP_OFFSET 36.53f

static esp_err_t imu9250_write_reg(i2c_port_t i2c_port, uint8_t reg, uint8_t value) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (IMU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t imu9250_read_regs(i2c_port_t i2c_port, uint8_t reg, uint8_t *data, uint16_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (IMU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (IMU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, len, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

esp_err_t imu9250_who_am_i(i2c_port_t i2c_port, uint8_t *who_am_i) {
    return imu9250_read_regs(i2c_port, REG_WHO_AM_I, who_am_i, 1);
}

esp_err_t imu9250_init(i2c_port_t i2c_port) {
    uint8_t who_am_i;
    esp_err_t ret = imu9250_who_am_i(i2c_port, &who_am_i);
    if (ret != ESP_OK) {
        printf("BLAD: Nie mozna odczytac WHO_AM_I MPU9250\n");
        return ret;
    }

    imu9250_write_reg(i2c_port, REG_PWR_MGMT_1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(100));
    imu9250_write_reg(i2c_port, REG_GYRO_CONFIG, 0x00);  // Zakres ±250 stopni/s
    imu9250_write_reg(i2c_port, REG_ACCEL_CONFIG, 0x00); // Zakres ±2g
    return ESP_OK;
}

esp_err_t imu9250_read(i2c_port_t i2c_port, imu9250_data_t *data) {
    uint8_t buffer[14];
    esp_err_t ret = imu9250_read_regs(i2c_port, REG_ACCEL_XOUT_H, buffer, 14);
    if (ret != ESP_OK) return ret;

    data->accel_x = (int16_t)((buffer[0] << 8) | buffer[1]) * ACCEL_SCALE;
    data->accel_y = (int16_t)((buffer[2] << 8) | buffer[3]) * ACCEL_SCALE;
    data->accel_z = (int16_t)((buffer[4] << 8) | buffer[5]) * ACCEL_SCALE;
    data->temp = ((int16_t)((buffer[6] << 8) | buffer[7])) * TEMP_SCALE + TEMP_OFFSET;
    data->gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]) * GYRO_SCALE;
    data->gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]) * GYRO_SCALE;
    data->gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]) * GYRO_SCALE;

    return ESP_OK;
}