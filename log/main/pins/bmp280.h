// bmp280.h
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "driver/i2c.h"

// USUNIĘTO SZTYWNY ADRES (Sterownik sam go znajdzie)
#define BMP280_CHIP_ID_REG       0xD0
#define BMP280_RESET_REG         0xE0
#define BMP280_STATUS_REG        0xF3
#define BMP280_CTRL_MEAS_REG     0xF4
#define BMP280_CONFIG_REG        0xF5
#define BMP280_PRESS_MSB_REG     0xF7
#define BMP280_TEMP_MSB_REG      0xFA
#define BMP280_CALIB_START_REG   0x88

typedef struct {
    uint16_t T1;
    int16_t T2, T3;
    uint16_t P1;
    int16_t P2, P3, P4, P5, P6, P7, P8, P9;
} bmp280_calib_t;

typedef struct {
    float pressure;    // hPa
    float temp;        // °C
    float altitude;    // m
} bmp280_data_t;

esp_err_t bmp280_init(i2c_port_t i2c_port);
esp_err_t bmp280_read(i2c_port_t i2c_port, bmp280_data_t *data);
esp_err_t bmp280_who_am_i(i2c_port_t i2c_port, uint8_t *chip_id);

#ifdef __cplusplus
}
#endif