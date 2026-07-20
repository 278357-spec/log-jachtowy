// bmp280.c
#include "bmp280.h"
#include <stdio.h>
#include <math.h>

static bmp280_calib_t calib;
static double t_fine_double; // Precyzyjna zmienna współdzielona między algorytmami
static uint8_t active_bmp_addr = 0x00; 

static esp_err_t bmp280_write_reg(i2c_port_t i2c_port, uint8_t reg, uint8_t value) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (active_bmp_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t bmp280_read_regs(i2c_port_t i2c_port, uint8_t reg, uint8_t *data, uint16_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (active_bmp_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (active_bmp_addr << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, len, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

esp_err_t bmp280_who_am_i(i2c_port_t i2c_port, uint8_t *chip_id) {
    return bmp280_read_regs(i2c_port, BMP280_CHIP_ID_REG, chip_id, 1);
}

static void bmp280_read_calib(i2c_port_t i2c_port) {
    uint8_t buffer[24];
    bmp280_read_regs(i2c_port, BMP280_CALIB_START_REG, buffer, 24);

    calib.T1 = (buffer[0] | (buffer[1] << 8));
    calib.T2 = (int16_t)(buffer[2] | (buffer[3] << 8));
    calib.T3 = (int16_t)(buffer[4] | (buffer[5] << 8));
    calib.P1 = (buffer[6] | (buffer[7] << 8));
    calib.P2 = (int16_t)(buffer[8] | (buffer[9] << 8));
    calib.P3 = (int16_t)(buffer[10] | (buffer[11] << 8));
    calib.P4 = (int16_t)(buffer[12] | (buffer[13] << 8));
    calib.P5 = (int16_t)(buffer[14] | (buffer[15] << 8));
    calib.P6 = (int16_t)(buffer[16] | (buffer[17] << 8));
    calib.P7 = (int16_t)(buffer[18] | (buffer[19] << 8));
    calib.P8 = (int16_t)(buffer[20] | (buffer[21] << 8));
    calib.P9 = (int16_t)(buffer[22] | (buffer[23] << 8));
}

// ------------------------------------------------------------------
// PRECYZYJNA KOMPENSACJA ZMIENNOPRZECINKOWA (DOUBLE)
// ------------------------------------------------------------------
static float bmp280_compensate_temp_double(int32_t adc_T) {
    double var1, var2, T;
    var1 = (((double)adc_T) / 16384.0 - ((double)calib.T1) / 1024.0) * ((double)calib.T2);
    var2 = ((((double)adc_T) / 131072.0 - ((double)calib.T1) / 8192.0) *
            (((double)adc_T) / 131072.0 - ((double)calib.T1) / 8192.0)) * ((double)calib.T3);
    t_fine_double = var1 + var2;
    T = (var1 + var2) / 5120.0;
    return (float)T;
}

static float bmp280_compensate_press_double(int32_t adc_P) {
    double var1, var2, p;
    var1 = (t_fine_double / 2.0) - 64000.0;
    var2 = var1 * var1 * ((double)calib.P6) / 32768.0;
    var2 = var2 + var1 * ((double)calib.P5) * 2.0;
    var2 = (var2 / 4.0) + (((double)calib.P4) * 65536.0);
    var1 = (((double)calib.P3) * var1 * var1 / 524288.0 + ((double)calib.P2) * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * ((double)calib.P1);

    if (var1 == 0.0) {
        return 0; // Ochrona przed dzieleniem przez zero
    }
    
    p = 1048576.0 - (double)adc_P;
    p = (p - (var2 / 4096.0)) * 6250.0 / var1;
    var1 = ((double)calib.P9) * p * p / 2147483648.0;
    var2 = p * ((double)calib.P8) / 32768.0;
    p = p + (var1 + var2 + ((double)calib.P7)) / 16.0;
    
    return (float)p; // Zwraca dokładne Paskale
}
// ------------------------------------------------------------------

esp_err_t bmp280_init(i2c_port_t i2c_port) {
    esp_err_t ret;
    uint8_t chip_id = 0;

    active_bmp_addr = 0x76;
    ret = bmp280_who_am_i(i2c_port, &chip_id);

    if (ret != ESP_OK) {
        active_bmp_addr = 0x77;
        ret = bmp280_who_am_i(i2c_port, &chip_id);
    }

    if (ret != ESP_OK) {
        return ret;
    }

    bmp280_read_calib(i2c_port);
    bmp280_write_reg(i2c_port, BMP280_CTRL_MEAS_REG, 0x57); 
    bmp280_write_reg(i2c_port, BMP280_CONFIG_REG, 0x10);

    return ESP_OK;
}

esp_err_t bmp280_read(i2c_port_t i2c_port, bmp280_data_t *data) {
    esp_err_t ret;
    uint8_t buffer[6];

    ret = bmp280_read_regs(i2c_port, BMP280_PRESS_MSB_REG, buffer, 6);
    if (ret != ESP_OK) return ret;

    int32_t adc_P = (int32_t)((buffer[0] << 12) | (buffer[1] << 4) | (buffer[2] >> 4));
    int32_t adc_T = (int32_t)((buffer[3] << 12) | (buffer[4] << 4) | (buffer[5] >> 4));

    // Odczyt przez zmiennoprzecinkowe algorytmy Boscha
    data->temp = bmp280_compensate_temp_double(adc_T);
    
    float pressure_pa = bmp280_compensate_press_double(adc_P);
    data->pressure = pressure_pa / 100.0f; // Konwersja z Pa na hPa
    
    data->altitude = 44330.0f * (1.0f - powf(data->pressure / 1013.25f, 0.1902f));

    return ESP_OK;
}