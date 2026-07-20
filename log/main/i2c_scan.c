// i2c_scan.c
#include "i2c_scan.h"
#include <stdio.h>

void i2c_scan(i2c_port_t i2c_port) {
    printf("\n========================================\n");
    printf("  SKANOWANIE I2C\n");
    printf("========================================\n");
    printf("Skanowanie adresow I2C na porcie %d...\n\n", i2c_port);
    
    int devices_found = 0;
    
    for (uint8_t addr = 1; addr < 127; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        
        esp_err_t ret = i2c_master_cmd_begin(i2c_port, cmd, 50 / portTICK_PERIOD_MS);
        i2c_cmd_link_delete(cmd);
        
        if (ret == ESP_OK) {
            printf("  [0x%02X] Znaleziono urzadzenie\n", addr);
            devices_found++;
        }
    }
    
    printf("\nRazem znalezionych urzadzen: %d\n", devices_found);
    
    // Znane adresy
    printf("\nZnane adresy:\n");
    printf("  0x68 - MPU9250 (IMU)\n");
    printf("  0x0C - AK8963 (Magnetometr MPU9250)\n");
    printf("  0x76 - BMP280 (Cisnienie/Temperatura)\n");
    printf("  0x77 - BMP280 (alternatywny adres)\n");
    printf("========================================\n\n");
}
