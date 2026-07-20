#include <stdio.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/i2c.h"

#include "xiao_pins.h"
#include "imu9250.h"
#include "bmp280.h"
#include "i2c_scan.h"
#include "yacht_data.h"
#include "wifi_server.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

yacht_data_t current_data = {0};
SemaphoreHandle_t data_mutex;

// ============================================================================
// OBSŁUGA PAMIĘCI NIEULOTNEJ (NVS)
// ============================================================================

void save_nvs_target(void) {
    nvs_handle_t my_handle;
    if (nvs_open("storage", NVS_READWRITE, &my_handle) == ESP_OK) {
        uint64_t lat_bits, lon_bits;
        memcpy(&lat_bits, &current_data.target_lat, sizeof(double));
        memcpy(&lon_bits, &current_data.target_lon, sizeof(double));
        
        nvs_set_u64(my_handle, "t_lat", lat_bits);
        nvs_set_u64(my_handle, "t_lon", lon_bits);
        nvs_set_u8(my_handle, "t_set", current_data.target_set ? 1 : 0);
        
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

void save_nvs_distances(void) {
    nvs_handle_t my_handle;
    if (nvs_open("storage", NVS_READWRITE, &my_handle) == ESP_OK) {
        uint64_t tot_bits, day_bits;
        memcpy(&tot_bits, &current_data.total_distance_m, sizeof(double));
        memcpy(&day_bits, &current_data.daily_distance_m, sizeof(double));
        
        nvs_set_u64(my_handle, "d_tot", tot_bits);
        nvs_set_u64(my_handle, "d_day", day_bits);
        
        nvs_commit(my_handle);
        nvs_close(my_handle);
    }
}

void load_nvs_data(void) {
    nvs_handle_t my_handle;
    if (nvs_open("storage", NVS_READONLY, &my_handle) == ESP_OK) {
        uint64_t bits;
        uint8_t flag = 0;
        
        if (nvs_get_u64(my_handle, "t_lat", &bits) == ESP_OK) memcpy(&current_data.target_lat, &bits, sizeof(double));
        if (nvs_get_u64(my_handle, "t_lon", &bits) == ESP_OK) memcpy(&current_data.target_lon, &bits, sizeof(double));
        if (nvs_get_u8(my_handle, "t_set", &flag) == ESP_OK) current_data.target_set = (flag == 1);
        
        if (nvs_get_u64(my_handle, "d_tot", &bits) == ESP_OK) memcpy(&current_data.total_distance_m, &bits, sizeof(double));
        if (nvs_get_u64(my_handle, "d_day", &bits) == ESP_OK) memcpy(&current_data.daily_distance_m, &bits, sizeof(double));
        
        nvs_close(my_handle);
        printf("Zaladowano NVS. Cel ustawiony: %d, Dystans calkowity: %.1f m\n", current_data.target_set, current_data.total_distance_m);
    }
}

// ============================================================================
// LOGIKA GPS I FILTROWANIE BŁĘDÓW ODLGŁOŚCI
// ============================================================================

double haversine_distance(double lat1, double lon1, double lat2, double lon2) {
    const double R = 6371000.0; // Promień Ziemi (metry)
    double rad = M_PI / 180.0;
    double dlat = (lat2 - lat1) * rad;
    double dlon = (lon2 - lon1) * rad;
    double a = sin(dlat/2)*sin(dlat/2) + cos(lat1*rad)*cos(lat2*rad)*sin(dlon/2)*sin(dlon/2);
    return R * (2 * atan2(sqrt(a), sqrt(1-a)));
}

// Funkcja udostępniona dla przyszłego pliku "gps.c"
void process_new_gps_data(double new_lat, double new_lon, float speed_kmh, float yaw) {
    xSemaphoreTake(data_mutex, portMAX_DELAY);
    
    if (new_lat != 0.0 && new_lon != 0.0) { // Odrzucenie pustych ramek NMEA bez Fixa
        if (current_data.valid_fix) {
            double dist = haversine_distance(current_data.current_lat, current_data.current_lon, new_lat, new_lon);
            
            static TickType_t last_time = 0;
            TickType_t now = xTaskGetTickCount();
            float dt = last_time == 0 ? 1.0f : (float)(now - last_time) / configTICK_RATE_HZ;
            
            // FILTR SPRZĘTOWY: Akceptujemy dystans większy niż margines błędu sprzętu (0.3m) 
            // i mniejszy niż fizycznie możliwa prędkość żaglówki (20 m/s ~ 40 węzłów).
            if (dist > 0.3 && dist < (20.0 * dt)) { 
                current_data.total_distance_m += dist;
                current_data.daily_distance_m += dist;
                
                // Zapisujemy na Flash (NVS) tylko co 100 metrów, by chronić komórki pamięci przed zużyciem
                static double last_saved_dist = 0;
                if (current_data.total_distance_m - last_saved_dist > 100.0) {
                    xSemaphoreGive(data_mutex); 
                    save_nvs_distances();
                    xSemaphoreTake(data_mutex, portMAX_DELAY);
                    last_saved_dist = current_data.total_distance_m;
                }
            }
            last_time = now;
        } else {
            current_data.valid_fix = true; // Łapiemy pierwszego Fixa
        }
        
        current_data.current_lat = new_lat;
        current_data.current_lon = new_lon;
        current_data.gps_speed = speed_kmh;
        current_data.gps_yaw = yaw;
        if(speed_kmh > current_data.gps_max_speed) current_data.gps_max_speed = speed_kmh;
    }
    xSemaphoreGive(data_mutex);
}

// ============================================================================
// ZADANIE CZUJNIKÓW (IMU + BMP280) - RDZEŃ 1
// ============================================================================

void task_sensors(void *pvParameters) {
    i2c_port_t i2c_port = (i2c_port_t)(intptr_t)pvParameters;
    imu9250_data_t imu_data;
    bmp280_data_t bmp_data;
    
    bool bmp_ready = false; 

    if (imu9250_init(i2c_port) != ESP_OK) {
        printf("BLAD KRYTYCZNY: Inicjalizacja IMU9250 nie powiodla sie.\n");
        vTaskDelete(NULL);
        return;
    }
    if (bmp280_init(i2c_port) == ESP_OK) bmp_ready = true;

    uint8_t bmp_counter = 0;
    uint8_t print_counter = 0;

    while (true) {
        if (imu9250_read(i2c_port, &imu_data) == ESP_OK) {
            float accel_roll = atan2f(imu_data.accel_y, imu_data.accel_z) * 57.2958f;
            float accel_pitch = atan2f(-imu_data.accel_x,
                                        sqrtf(imu_data.accel_y * imu_data.accel_y +
                                              imu_data.accel_z * imu_data.accel_z)) * 57.2958f;
            float accel_mag = sqrtf(imu_data.accel_x * imu_data.accel_x +
                                    imu_data.accel_y * imu_data.accel_y +
                                    imu_data.accel_z * imu_data.accel_z);
            float accel_error = accel_roll - current_data.roll;
            float gyro_rate_roll = imu_data.gyro_x * 0.1f;
            float gyro_rate_pitch = imu_data.gyro_y * 0.1f;
            float accel_weight = 0.06f;

            if (fabsf(accel_mag - 9.81f) > 2.0f) {
                accel_weight *= 0.35f;
            } else if (fabsf(accel_error) > 8.0f && fabsf(imu_data.gyro_x) < 1.0f) {
                accel_weight = 0.12f;
            } else if (fabsf(imu_data.gyro_x) > 2.5f) {
                accel_weight = 0.03f;
            }

            xSemaphoreTake(data_mutex, portMAX_DELAY);
            current_data.roll = current_data.roll + gyro_rate_roll + accel_error * accel_weight;
            current_data.pitch = current_data.pitch + gyro_rate_pitch + (accel_pitch - current_data.pitch) * accel_weight;
            if (fabsf(current_data.roll) > current_data.max_roll) {
                current_data.max_roll = fabsf(current_data.roll);
            }
            xSemaphoreGive(data_mutex);
        }

        if (++print_counter >= 5) {
            print_counter = 0;
            xSemaphoreTake(data_mutex, portMAX_DELAY);
            printf("IMU roll=%.2f pitch=%.2f accel_mag=%.2f\n",
                   current_data.roll, current_data.pitch, sqrtf(imu_data.accel_x * imu_data.accel_x +
                                                                imu_data.accel_y * imu_data.accel_y +
                                                                imu_data.accel_z * imu_data.accel_z));
            xSemaphoreGive(data_mutex);
            fflush(stdout);
        }

        if (bmp_ready && ++bmp_counter >= 5) {
            if (bmp280_read(i2c_port, &bmp_data) == ESP_OK) {
                xSemaphoreTake(data_mutex, portMAX_DELAY);
                current_data.pressure = bmp_data.pressure;
                current_data.temp = bmp_data.temp;
                xSemaphoreGive(data_mutex);
            }
            bmp_counter = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(100)); 
    }
}

// ============================================================================
// MAIN ENTRY POINT
// ============================================================================

void app_main(void) {
    printf("\n========================================\n");
    printf("  LOG JACHTOWY - NAWIGACJA Z NVS\n");
    printf("========================================\n\n");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    data_mutex = xSemaphoreCreateMutex();
    
    // Ładowanie zapisanego celu oraz dziennych/całkowitych dystansów ze stałej pamięci
    load_nvs_data(); 

    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = XIAO_SDA,         
        .scl_io_num = XIAO_SCL,          
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000,     
    };
    i2c_param_config(I2C_NUM_0, &i2c_conf);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    
    xTaskCreatePinnedToCore(
        task_sensors,        
        "task_sensors",      
        4096,                
        (void *)(intptr_t)I2C_NUM_0, 
        tskIDLE_PRIORITY + 2,
        NULL,           
        1); 

    wifi_init_and_server();
}