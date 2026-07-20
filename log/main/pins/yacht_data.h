// yacht_data.h
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float roll;
    float pitch;
    float max_roll;
    float pressure;
    float temp;
    
    // Dane z GPS
    float gps_yaw;
    float gps_speed;
    float gps_max_speed;
    
    // Zmienne przestrzenne i nawigacyjne
    double current_lat;
    double current_lon;
    bool valid_fix; // Flaga poprawnego sygnału satelitarnego
    
    // Zapisany cel podróży (Waypoint)
    double target_lat;
    double target_lon;
    bool target_set;
    
    // Przebyty dystans (przechowywany w metrach dla maksymalnej precyzji)
    double total_distance_m;
    double daily_distance_m;
    
} yacht_data_t;

extern yacht_data_t current_data;
extern SemaphoreHandle_t data_mutex;

// Deklaracje do obsługi NVS i nowej logiki nawigacyjnej
void save_nvs_target(void);
void save_nvs_distances(void);
void process_new_gps_data(double new_lat, double new_lon, float speed_kmh, float yaw);

#ifdef __cplusplus
}
#endif