// wifi_server.c
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "mdns.h"
#include "yacht_data.h"

#define WIFI_SSID "Kacper"
#define WIFI_PASS "12345678"

static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT (1 << 0)

const char HTML_INDEX[] = 
"<!DOCTYPE html><html><head><meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
"<meta charset=\"UTF-8\"><title>Log Jachtowy</title><style>"
"body{font-family:Arial,sans-serif;background:#121212;color:#e0e0e0;margin:0;padding:10px;}"
".card{background:#1e1e1e;padding:15px;margin-bottom:15px;border-radius:10px;}"
"h2{color:#00bcd4;margin-top:0;font-size:1.4rem;display:flex;justify-content:space-between;align-items:center;}"
".row{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid #333;font-size:1.1rem;}"
".row:last-child{border-bottom:none;}.val{font-weight:bold;color:#ffeb3b;}"
"button{background:#00bcd4;color:#121212;border:none;padding:8px 12px;border-radius:5px;font-weight:bold;cursor:pointer;}"
".btn-reset{background:#d32f2f;color:#fff;width:100%;padding:12px;border-radius:5px;font-size:1.1rem;font-weight:bold;cursor:pointer;border:none;}"
".btn-reset:hover{background:#b71c1c;}"
".btn-daily{background:#f57c00; margin-top:10px;}"
".btn-daily:hover{background:#ef6c00;}"
"#map{height:300px;width:100%;border-radius:8px;margin:10px 0;background:#2d2d2d;}"
".note{font-size:0.8rem;color:#888;}"
".yacht-icon{background:none;border:none;}"
".map-controls{display:flex; justify-content:space-around; margin-top:10px; margin-bottom:5px; font-size:0.95rem; background:#2d2d2d; padding:10px; border-radius:5px;}"
".map-controls label{cursor:pointer; display:flex; align-items:center; gap:5px;}"
"input[type=\"checkbox\"]{accent-color:#00bcd4; width:18px; height:18px; margin:0;}"
"</style>"
"<link rel=\"stylesheet\" href=\"https://unpkg.com/leaflet/dist/leaflet.css\"/>"
"<script src=\"https://unpkg.com/leaflet/dist/leaflet.js\"></script>"
"</head><body>"
"<div class=\"card\"><h2>IMU (Kadłub)</h2>"
"<div class=\"row\"><span>Przechył:</span><span class=\"val\" id=\"roll\">0.0°</span></div>"
"<div class=\"row\"><span>Max Przechył:</span><span class=\"val\" id=\"max_roll\">0.0°</span></div>"
"<div class=\"row\"><span>Ciśnienie:</span><span class=\"val\" id=\"press\">0.0 hPa</span></div>"
"<button class=\"btn-reset\" onclick=\"resetStats()\" style=\"margin-top:10px;\">Resetuj Maksima</button></div>"
"<div class=\"card\"><h2>GPS <button id=\"unitBtn\" onclick=\"toggleUnits()\">km/h</button></h2>"
"<div class=\"row\"><span>Kurs:</span><span class=\"val\" id=\"yaw\">0.0°</span></div>"
"<div class=\"row\"><span>Prędkość:</span><span class=\"val\" id=\"speed\">0.0</span></div>"
"<div class=\"row\"><span>Max Prędkość:</span><span class=\"val\" id=\"max_speed\">0.0</span></div>"
"<div class=\"row\"><span>Dystans Dzienny:</span><span class=\"val\" id=\"day_dist\">0.00</span></div>"
"<div class=\"row\"><span>Całkowity Przebieg:</span><span class=\"val\" id=\"tot_dist\">0.00</span></div>"
"<button class=\"btn-reset btn-daily\" onclick=\"resetDaily()\">Zakończ Dzień (Reset Dystansu)</button></div>"
"<div class=\"card\"><h2>Nawigacja</h2><p class=\"note\">Kliknij na mapie, aby wyznaczyć cel.</p>"
"<div class=\"map-controls\">"
"  <label><input type=\"checkbox\" id=\"cbSat\" onchange=\"updateLayers()\"> Zdjęcia Satelitarne</label>"
"  <label><input type=\"checkbox\" id=\"cbSea\" onchange=\"updateLayers()\" checked> Znaki Żeglarskie</label>"
"</div>"
"<div id=\"map\"></div>"
"<div class=\"row\"><span>Odległość:</span><span class=\"val\" id=\"dist\">---</span></div>"
"<div class=\"row\"><span>Namiar (Kierunek):</span><span class=\"val\" id=\"bearing\">---</span></div></div>"
"<script>"
"let useKnots=false; let speedKmH=0; let maxSpeedKmH=0;"
"let currentLat=54.0200; let currentLng=21.7500; let targetLat=null; let targetLng=null;"
"const map=L.map('map').setView([currentLat, currentLng], 12);"
""
"/* Definicje warstw mapy */"
"const lOsm = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png');"
"const lSat = L.tileLayer('http://{s}.google.com/vt/lyrs=s&x={x}&y={y}&z={z}', {maxZoom: 20, subdomains: ['mt0','mt1','mt2','mt3']});"
"const lSea = L.tileLayer('https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png');"
""
"/* Inicjalizacja domyślna (Drogowa + Żeglarska) */"
"lOsm.addTo(map); lSea.addTo(map);"
""
"function updateLayers(){"
"  if(document.getElementById('cbSat').checked){ map.removeLayer(lOsm); lSat.addTo(map); }"
"  else{ map.removeLayer(lSat); lOsm.addTo(map); }"
"  if(document.getElementById('cbSea').checked){ lSea.addTo(map); }"
"  else{ map.removeLayer(lSea); }"
"}"
""
"const pinIcon=L.icon({iconUrl:'https://unpkg.com/leaflet/dist/images/marker-icon.png',shadowUrl:'https://unpkg.com/leaflet/dist/images/marker-shadow.png',iconSize:[17,27], iconAnchor:[8,27], popupAnchor:[0,-22], shadowSize:[27,27]});"
"const yachtIcon=L.divIcon({html:'<div style=\"font-size:19px;text-align:center;line-height:19px;\">⛵</div>',className:'yacht-icon',iconSize:[19,19],iconAnchor:[9,9]});"
"let yachtMarker=L.marker([currentLat, currentLng], {icon: yachtIcon}).addTo(map); let targetMarker=null;"
"map.on('click', function(e){"
"  targetLat=e.latlng.lat; targetLng=e.latlng.lng;"
"  if(targetMarker) map.removeLayer(targetMarker);"
"  targetMarker=L.marker([targetLat, targetLng], {icon: pinIcon}).addTo(map);"
"  calcNav();"
"  fetch('/target?lat='+targetLat+'&lon='+targetLng, {method: 'POST'});"
"});"
"function toggleUnits(){"
"  useKnots=!useKnots; document.getElementById('unitBtn').innerText=useKnots?'węzły (NM/h)':'km/h';"
"  updateSpeed(); calcNav();"
"}"
"function updateSpeed(){"
"  let m=useKnots?0.539957:1.0; let u=useKnots?' NM/h':' km/h';"
"  document.getElementById('speed').innerText=(speedKmH*m).toFixed(1)+u;"
"  document.getElementById('max_speed').innerText=(maxSpeedKmH*m).toFixed(1)+u;"
"}"
"function calcNav(){"
"  if(!targetLat) return;"
"  const R=6371e3; const p1=currentLat*Math.PI/180; const p2=targetLat*Math.PI/180;"
"  const dp=(targetLat-currentLat)*Math.PI/180; const dl=(targetLng-currentLng)*Math.PI/180;"
"  const a=Math.sin(dp/2)*Math.sin(dp/2)+Math.cos(p1)*Math.cos(p2)*Math.sin(dl/2)*Math.sin(dl/2);"
"  const d=R*(2*Math.atan2(Math.sqrt(a), Math.sqrt(1-a)));"
"  const y=Math.sin(dl)*Math.cos(p2); const x=Math.cos(p1)*Math.sin(p2)-Math.sin(p1)*Math.cos(p2)*Math.cos(dl);"
"  let brng=(Math.atan2(y, x)*180/Math.PI+360)%360;"
"  document.getElementById('dist').innerText=useKnots?(d/1852).toFixed(2)+' NM':(d/1000).toFixed(2)+' km';"
"  document.getElementById('bearing').innerText=brng.toFixed(1)+'°';"
"}"
"function resetStats(){"
"  if(confirm('Zresetować max prędkość i przechył?')) fetch('/reset', {method: 'POST'});"
"}"
"function resetDaily(){"
"  if(confirm('Zresetować dystans dzienny? (Zapisane w pamięci jachtu)')) fetch('/reset_daily', {method: 'POST'});"
"}"
"setInterval(()=>{fetch('/data').then(r=>r.json()).then(d=>{"
"  document.getElementById('roll').innerText=d.roll.toFixed(1)+'°';"
"  document.getElementById('max_roll').innerText=d.max_roll.toFixed(1)+'°';"
"  document.getElementById('press').innerText=d.pressure.toFixed(1)+' hPa';"
"  document.getElementById('yaw').innerText=d.gps_yaw.toFixed(1)+'°';"
"  speedKmH=d.gps_speed; maxSpeedKmH=d.gps_max_speed; updateSpeed();"
"  let md = useKnots ? 0.000539957 : 0.001; let ud = useKnots ? ' NM' : ' km';"
"  document.getElementById('day_dist').innerText=(d.day_dist*md).toFixed(2)+ud;"
"  document.getElementById('tot_dist').innerText=(d.tot_dist*md).toFixed(2)+ud;"
"  if (d.valid_fix) {"
"    currentLat = d.lat; currentLng = d.lon;"
"    yachtMarker.setLatLng([currentLat, currentLng]);"
"  }"
"  if (d.target_set && targetMarker === null) {"
"    targetLat = d.t_lat; targetLng = d.t_lon;"
"    targetMarker = L.marker([targetLat, targetLng], {icon: pinIcon}).addTo(map);"
"    calcNav();"
"  }"
"});}, 500);"
"</script></body></html>";

static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, HTML_INDEX, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t data_get_handler(httpd_req_t *req) {
    char json_resp[400];
    xSemaphoreTake(data_mutex, portMAX_DELAY);
    snprintf(json_resp, sizeof(json_resp),
             "{\"roll\":%.1f,\"max_roll\":%.1f,\"pressure\":%.1f,\"temp\":%.1f,\"gps_yaw\":%.1f,\"gps_speed\":%.1f,\"gps_max_speed\":%.1f,"
             "\"valid_fix\":%s,\"lat\":%f,\"lon\":%f,\"target_set\":%s,\"t_lat\":%f,\"t_lon\":%f,\"tot_dist\":%f,\"day_dist\":%f}",
             current_data.roll, current_data.max_roll, current_data.pressure, current_data.temp, 
             current_data.gps_yaw, current_data.gps_speed, current_data.gps_max_speed,
             current_data.valid_fix ? "true" : "false", current_data.current_lat, current_data.current_lon,
             current_data.target_set ? "true" : "false", current_data.target_lat, current_data.target_lon,
             current_data.total_distance_m, current_data.daily_distance_m);
    xSemaphoreGive(data_mutex);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t reset_post_handler(httpd_req_t *req) {
    xSemaphoreTake(data_mutex, portMAX_DELAY);
    current_data.max_roll = 0.0f;
    current_data.gps_max_speed = 0.0f;
    xSemaphoreGive(data_mutex);
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t target_post_handler(httpd_req_t *req) {
    char buf[100];
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        char param[32];
        double lat = 0, lon = 0;
        if (httpd_query_key_value(buf, "lat", param, sizeof(param)) == ESP_OK) lat = atof(param);
        if (httpd_query_key_value(buf, "lon", param, sizeof(param)) == ESP_OK) lon = atof(param);
        
        xSemaphoreTake(data_mutex, portMAX_DELAY);
        current_data.target_lat = lat;
        current_data.target_lon = lon;
        current_data.target_set = true;
        xSemaphoreGive(data_mutex);
        
        save_nvs_target(); 
    }
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t reset_daily_post_handler(httpd_req_t *req) {
    xSemaphoreTake(data_mutex, portMAX_DELAY);
    current_data.daily_distance_m = 0.0f;
    xSemaphoreGive(data_mutex);
    save_nvs_distances(); 
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static void start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root_uri = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler, .user_ctx = NULL };
        httpd_uri_t data_uri = { .uri = "/data", .method = HTTP_GET, .handler = data_get_handler, .user_ctx = NULL };
        httpd_uri_t reset_uri = { .uri = "/reset", .method = HTTP_POST, .handler = reset_post_handler, .user_ctx = NULL };
        httpd_uri_t target_uri = { .uri = "/target", .method = HTTP_POST, .handler = target_post_handler, .user_ctx = NULL };
        httpd_uri_t reset_daily_uri = { .uri = "/reset_daily", .method = HTTP_POST, .handler = reset_daily_post_handler, .user_ctx = NULL };
        
        httpd_register_uri_handler(server, &root_uri);
        httpd_register_uri_handler(server, &data_uri);
        httpd_register_uri_handler(server, &reset_uri);
        httpd_register_uri_handler(server, &target_uri);
        httpd_register_uri_handler(server, &reset_daily_uri);
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        vTaskDelay(pdMS_TO_TICKS(2000));
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        start_webserver();
        mdns_init();
        mdns_hostname_set("log"); 
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_and_server(void) {
    wifi_event_group = xEventGroupCreate();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
}