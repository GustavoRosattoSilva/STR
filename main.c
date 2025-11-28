#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_spiffs.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#define GPS_UART UART_NUM_1
#define BUF_SIZE 1024
#define QUEUE_SIZE 20
#define UPDATE_BUTTON_GPIO 23
#define BUTTON_DEBOUNCE_MS 500

// Períodos das tasks em milissegundos
#define ACQUISITION_PERIOD_MS  10
#define PARSER_PERIOD_MS       20  
#define VALUES_PERIOD_MS       1000
#define STORAGE_PERIOD_MS      2000
#define LOGGER_PERIOD_MS       60000
#define UPDATER_PERIOD_MS      50

// Filas para comunicação entre tasks
QueueHandle_t gps_parser_queue;
QueueHandle_t gps_values_queue;
QueueHandle_t gps_storage_queue;
QueueHandle_t gps_logger_queue;
QueueHandle_t gps_updater_queue;

// Mutex para proteger os dados globais
SemaphoreHandle_t gps_data_mutex;

static TickType_t last_button_press = 0;

typedef struct {
    char type[10];
    char raw_data[128];
} gps_parsed_t;

// Estrutura com dados do GPS
typedef struct {
    float latitude;
    float longitude;
    float altitude;
    float speed_kmh;
    float course;    
    char date[12];
    char time[12];
    int satellites_used;
    int satellites_view;
} gps_data_t;

gps_data_t gps_current_data;

// Função para ler dados protegidos pelo mutex
void read_gps_data(gps_data_t *dest) {
    if (xSemaphoreTake(gps_data_mutex, pdMS_TO_TICKS(100))){
        memcpy(dest, &gps_current_data, sizeof(gps_data_t));
        xSemaphoreGive(gps_data_mutex);
    }
}

// Função para escrever dados protegidos pelo mutex
void write_gps_data(gps_data_t *src) {
    if (xSemaphoreTake(gps_data_mutex, pdMS_TO_TICKS(100))) {
        memcpy(&gps_current_data, src, sizeof(gps_data_t));
        xSemaphoreGive(gps_data_mutex);
    }
}

static esp_err_t webpage_handler(httpd_req_t *req) {
    char page[800];
    gps_data_t current_data;
    
    // Lê os dados protegidos pelo mutex
    read_gps_data(&current_data);
    
    snprintf(page, sizeof(page),
        "<html><body>"
        "<h1>GPS Tracker</h1>"
        "<p><b>Data/Hora:</b> %s %s</p>"
        "<p><b>Posicao:</b> %.6f, %.6f</p>"
        "<p><a href='/'>Atualizar agora</a></p>"
        "</body></html>",
        current_data.date, current_data.time,
        current_data.latitude, current_data.longitude
    );
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, page, strlen(page));
    return ESP_OK;
}

void start_web_server() {
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t uri = { .uri = "/", .method = HTTP_GET, .handler = webpage_handler };
        httpd_register_uri_handler(server, &uri);
        printf("Web server iniciado em http://192.168.4.1\n");
    }
}

void wifi_ap_start() {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_ap();
    
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    
    wifi_config_t wifi_config = {
        .ap = {
            .ssid = "ESP32-GPS",
            .password = "12345678",
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK
        },
    };
    
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    esp_wifi_start();
    
    printf("Access Point criado: ESP32-GPS\n");
    printf("Senha: 12345678\n");
    printf("Acesse: http://192.168.4.1\n");
}

static void IRAM_ATTR gpio_isr_handler(void* arg) {
    TickType_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if ((current_time - last_button_press) >= BUTTON_DEBOUNCE_MS) {
        last_button_press = current_time;
    }
}

// Fuçao para configurar a interrupção
void configure_gpio_interrupt(void) {
    // Configura o pino do botão
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << UPDATE_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    gpio_config(&io_conf);
    
    gpio_install_isr_service(0);
    gpio_isr_handler_add(UPDATE_BUTTON_GPIO, gpio_isr_handler, NULL);
}

// TASK - Web Server atualiza servidor
void webserver_task(void *pvParameters) {
    printf("Web Server Task: Iniciada\n");
    
    configure_gpio_interrupt();
    wifi_ap_start();
    
    start_web_server();
    last_button_press = xTaskGetTickCount() * portTICK_PERIOD_MS - BUTTON_DEBOUNCE_MS;
    
    while (1) {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

// Inicializa SPIFFS para gravar na memória flash
void init_spiffs(void) {
    printf("Inicializando SPIFFS...\n");
    
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 5,
        .format_if_mount_failed = true
    };
    
    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    
    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            printf("Erro ao montar ou formatar SPIFFS\n");
        } else if (ret == ESP_ERR_NOT_FOUND) {
            printf("Partição SPIFFS não encontrada\n");
        } else {
            printf("Erro ao inicializar SPIFFS (%s)\n", esp_err_to_name(ret));
        }
        return;
    }
    
    size_t total = 0, used = 0;
    ret = esp_spiffs_info(NULL, &total, &used);
    if (ret != ESP_OK) {
        printf("Erro ao obter informações do SPIFFS (%s)\n", esp_err_to_name(ret));
    } else {
        printf("SPIFFS inicializado - Tamanho: %d, Usado: %d\n", total, used);
    }
}

void uart_configure(void) {
    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    uart_param_config(GPS_UART, &uart_config);
    uart_set_pin(GPS_UART, UART_PIN_NO_CHANGE, 16, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(GPS_UART, BUF_SIZE, 0, 0, NULL, 0);
}

void gps_acquisition_task(void *pvParameters) {
    uint8_t data;
    char line_buffer[128];
    int index = 0;
    
    printf("GPS Acquisition Task: Iniciada\n");
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        int len = uart_read_bytes(GPS_UART, &data, 1, 100 / portTICK_PERIOD_MS);
        if (len > 0) {
            if (data == '\n') {
                if (index > 0) {
                    line_buffer[index] = '\0';
                    xQueueSend(gps_parser_queue, line_buffer, 0);
                    index = 0;
                }
            }
            else if (data != '\r') {
                if (index < sizeof(line_buffer) - 1) {
                    line_buffer[index++] = data;
                }
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(ACQUISITION_PERIOD_MS));
    }
}

// Função para converter coordenadas NMEA para graus decimais
float nmea_to_decimal(float nmea_coord, char direction) {
    int degrees = (int)(nmea_coord / 100);
    float minutes = nmea_coord - (degrees * 100);
    float decimal = degrees + (minutes / 60.0);
    
    if (direction == 'S' || direction == 'W') {
        decimal = -decimal;
    }
    
    return decimal;
}

// TASK - Parser faz o parser do dos dados lidos gps
void gps_parser_task(void *pvParameters) {
    char nmea_line[128];
    gps_parsed_t parsed_data;
    gps_data_t gps_data;
  
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        if (xQueueReceive(gps_parser_queue, nmea_line, portMAX_DELAY) == pdTRUE) {
            memset(&gps_data, 0, sizeof(gps_data));
            strcpy(parsed_data.raw_data, nmea_line);
            
            if (strstr(nmea_line, "$GPGGA")) {
                strcpy(parsed_data.type, "GGA");
                
                char *token = strtok(nmea_line, ",");
                int field = 0;
                char lat_direction = 'N';
                char lon_direction = 'E';
                float raw_lat = 0, raw_lon = 0;
                
                while (token != NULL) {
                    switch (field) {
                        case 1:
                            strncpy(gps_data.time, token, sizeof(gps_data.time)-1);
                            break;
                        case 2:
                            raw_lat = atof(token);
                            break;
                        case 3:
                            lat_direction = token[0];
                            break;
                        case 4:
                            raw_lon = atof(token);
                            break;
                        case 5:
                            lon_direction = token[0];
                            break;
                        case 7:
                            gps_data.satellites_used = atoi(token);
                            break;
                        case 9:
                            gps_data.altitude = atof(token);
                            break;
                    }
                    token = strtok(NULL, ",");
                    field++;
                }
                
                gps_data.latitude = nmea_to_decimal(raw_lat, lat_direction);
                gps_data.longitude = nmea_to_decimal(raw_lon, lon_direction);
                
                // Envia para todas as tasks
                xQueueSend(gps_storage_queue, &gps_data, 0);
                xQueueSend(gps_logger_queue, &gps_data, 0);
                xQueueSend(gps_updater_queue, &gps_data, 0);
            }
            else if (strstr(nmea_line, "$GPRMC")) {
                strcpy(parsed_data.type, "RMC");
                
                char *token = strtok(nmea_line, ",");
                int field = 0;
                char lat_direction = 'N';
                char lon_direction = 'E';
                float raw_lat = 0, raw_lon = 0;
                
                while (token != NULL) {
                    switch (field) {
                        case 1:
                            strncpy(gps_data.time, token, sizeof(gps_data.time)-1);
                            break;
                        case 3:
                            raw_lat = atof(token);
                            break;
                        case 4:
                            lat_direction = token[0];
                            break;
                        case 5:
                            raw_lon = atof(token);
                            break;
                        case 6:
                            lon_direction = token[0];
                            break;
                        case 7:
                            gps_data.speed_kmh = atof(token) * 1.852;
                            break;
                        case 8:
                            gps_data.course = atof(token);
                            break;
                        case 9:
                            strncpy(gps_data.date, token, sizeof(gps_data.date)-1);
                            break;
                    }
                    token = strtok(NULL, ",");
                    field++;
                }
                
                gps_data.latitude = nmea_to_decimal(raw_lat, lat_direction);
                gps_data.longitude = nmea_to_decimal(raw_lon, lon_direction);
                
                // Envia para todas as tasks
                xQueueSend(gps_storage_queue, &gps_data, 0);
                xQueueSend(gps_logger_queue, &gps_data, 0);
                xQueueSend(gps_updater_queue, &gps_data, 0);
            }
            else if (strstr(nmea_line, "$GPGSV")) {
                strcpy(parsed_data.type, "GSV");
                
                char *token = strtok(nmea_line, ",");
                int field = 0;
                
                while (token != NULL) {
                    switch (field) {
                        case 3:
                            gps_data.satellites_view = atoi(token);
                            break;
                    }
                    token = strtok(NULL, ",");
                    field++;
                }
                
                xQueueSend(gps_updater_queue, &gps_data, 0);
            }
            else {
                strcpy(parsed_data.type, "OTHER");
            }
            
            xQueueSend(gps_values_queue, &parsed_data, 0);
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(PARSER_PERIOD_MS));
    }
}

// TASK - Data Updater atualiza a struct global
void gps_updater_task(void *pvParameters) {
    gps_data_t new_data;
    
    printf("GPS Updater Task: Iniciada\n");
    printf("Atualizando struct global com dados mais recentes...\n");
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        if (xQueueReceive(gps_updater_queue, &new_data, portMAX_DELAY) == pdTRUE) {
            gps_data_t temp_data;
            
            // Lê os dados atuais protegidos pelo mutex
            read_gps_data(&temp_data);
            
            // Atualiza apenas os campos que têm dados válidos
            if (new_data.latitude >= -20 && new_data.latitude <= -10 
                && new_data.longitude <= -42 && new_data.longitude >= -52 ) {
                temp_data.latitude = new_data.latitude;
                temp_data.longitude = new_data.longitude;
            }
            
            if (new_data.altitude != 0.0) {
                temp_data.altitude = new_data.altitude;
            }
            
            if (new_data.speed_kmh != 0.0) {
                temp_data.speed_kmh = new_data.speed_kmh;
            }
            
            if (new_data.course != 0.0) {
                if (new_data.course > 360.0) {
                    snprintf(temp_data.date, sizeof(temp_data.date), "%.1f", new_data.course);
                }
            }
            
            if (strlen(new_data.time) > 0) {
                strcpy(temp_data.time, new_data.time);
            }
            
            if (new_data.satellites_used > 0) {
                temp_data.satellites_used = new_data.satellites_used;
            }
            
            if (new_data.satellites_view > 0) {
                temp_data.satellites_view = new_data.satellites_view;
            }
            
            // Escreve os dados atualizados protegidos pelo mutex
            write_gps_data(&temp_data);
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(UPDATER_PERIOD_MS));
    }
}

// TASK - para imprimir o parser
void gps_values_task(void *pvParameters) {
    gps_parsed_t data;
    
    printf("GPS Values Task: Iniciada\n");
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        if (xQueueReceive(gps_values_queue, &data, portMAX_DELAY) == pdTRUE) {
            printf("GPS PARSED: [%s] %s\n", data.type, data.raw_data);
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(VALUES_PERIOD_MS));
    }
}

// TASK - Storage mostra dados brutos apos parsear
void gps_storage_task(void *pvParameters) {
    gps_data_t data;
    
    printf("GPS Storage Task: Iniciada (dados brutos do parser)\n");
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        if (xQueueReceive(gps_storage_queue, &data, portMAX_DELAY) == pdTRUE) {
            printf("\n=== DADOS GPS BRUTOS ===\n");
            printf("Posição: %.6f, %.6f\n", data.latitude, data.longitude);
            printf("Altitude: %.1f m\n", data.altitude);
            printf("Velocidade: %.1f km/h\n", data.speed_kmh);
            printf("Curso: %.1f°\n", data.course);
            printf("Data: %s | Hora: %s\n", data.date, data.time);
            printf("Satélites: %d usados, %d em vista\n", data.satellites_used, data.satellites_view);
            printf("=======================\n");
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(STORAGE_PERIOD_MS));
    }
}

// TASK - Logger Grava na memória flash
void gps_logger_task(void *pvParameters) {
    int log_count = 0;
    char log_entry[100];
    gps_data_t current_data;
    
    printf("GPS Logger Task: Iniciada\n");
    printf("Gravando na memória flash: DATA HORA LAT LONG (da struct global)\n");
    
    FILE* file = fopen("/spiffs/gps_log.txt", "a");
    if (file == NULL) {
        printf("Erro ao abrir arquivo para escrita!\n");
    } else {
        printf("Arquivo /spiffs/gps_log.txt aberto com sucesso\n");
        fclose(file);
    }
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        // Lê os dados protegidos pelo mutex
        read_gps_data(&current_data);
        
        if (strlen(current_data.date) > 0 && strlen(current_data.time) > 0 && 
            current_data.latitude != 0.0 && current_data.longitude != 0.0) {
            
            log_count++;
            
            snprintf(log_entry, sizeof(log_entry), "%s %s %.6f %.6f\n", 
                    current_data.date, current_data.time, 
                    current_data.latitude, current_data.longitude);
            
            file = fopen("/spiffs/gps_log.txt", "a");
            if (file != NULL) {
                fputs(log_entry, file);
                fclose(file);
                printf("LOG %d gravado: %s", log_count, log_entry);
            } else {
                printf("Erro ao gravar LOG %d\n", log_count);
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(LOGGER_PERIOD_MS));
    }
}

void list_logs(void) {
    printf("\n=== LOGS SALVOS ===\n");
    
    FILE* file = fopen("/spiffs/gps_log.txt", "r");
    if (file != NULL) {
        char line[100];
        int line_count = 0;
        
        while (fgets(line, sizeof(line), file)) {
            printf("%d: %s", ++line_count, line);
        }
        fclose(file);
        printf("Total: %d registros\n", line_count);
    } else {
        printf("Nenhum log encontrado ou erro ao abrir arquivo\n");
    }
    printf("==================\n");
}

// Função para mostrar dados atuais
void show_current_data(void) {
    gps_data_t current_data;
    
    // Lê os dados protegidos pelo mutex
    read_gps_data(&current_data);
    
    printf("\n=== DADOS ATUAIS (Struct Global) ===\n");
    printf("Posição: %.6f, %.6f\n", current_data.latitude, current_data.longitude);
    printf("Altitude: %.1f m\n", current_data.altitude);
    printf("Velocidade: %.1f km/h\n", current_data.speed_kmh);
    printf("Curso: %.1f°\n", current_data.course);
    printf("Data: %s | Hora: %s\n", current_data.date, current_data.time);
    printf("Satélites: %d usados, %d em vista\n", current_data.satellites_used, current_data.satellites_view);
    printf("====================================\n");
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    init_spiffs();
    
    // Cria o mutex para proteger os dados globais
    gps_data_mutex = xSemaphoreCreateMutex();
    if (gps_data_mutex == NULL) {
        printf("Erro ao criar mutex!\n");
        return;
    }
    
    // Inicializa struct global protegida pelo mutex
    gps_data_t initial_data = {0};
    write_gps_data(&initial_data);
    
    // Cria as filas
    gps_parser_queue = xQueueCreate(QUEUE_SIZE, sizeof(char[128]));
    gps_values_queue = xQueueCreate(QUEUE_SIZE, sizeof(gps_parsed_t));
    gps_storage_queue = xQueueCreate(QUEUE_SIZE, sizeof(gps_data_t));
    gps_logger_queue = xQueueCreate(QUEUE_SIZE, sizeof(gps_data_t));
    gps_updater_queue = xQueueCreate(QUEUE_SIZE, sizeof(gps_data_t));
    
    uart_configure();
    
    // Cria as tasks
    xTaskCreate(gps_acquisition_task, "GPS Acquisition", 2048, NULL, 10, NULL);
    xTaskCreate(gps_parser_task, "GPS Parser", 4096, NULL, 9, NULL);
    xTaskCreate(gps_updater_task, "GPS Updater", 4096, NULL, 9, NULL);
    xTaskCreate(webserver_task, "Web Server", 4096, NULL, 8, NULL);
    xTaskCreate(gps_logger_task, "GPS Logger", 4096, NULL, 7, NULL);
    
    printf("Sistema GPS completo com mutex de proteção iniciado!\n");
    printf("Mutex criado para proteger dados globais\n");

    while (1) {
        static TickType_t last_show = 0;
        if (xTaskGetTickCount() - last_show > pdMS_TO_TICKS(100)) {
            show_current_data();
            last_show = xTaskGetTickCount();
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}