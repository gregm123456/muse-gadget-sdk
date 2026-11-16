/*
 * M5Stack AtomS3U + ENV III SHT30: Grove PORT.A uses SDA GPIO2 and SCL GPIO1,
 * SHT30 address 0x44. Pin roles are verified by M5Stack's AtomS3U pin map and
 * the M5GFX m5atoms3u board specification. Pressure from the QMP6988 is not
 * used.
 */
#include "atoms3u_sht30.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "atoms3u_sht30_protocol.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "stack_monitor.h"

#define SHT30_ADDR 0x44
#define SHT30_MEASURE_COMMAND 0x2400
#define SHT30_MEASURE_MS 20
#define POLL_MS 10000
#define STALE_US (30LL * 1000 * 1000)

enum { SENSOR_TEMPERATURE, SENSOR_HUMIDITY, SENSOR_COUNT };

static const struct {
    const char *name;
    const char *unit;
} SENSORS[SENSOR_COUNT] = {
    [SENSOR_TEMPERATURE] = {"temperature", "celsius"},
    [SENSOR_HUMIDITY] = {"humidity", "percent_rh"},
};

typedef struct {
    bool valid;
    float value;
    int64_t at_us;
} reading_t;

static const char *TAG = "link.atoms3u_sht30";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static reading_t s_readings[SENSOR_COUNT];
static i2c_master_dev_handle_t s_dev;

static void invalidate_readings(void)
{
    taskENTER_CRITICAL(&s_lock);
    memset(s_readings, 0, sizeof(s_readings));
    taskEXIT_CRITICAL(&s_lock);
}

static cJSON *readings_result(const reading_t *readings, int64_t now_us)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *payload = cJSON_CreateObject();
    if (!result || !payload) {
        cJSON_Delete(result);
        cJSON_Delete(payload);
        return NULL;
    }

    bool any = false;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        const reading_t *reading = &readings[i];
        if (!reading->valid || now_us - reading->at_us > STALE_US) {
            cJSON_AddNullToObject(payload, SENSORS[i].name);
            continue;
        }
        cJSON *sensor = cJSON_AddObjectToObject(payload, SENSORS[i].name);
        if (!sensor ||
            !cJSON_AddNumberToObject(sensor, "value", roundf(reading->value * 10.0f) / 10.0f) ||
            !cJSON_AddStringToObject(sensor, "unit", SENSORS[i].unit) ||
            !cJSON_AddNumberToObject(sensor, "age_s", (double)((now_us - reading->at_us) / 1000000))) {
            cJSON_Delete(result);
            cJSON_Delete(payload);
            return NULL;
        }
        any = true;
    }

    cJSON_AddBoolToObject(result, "ok", any);
    if (!any) {
        cJSON_Delete(payload);
        cJSON *error = cJSON_AddObjectToObject(result, "error");
        if (!error ||
            !cJSON_AddStringToObject(error, "code", "no_readings") ||
            !cJSON_AddStringToObject(error, "message",
                                     "no fresh ENV III SHT30 readings are available")) {
            cJSON_Delete(result);
            return NULL;
        }
        return result;
    }
    cJSON_AddItemToObject(result, "payload", payload);
    return result;
}

static bool poll_once(void)
{
    const uint8_t command[] = {SHT30_MEASURE_COMMAND >> 8, SHT30_MEASURE_COMMAND & 0xff};
    uint8_t raw[6];
    if (i2c_master_transmit(s_dev, command, sizeof(command), 100) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(SHT30_MEASURE_MS));
    if (i2c_master_receive(s_dev, raw, sizeof(raw), 100) != ESP_OK) return false;

    float temperature_c;
    float humidity_pct;
    if (!atoms3u_sht30_decode(raw, &temperature_c, &humidity_pct)) return false;

    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    s_readings[SENSOR_TEMPERATURE] = (reading_t){true, temperature_c, now};
    s_readings[SENSOR_HUMIDITY] = (reading_t){true, humidity_pct, now};
    taskEXIT_CRITICAL(&s_lock);
    return true;
}

static void sensors_task(void *arg)
{
    (void)arg;
    stack_monitor_t stack = STACK_MONITOR_INIT;
    bool failing = false;
    for (;;) {
        if (poll_once()) {
            if (failing) ESP_LOGI(TAG, "sensor reads recovered");
            failing = false;
        } else {
            invalidate_readings();
            if (!failing) ESP_LOGW(TAG, "SHT30 read failed; readings invalidated");
            failing = true;
        }
        stack_monitor_poll(&stack);
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

void atoms3u_sht30_init(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_NUM_2,
        .scl_io_num = GPIO_NUM_1,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    esp_err_t error = i2c_new_master_bus(&bus_config, &bus);
    if (error == ESP_OK && i2c_master_probe(bus, SHT30_ADDR, 100) != ESP_OK) {
        ESP_LOGW(TAG, "ENV III SHT30 not responding at 0x%02x; reads will report no data",
                 SHT30_ADDR);
    }
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SHT30_ADDR,
        .scl_speed_hz = 100000,
    };
    if (error == ESP_OK) error = i2c_master_bus_add_device(bus, &device_config, &s_dev);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "could not initialize ENV III I2C: %s", esp_err_to_name(error));
        if (bus) i2c_del_master_bus(bus);
        return;
    }
    if (xTaskCreate(sensors_task, "atoms3u_sht30", 3072, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to start the SHT30 polling task");
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return;
    }
    ESP_LOGI(TAG, "polling ENV III SHT30 at 0x%02x (SDA=2, SCL=1)", SHT30_ADDR);
}

cJSON *atoms3u_sht30_command(void)
{
    reading_t snapshot[SENSOR_COUNT];
    taskENTER_CRITICAL(&s_lock);
    memcpy(snapshot, s_readings, sizeof(snapshot));
    taskEXIT_CRITICAL(&s_lock);
    return readings_result(snapshot, esp_timer_get_time());
}
