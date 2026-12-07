#include "ld2410_sensor.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

extern "C" {
    #include "ld2410c.h"
}

static const char *TAG = "LD2410_SENSOR";

static const uart_port_t SENSOR_UART_PORT = (uart_port_t)CONFIG_LD2410_UART_PORT_NUM;
static const int UART_RX_BUFFER_SIZE = 2048;
static const int COMMAND_TIMEOUT_MS = 1000;
static const size_t DATA_FRAME_BUFFER_SIZE = 64;

static ld2410c_handle_t *ld2410 = NULL;
static SemaphoreHandle_t ld2410_mutex = NULL;
static bool prev_presence = false;
static sensor_state_callback_t state_callback = NULL;
static void *callback_user_data = NULL;
static TaskHandle_t sensor_task_handle = NULL;

typedef enum {
    SETTING_UNCHANGED,
    SETTING_CHANGED,
    SETTING_FAILED,
} setting_outcome_t;

// The driver does no locking, and every command flushes the RX buffer before
// it reads its ACK. The monitoring task and ld2410_sensor_reconfigure() run on
// different tasks, so each UART exchange holds this mutex.
static void lock_sensor(void)
{
    xSemaphoreTake(ld2410_mutex, portMAX_DELAY);
}

static void unlock_sensor(void)
{
    xSemaphoreGive(ld2410_mutex);
}

typedef enum {
    FRAME_PRESENCE,
    FRAME_VACANCY,
    FRAME_NONE,
} frame_report_t;

static frame_report_t read_presence_frame(void)
{
    uint8_t frame[DATA_FRAME_BUFFER_SIZE];
    size_t frame_len = 0;

    lock_sensor();
    esp_err_t read_result = ld2410c_read_data_frame(ld2410, frame, sizeof(frame), &frame_len);
    unlock_sensor();

    if (read_result != ESP_OK) {
        return FRAME_NONE;
    }

    ld2410c_target_data_t target;
    if (ld2410c_parse_target_data(frame, frame_len, &target) != ESP_OK) {
        return FRAME_NONE;
    }
    return ld2410c_target_is_present(target.state) ? FRAME_PRESENCE : FRAME_VACANCY;
}

// Sensor monitoring task.
//
// Zone state is derived only from data frames that actually arrived. Silence
// is not a presence report: it says nothing about the room, only that we
// cannot hear the module — so it is reported as its own fault instead of
// being folded into the zone state. See "Silence is not vacancy" in README.md.
static void ld2410_monitoring_task(void *arg)
{
    int64_t last_frame_ms = esp_timer_get_time() / 1000;
    bool responding = true;

    while (1)
    {
        frame_report_t report = read_presence_frame();
        int64_t now_ms = esp_timer_get_time() / 1000;

        if (report != FRAME_NONE)
        {
            int64_t silent_ms = now_ms - last_frame_ms;
            last_frame_ms = now_ms;

            if (!responding)
            {
                responding = true;
                ESP_LOGW(TAG, "Sensor responding again after %lld ms of silence", (long long)silent_ms);
            }

            bool new_presence = report == FRAME_PRESENCE;

            if (prev_presence != new_presence)
            {
                prev_presence = new_presence;
                ESP_LOGI(TAG, "Presence changed: %s", new_presence ? "OCCUPIED" : "VACATED");

                if (state_callback != NULL)
                {
                    state_callback(new_presence, callback_user_data);
                }
            }
        }
        else if (responding && (now_ms - last_frame_ms) >= LD2410_SENSOR_SILENCE_MS)
        {
            // Logged once on the edge. The zone state is left where the last
            // real frame put it: ld2410_sensor_get_presence() keeps returning
            // that until the module speaks again.
            responding = false;
            ESP_LOGE(TAG, "Sensor stopped responding — no data frame for %d ms (check the UART wiring). "
                          "Zone state held at %s; no further presence events until it answers.",
                     LD2410_SENSOR_SILENCE_MS, prev_presence ? "OCCUPIED" : "VACATED");
        }

        // Yields to the reconfigure task between frames; the read itself
        // blocks until the next frame (~100 ms) or the command timeout.
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Records a config step that the module did not acknowledge, for the outcome
// line below. Kept as a name list rather than a count because "which step"
// is the whole diagnostic: a timed-out gate write leaves the previous
// thresholds in force, which looks identical to a successful apply unless
// the log says otherwise.
static void note_failed_step(char *buf, size_t len, const char *step)
{
    size_t used = strlen(buf);
    snprintf(buf + used, len - used, "%s%s", used ? ", " : "", step);
}

static uint8_t resolution_in_cm(bool use_20cm_resolution)
{
    return use_20cm_resolution ? 20 : 75;
}

static setting_outcome_t apply_resolution(bool use_20cm_resolution)
{
    ld2410c_resolution_t desired = use_20cm_resolution ? LD2410C_RESOLUTION_020M : LD2410C_RESOLUTION_075M;
    ld2410c_resolution_t current;

    if (ld2410c_get_distance_resolution(ld2410, &current) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to request current resolution");
        return SETTING_FAILED;
    }
    if (current == desired) {
        ESP_LOGD(TAG, "Resolution already set to %dcm", resolution_in_cm(use_20cm_resolution));
        return SETTING_UNCHANGED;
    }
    if (ld2410c_set_distance_resolution(ld2410, desired) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set resolution");
        return SETTING_FAILED;
    }
    ESP_LOGI(TAG, "Resolution changed to %dcm - requires sensor restart", resolution_in_cm(use_20cm_resolution));
    return SETTING_CHANGED;
}

static setting_outcome_t apply_bluetooth(bool bluetooth_enabled)
{
    bool currently_enabled;

    if (ld2410c_get_bluetooth(ld2410, &currently_enabled) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to query Bluetooth state");
        return SETTING_FAILED;
    }
    if (currently_enabled == bluetooth_enabled) {
        ESP_LOGD(TAG, "Bluetooth already %s", bluetooth_enabled ? "on" : "off");
        return SETTING_UNCHANGED;
    }
    if (ld2410c_set_bluetooth(ld2410, bluetooth_enabled) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set Bluetooth %s", bluetooth_enabled ? "on" : "off");
        return SETTING_FAILED;
    }
    ESP_LOGI(TAG, "Bluetooth turned %s - requires sensor restart", bluetooth_enabled ? "on" : "off");
    return SETTING_CHANGED;
}

static bool apply_gate_sensitivities(const ld2410_sensor_config_t *config)
{
    bool all_gates_applied = true;
    for (uint8_t gate = 0; gate < LD2410_SENSOR_GATE_COUNT; gate++) {
        if (ld2410c_set_gate_sensitivity(ld2410, gate, config->moving_sensitivity[gate],
                                         config->stationary_sensitivity[gate]) != ESP_OK) {
            all_gates_applied = false;
        }
    }
    return all_gates_applied;
}

static bool end_config_mode(void)
{
    if (ld2410c_end_config(ld2410) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to exit config mode");
        return false;
    }
    ESP_LOGD(TAG, "Configuration saved");
    return true;
}

// Resolution and Bluetooth only take effect after a restart, which also ends
// config mode.
static bool restart_sensor(void)
{
    ESP_LOGI(TAG, "Restarting sensor to apply resolution / Bluetooth change...");
    if (ld2410c_restart(ld2410) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send restart command");
        ld2410c_end_config(ld2410);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(LD2410C_RESTART_DELAY_MS));
    return true;
}

// Enters config mode, applies resolution/gates/sensitivity/Bluetooth from `config`,
// then exits config mode (or restarts the sensor if resolution or Bluetooth changed).
// Callable both at init and later, to hot-apply new tuning without
// reinstalling the UART or recreating the monitoring task.
// Caller holds the sensor lock.
static bool apply_sensor_config(const ld2410_sensor_config_t *config)
{
    char failed[96] = "";
    uint8_t resolution_cm = resolution_in_cm(config->use_20cm_resolution);

    if (ld2410c_enable_config(ld2410) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enter config mode");
        return false;
    }
    ESP_LOGD(TAG, "Entered config mode");

    setting_outcome_t resolution = apply_resolution(config->use_20cm_resolution);
    if (resolution == SETTING_FAILED) {
        note_failed_step(failed, sizeof(failed), "resolution");
    }

    if (ld2410c_set_max_gate_and_duration(ld2410, config->max_distance_gates, config->max_distance_gates,
                                          config->no_presence_timeout_sec) == ESP_OK) {
        ESP_LOGD(TAG, "Detection range: 0-%dcm (%d gates × %dcm), no-presence timeout: %ds",
                 config->max_distance_gates * resolution_cm, config->max_distance_gates,
                 resolution_cm, config->no_presence_timeout_sec);
    } else {
        ESP_LOGE(TAG, "Failed to set max gates / no-presence timeout");
        note_failed_step(failed, sizeof(failed), "gates/timeout");
    }

    if (config->moving_sensitivity != NULL && config->stationary_sensitivity != NULL) {
        if (apply_gate_sensitivities(config)) {
            ESP_LOGD(TAG, "Gate sensitivity thresholds set");
        } else {
            ESP_LOGE(TAG, "Failed to set gate sensitivity thresholds for one or more gates");
            note_failed_step(failed, sizeof(failed), "gate sensitivity");
        }
    }

    setting_outcome_t bluetooth = apply_bluetooth(config->bluetooth_enabled);
    if (bluetooth == SETTING_FAILED) {
        note_failed_step(failed, sizeof(failed), "bluetooth");
    }

    bool restart_required = resolution == SETTING_CHANGED || bluetooth == SETTING_CHANGED;
    bool config_mode_left = restart_required ? restart_sensor() : end_config_mode();
    if (!config_mode_left) {
        return false;
    }

    // The single outcome line for the whole block: what the sensor is now
    // doing, in the terms the test plan and an operator care about.
    // Everything above is per-step confirmation at DEBUG
    // (esp_log_level_set("LD2410_SENSOR", ESP_LOG_DEBUG) to see it).
    //
    // It must not claim readiness it cannot vouch for. Each step above logs
    // its own ERROR, but those scroll past, and a config write that the
    // module never acknowledged leaves the PREVIOUS value in force — a node
    // running on stale gate thresholds while the log said "Sensor ready" is
    // indistinguishable from one that applied cleanly. So the outcome line
    // states the requested values and, when any step failed, says at WARN
    // which ones may not actually be in effect.
    if (failed[0] == '\0') {
        ESP_LOGI(TAG, "Sensor ready: %dcm x %d gates (0-%dcm), vacate after %ds, BT %s",
                 resolution_cm, config->max_distance_gates,
                 config->max_distance_gates * resolution_cm,
                 config->no_presence_timeout_sec,
                 config->bluetooth_enabled ? "on" : "off");
    } else {
        ESP_LOGW(TAG, "Sensor applied with failures (%s) — those values are NOT in effect, "
                      "the module kept its previous ones. Requested: %dcm x %d gates (0-%dcm), "
                      "vacate after %ds, BT %s. A live Bluetooth session to the module (vendor "
                      "app) is the usual cause: it answers the phone instead of the UART and "
                      "commands time out. Disconnect it and re-send the config change.",
                 failed, resolution_cm, config->max_distance_gates,
                 config->max_distance_gates * resolution_cm,
                 config->no_presence_timeout_sec,
                 config->bluetooth_enabled ? "on" : "off");
    }

    return true;
}

static bool install_sensor_uart(void)
{
    if (uart_is_driver_installed(SENSOR_UART_PORT)) {
        return true;
    }

    uart_config_t uart_config = {};
    uart_config.baud_rate = CONFIG_LD2410_UART_BAUD_RATE;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(SENSOR_UART_PORT, UART_RX_BUFFER_SIZE, 0, 0, NULL, 0);
    if (err == ESP_OK) {
        err = uart_param_config(SENSOR_UART_PORT, &uart_config);
    }
    if (err == ESP_OK) {
        err = uart_set_pin(SENSOR_UART_PORT, CONFIG_LD2410_UART_TX, CONFIG_LD2410_UART_RX,
                           UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART setup failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool create_sensor_handle(void)
{
    if (ld2410 != NULL) {
        return true;
    }

    ld2410_mutex = xSemaphoreCreateMutex();
    ld2410 = ld2410c_init(SENSOR_UART_PORT, COMMAND_TIMEOUT_MS);
    if (ld2410_mutex == NULL || ld2410 == NULL) {
        ESP_LOGE(TAG, "Out of memory allocating the LD2410 handle");
        return false;
    }
    return true;
}

static bool start_monitoring_task(void)
{
    if (sensor_task_handle != NULL) {
        return true;
    }

    BaseType_t task_created = xTaskCreate(
        ld2410_monitoring_task,
        "ld2410_monitor",
        4096,
        NULL,
        10,
        &sensor_task_handle
    );
    if (task_created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create monitoring task");
        return false;
    }
    return true;
}

// Also the reachability probe: the firmware query needs an ACK in config mode.
static bool log_firmware_version(void)
{
    if (ld2410c_enable_config(ld2410) != ESP_OK) {
        return false;
    }

    ld2410c_firmware_ver_t version;
    esp_err_t version_result = ld2410c_read_firmware_version(ld2410, &version);
    ld2410c_end_config(ld2410);

    if (version_result != ESP_OK) {
        return false;
    }
    ESP_LOGI(TAG, "Sensor firmware V%x.%02x.%08lx", version.major, version.minor, (unsigned long)version.patch);
    return true;
}

bool ld2410_sensor_init(const ld2410_sensor_config_t *config)
{
    if (config == NULL) {
        ESP_LOGE(TAG, "Configuration cannot be NULL");
        return false;
    }

    state_callback = config->callback;
    callback_user_data = config->user_data;

    if (!create_sensor_handle() || !install_sensor_uart()) {
        return false;
    }

    // Before the monitoring task exists, so no lock is needed yet.
    if (sensor_task_handle == NULL && !log_firmware_version()) {
        ESP_LOGE(TAG, "Failed to communicate with the sensor");
        return false;
    }

    ESP_LOGD(TAG, "Configuring sensor parameters...");
    lock_sensor();
    bool applied = apply_sensor_config(config);
    unlock_sensor();
    if (!applied) {
        // On a retry this is where an absent or silent sensor shows up:
        // entering config mode needs an ACK from the module.
        ESP_LOGE(TAG, "Sensor did not answer — still unreachable");
        return false;
    }

    return start_monitoring_task();
}

bool ld2410_sensor_reconfigure(const ld2410_sensor_config_t *config)
{
    if (config == NULL) {
        ESP_LOGE(TAG, "Configuration cannot be NULL");
        return false;
    }
    if (ld2410 == NULL) {
        ESP_LOGE(TAG, "Sensor not initialized — call ld2410_sensor_init() first");
        return false;
    }

    ESP_LOGI(TAG, "Applying new sensor tuning...");
    lock_sensor();
    bool applied = apply_sensor_config(config);
    unlock_sensor();
    return applied;
}

bool ld2410_sensor_get_presence(void)
{
    return prev_presence;
}

void ld2410_sensor_deinit(void)
{
    if (sensor_task_handle != NULL) {
        // Taken first so the task is never deleted while it holds the lock.
        lock_sensor();
        vTaskDelete(sensor_task_handle);
        sensor_task_handle = NULL;
        unlock_sensor();
    }

    state_callback = NULL;
    callback_user_data = NULL;

    ESP_LOGI(TAG, "Sensor deinitialized");
}
