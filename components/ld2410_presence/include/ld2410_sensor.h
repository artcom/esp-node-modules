#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Callback function type for sensor state changes
 * 
 * @param presence true if presence detected, false if vacated
 * @param user_data User data passed during initialization
 */
typedef void (*sensor_state_callback_t)(bool presence, void *user_data);

/** Number of distance gates the LD2410/LD2410B/LD2410C protocol exposes (gates 0-8). */
#define LD2410_SENSOR_GATE_COUNT 9

/**
 * How long without a single data frame before the module is treated as
 * unreachable and said so in the log.
 *
 * Tied to the protocol's frame cadence rather than to any deployment
 * preference, which is why it lives here and not in the app config: the LD2410
 * streams a data frame roughly every 100 ms whether or not anyone is in the
 * zone, so 3 s is about thirty missed frames — long enough that a transient
 * UART hiccup doesn't cry wolf, short enough to be useful.
 */
#define LD2410_SENSOR_SILENCE_MS 3000

/**
 * @brief Configuration for LD2410 sensor
 */
typedef struct {
    bool use_20cm_resolution;       /**< true for 20cm resolution, false for 75cm */
    uint8_t max_distance_gates;     /**< Maximum distance gates (2-8) */
    /**
     * No-presence ("no-one window") timeout in seconds: how long after the
     * target is lost before the sensor reports "no target" (i.e. before
     * onZoneVacated fires). LD2410 factory default is 5s.
     */
    uint8_t no_presence_timeout_sec;
    /**
     * Per-gate moving-target sensitivity threshold [0-100], LD2410_SENSOR_GATE_COUNT
     * entries indexed by gate (0 = nearest). Lower values trigger more easily (more
     * sensitive); higher values require a stronger signal (less sensitive).
     * Pass NULL to leave the sensor's current/factory thresholds untouched.
     */
    const uint8_t *moving_sensitivity;
    /** Per-gate stationary-target sensitivity threshold [0-100]; same indexing/semantics
     *  as moving_sensitivity. Pass NULL to leave untouched. */
    const uint8_t *stationary_sensitivity;
    /** true to turn the sensor's onboard Bluetooth on, false to turn it off
     *  (used by the vendor's mobile config app; unrelated to the ESP32's
     *  own connectivity). Only a change restarts the module. */
    bool bluetooth_enabled;
    sensor_state_callback_t callback; /**< Callback for state changes */
    void *user_data;                /**< User data passed to callback */
} ld2410_sensor_config_t;

/**
 * Brings the sensor up: installs the UART driver on the first call, handshakes,
 * applies `config`, and starts the presence-monitoring task.
 *
 * Safe to call repeatedly, and returning false is not terminal — the UART
 * driver is installed only once (it cannot be reinstalled) and a later call
 * re-probes the module through config mode. A caller that gets false can
 * therefore just wait and try again until the sensor answers, which is what
 * an app should do: a disconnected or dead sensor no longer strands the node.
 */
bool ld2410_sensor_init(const ld2410_sensor_config_t *config);

/**
 * @brief Apply new tuning (resolution/gates/sensitivity/Bluetooth) to an already-initialized sensor
 *
 * Re-runs the config-mode/resolution/gates/sensitivity/Bluetooth sequence without
 * re-establishing UART communication or recreating the monitoring task.
 * `callback` and `user_data` in `config` are ignored — the callback set at
 * ld2410_sensor_init() stays in effect.
 *
 * @param config Pointer to sensor configuration structure (tuning fields only)
 * @return true on success, false if the sensor isn't initialized yet or a step failed
 */
bool ld2410_sensor_reconfigure(const ld2410_sensor_config_t *config);

/**
 * @brief Get current presence detection state
 * 
 * @return true if presence detected, false otherwise
 */
bool ld2410_sensor_get_presence(void);

/**
 * @brief Stop sensor monitoring and cleanup
 */
void ld2410_sensor_deinit(void);

#ifdef __cplusplus
}
#endif
