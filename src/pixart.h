#pragma once

/**
 * @file pixart.h
 *
 * @brief Common header file for all optical motion sensor by PIXART
 */

#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <cormoran/pmw3610/pmw3610_settings_id.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Power-saving timings (ms) that can be changed at runtime. */
enum pixart_timing {
    PIXART_RUN_DOWNSHIFT,
    PIXART_REST1_DOWNSHIFT,
    PIXART_REST2_DOWNSHIFT,
    PIXART_REST1_SAMPLE,
    PIXART_REST2_SAMPLE,
    PIXART_REST3_SAMPLE,
    PIXART_TIMING_COUNT,
};

/* device data structure */
struct pixart_data {
    const struct device *dev;
    bool sw_smart_flag; // for pmw3610 smart algorithm

    struct gpio_callback irq_gpio_cb; // motion pin irq callback
    struct k_work trigger_work;
    struct k_work run_hold_work;
    struct k_work cpi_work;
    struct k_work timing_work;
    atomic_t active;      /* Keyboard activity, used by force_awake. */
    atomic_t force_awake; /* Hold RUN mode while the keyboard is active. */
    atomic_t run_held;    /* RUN mode is currently forced on the sensor. */

    /* Only the sensor worker can claim SPI. PM can suspend an idle sensor
     * without waiting for the worker on the system workqueue. */
    atomic_t io_state;
    atomic_t ready;
    atomic_t applied_cpi;
    atomic_t requested_cpi; /* Latest request; the sensor worker applies it. */
    atomic_t requested_timing[PIXART_TIMING_COUNT];
    atomic_t applied_timing[PIXART_TIMING_COUNT];
    atomic_t report_interval_min_ms; /* Host-side only, no SPI write needed. */

    struct k_work_delayable init_work; // the work structure for delayable init steps
    int async_init_step;
    int async_init_retry_count; // retry count for async init

    atomic_t err; /* Error code during async init. */

    /* Report accumulation state, moved here (was `static` in pmw3610.c) to
     * fix cross-talk between multiple sensor instances. */
    int64_t dx;
    int64_t dy;
    int64_t last_smp_time;
    int64_t last_rpt_time;

    /* Resolved once in pmw3610_init() from config->settings_id/dt_node_path
     * (see pmw3610_settings_id_resolve()) -- stable per-device id used to
     * build this device's custom setting keys and reported in GetInfo. */
    char device_id[PMW3610_SETTINGS_ID_BUF_SIZE];
};

// device config data structure
struct pixart_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec irq_gpio;
    uint16_t cpi;
    uint8_t evt_type;
    uint8_t x_input_code;
    uint8_t y_input_code;
    bool force_awake;
    bool disable_burst_read;
    /* NULL if the devicetree node has no `settings-id` property. */
    const char *settings_id;
    /* This node's devicetree full path (DT_NODE_PATH()), used to derive
     * device_id when settings_id is NULL. Always non-NULL. */
    const char *dt_node_path;
};

#ifdef __cplusplus
}
#endif

/**
 * @}
 */
