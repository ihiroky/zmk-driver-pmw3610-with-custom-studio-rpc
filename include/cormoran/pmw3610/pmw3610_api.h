#pragma once

/**
 * @file pmw3610_api.h
 *
 * @brief Public API exposed by the PMW3610 driver for use by the custom
 * Studio RPC handler (and, in later phases, settings integration).
 *
 * This header intentionally does not depend on any nanopb/proto generated
 * types so it stays usable outside the studio RPC subsystem.
 *
 * When CONFIG_PMW3610 is disabled (e.g. native_sim with no devicetree node),
 * these functions are still declared so callers do not need to guard every
 * call site; the implementation in pmw3610.c is only compiled when
 * CONFIG_PMW3610 is enabled, and callers should be prepared for
 * pmw3610_device_count() == 0.
 */

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <cormoran/pmw3610/pmw3610_settings_id.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Number of PMW3610 device instances found in the devicetree. */
size_t pmw3610_device_count(void);

/** @brief Get the PMW3610 device instance at the given index.
 *
 * @param index Index in range [0, pmw3610_device_count()).
 * @return Device pointer, or NULL if index is out of range.
 */
const struct device *pmw3610_get_device(size_t index);

/** @brief Whether the given PMW3610 device has finished async init. */
bool pmw3610_is_ready(const struct device *dev);

/** @brief Last error code observed during async init (0 = no error). */
int pmw3610_get_init_error(const struct device *dev);

/** @brief Get this device's stable per-device settings id.
 *
 * Resolved once at pmw3610_init() from the devicetree `settings-id` property
 * (used verbatim, truncated to PMW3610_SETTINGS_ID_MAX_LEN) or, when absent,
 * a 4-hex-digit hash of the devicetree node's full path (stable across
 * devicetree reordering of sibling nodes). Used to build this device's
 * per-device custom setting keys ("<param>@<id>") and reported in GetInfo.
 *
 * @param dev PMW3610 device.
 * @param buf Output buffer, NUL-terminated on success.
 * @param buf_len Capacity of buf, in bytes (should be at least
 *   PMW3610_SETTINGS_ID_BUF_SIZE to avoid truncation).
 * @return 0 on success, -EINVAL for a NULL dev/buf or zero buf_len.
 */
int pmw3610_get_device_id(const struct device *dev, char *buf, size_t buf_len);

/** @brief Read a single register over SPI.
 *
 * @param dev PMW3610 device.
 * @param addr Register address.
 * @param value Output value.
 * @return 0 on success, negative errno on failure.
 */
int pmw3610_read_register(const struct device *dev, uint8_t addr, uint8_t *value);

/** @brief Sensor diagnostics snapshot (see PMW3610 datasheet registers). */
struct pmw3610_diagnostics {
    uint8_t squal;    /**< Surface quality, reg 0x06. */
    uint16_t shutter; /**< Shutter value, reg 0x07 (hi) / 0x08 (lo). */
    uint8_t pix_max;  /**< Maximum pixel value, reg 0x09. */
    uint8_t pix_avg;  /**< Average pixel value, reg 0x0A. */
    uint8_t pix_min;  /**< Minimum pixel value, reg 0x0B. */
};

/** @brief Read SQUAL/shutter/pixel diagnostics registers.
 *
 * @param dev PMW3610 device.
 * @param out Output diagnostics.
 * @return 0 on success, negative errno on failure (e.g. -ENODEV, -EBUSY if
 * not ready).
 */
int pmw3610_read_diagnostics(const struct device *dev, struct pmw3610_diagnostics *out);

/** @brief Snapshot of the current runtime configuration (see
 * struct pixart_runtime_config in pixart.h for field semantics). Duplicated
 * here so callers (e.g. the Studio RPC handler) don't need to include the
 * internal pixart.h.
 */
struct pmw3610_runtime_config {
    uint32_t cpi;
    bool swap_xy;
    bool invert_x;
    bool invert_y;
    bool force_awake;
    bool smart_algorithm;
    uint32_t run_downshift_ms;
    uint32_t rest1_downshift_ms;
    uint32_t rest2_downshift_ms;
    uint32_t rest1_sample_ms;
    uint32_t rest2_sample_ms;
    uint32_t rest3_sample_ms;
    uint32_t report_interval_min_ms;
};

/** @brief Read the current runtime configuration snapshot.
 *
 * @param dev PMW3610 device.
 * @param out Output config.
 * @return 0 on success, negative errno on failure (e.g. -ENODEV).
 */
int pmw3610_get_runtime_config(const struct device *dev, struct pmw3610_runtime_config *out);

/** @brief Request a CPI change without waiting for sensor I/O.
 *
 * Safe to call from any context, including the system workqueue. The sensor
 * queue applies the latest requested value, or the next init does if the
 * sensor is not ready yet.
 *
 * @return 0 if the request was accepted, -ENODEV if the device is missing or
 *   failed to initialize, -EINVAL if cpi is out of range. An SPI failure is
 *   not returned: it is logged and the sensor is reinitialized.
 */
int pmw3610_set_cpi_runtime(const struct device *dev, uint32_t cpi);

/** @brief Hold the sensor in RUN mode while the keyboard is active.
 *
 * Follows the same rules as pmw3610_set_cpi_runtime(). The hold ends when ZMK
 * becomes idle (CONFIG_ZMK_IDLE_TIMEOUT).
 */
int pmw3610_set_force_awake(const struct device *dev, bool enabled);

/*
 * Runtime setters for the power-saving timings and the report interval, all in
 * milliseconds. They follow the same rules as pmw3610_set_cpi_runtime().
 *
 * The valid rest1/rest2 downshift range depends on the matching sample time.
 * Out-of-range downshift values are clamped when written to the sensor;
 * pmw3610_get_runtime_config() reports the values in effect.
 */
int pmw3610_set_run_downshift_ms(const struct device *dev, uint32_t value);
int pmw3610_set_rest1_downshift_ms(const struct device *dev, uint32_t value);
int pmw3610_set_rest2_downshift_ms(const struct device *dev, uint32_t value);
int pmw3610_set_rest1_sample_ms(const struct device *dev, uint32_t value);
int pmw3610_set_rest2_sample_ms(const struct device *dev, uint32_t value);
int pmw3610_set_rest3_sample_ms(const struct device *dev, uint32_t value);
int pmw3610_set_report_interval_min(const struct device *dev, uint32_t value_ms);

#ifdef __cplusplus
}
#endif
