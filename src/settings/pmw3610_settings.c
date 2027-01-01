/*
 * Copyright (c) 2026 cormoran
 *
 * SPDX-License-Identifier: MIT
 */

/* Keep the existing <field>@<id> keys so Studio and stored values stay compatible. */
#include <stdio.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <cormoran/pmw3610/pmw3610_api.h>
#include <cormoran/pmw3610/pmw3610_settings.h>
#include <cormoran/pmw3610/pmw3610_settings_id.h>

#include <zmk/event_manager.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define DT_DRV_COMPAT cormoran_pmw3610

#define PMW3610_SETTINGS_SUBSYSTEM_ID "cormoran__pmw3610"

/* Sized for the longest field name. */
#define PMW3610_KEY_SIZE (sizeof("report_interval_min_ms@") + PMW3610_SETTINGS_ID_MAX_LEN)

/* The driver's Kconfig symbols do not exist without CONFIG_PMW3610, but this
 * file can still be built. Fall back to the Kconfig defaults. */
#if !IS_ENABLED(CONFIG_PMW3610)
#define CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS 128
#define CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS 5000
#define CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS 17000
#define CONFIG_PMW3610_REST1_SAMPLE_TIME_MS 40
#define CONFIG_PMW3610_REST2_SAMPLE_TIME_MS 100
#define CONFIG_PMW3610_REST3_SAMPLE_TIME_MS 500
#define CONFIG_PMW3610_REPORT_INTERVAL_MIN 0
#endif

/* The rest1/rest2 downshift ranges use the default sample time. The driver
 * clamps the value if the current sample time allows less. */
#define PMW3610_REST1_DOWNSHIFT_UNIT (16 * CONFIG_PMW3610_REST1_SAMPLE_TIME_MS)
#define PMW3610_REST2_DOWNSHIFT_UNIT (128 * CONFIG_PMW3610_REST2_SAMPLE_TIME_MS)

/* Defines pmw3610_<field>_<n>, whose key buffer is filled at boot. */
#define PMW3610_DEFINE_SETTING_TYPED(n, field, type, default_value, constraint)                    \
    static char field##_key_##n[PMW3610_KEY_SIZE];                                                 \
    ZMK_CUSTOM_SETTING_DEFINE(                                                                     \
        pmw3610_##field##_##n, PMW3610_SETTINGS_SUBSYSTEM_ID, field##_key_##n, type,               \
        default_value, ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,                              \
        ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE, ZMK_CUSTOM_SETTING_PERMISSION_SECURE, constraint);

#define PMW3610_DEFINE_SETTING(n, field, default_value, min, max)                                  \
    PMW3610_DEFINE_SETTING_TYPED(n, field, ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,                    \
                                 ZMK_CUSTOM_SETTING_VALUE_INT32(default_value),                    \
                                 ZMK_CUSTOM_SETTING_RANGE_INT32(min, max))

#define PMW3610_DEFINE_BOOL_SETTING(n, field, default_value)                                       \
    PMW3610_DEFINE_SETTING_TYPED(n, field, ZMK_CUSTOM_SETTING_VALUE_TYPE_BOOL,                     \
                                 ZMK_CUSTOM_SETTING_VALUE_BOOL(default_value),                     \
                                 ZMK_CUSTOM_SETTING_NO_CONSTRAINT)

#define PMW3610_INIT_KEY(n, field) snprintf(field##_key_##n, PMW3610_KEY_SIZE, #field "@%s", id)

#define PMW3610_DEFINE_SETTINGS(n)                                                                 \
    PMW3610_DEFINE_SETTING(n, cpi, DT_INST_PROP_OR(n, cpi, 600), 200, 3200)                        \
    PMW3610_DEFINE_SETTING(n, run_downshift_ms, CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS, 32, 8160)    \
    PMW3610_DEFINE_SETTING(n, rest1_downshift_ms, CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS,          \
                           PMW3610_REST1_DOWNSHIFT_UNIT, 255 * PMW3610_REST1_DOWNSHIFT_UNIT)       \
    PMW3610_DEFINE_SETTING(n, rest2_downshift_ms, CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS,          \
                           PMW3610_REST2_DOWNSHIFT_UNIT, 255 * PMW3610_REST2_DOWNSHIFT_UNIT)       \
    PMW3610_DEFINE_SETTING(n, rest1_sample_ms, CONFIG_PMW3610_REST1_SAMPLE_TIME_MS, 10, 2550)      \
    PMW3610_DEFINE_SETTING(n, rest2_sample_ms, CONFIG_PMW3610_REST2_SAMPLE_TIME_MS, 10, 2550)      \
    PMW3610_DEFINE_SETTING(n, rest3_sample_ms, CONFIG_PMW3610_REST3_SAMPLE_TIME_MS, 10, 2550)      \
    PMW3610_DEFINE_SETTING(n, report_interval_min_ms, CONFIG_PMW3610_REPORT_INTERVAL_MIN, 0, 1000) \
    PMW3610_DEFINE_BOOL_SETTING(n, force_awake, DT_INST_PROP(n, force_awake))                      \
    static int init_setting_keys_##n(void) {                                                       \
        char id[PMW3610_SETTINGS_ID_BUF_SIZE];                                                     \
        pmw3610_settings_id_resolve(DT_INST_PROP_OR(n, settings_id, NULL),                         \
                                    DT_NODE_PATH(DT_DRV_INST(n)), id);                             \
        PMW3610_INIT_KEY(n, cpi);                                                                  \
        PMW3610_INIT_KEY(n, run_downshift_ms);                                                     \
        PMW3610_INIT_KEY(n, rest1_downshift_ms);                                                   \
        PMW3610_INIT_KEY(n, rest2_downshift_ms);                                                   \
        PMW3610_INIT_KEY(n, rest1_sample_ms);                                                      \
        PMW3610_INIT_KEY(n, rest2_sample_ms);                                                      \
        PMW3610_INIT_KEY(n, rest3_sample_ms);                                                      \
        PMW3610_INIT_KEY(n, report_interval_min_ms);                                               \
        PMW3610_INIT_KEY(n, force_awake);                                                          \
        return 0;                                                                                  \
    }                                                                                              \
    SYS_INIT(init_setting_keys_##n, POST_KERNEL, 0);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE_SETTINGS)

#define PMW3610_SETTINGS_ENTRY(n)                                                                  \
    {                                                                                              \
        [PMW3610_SETTING_CPI] = &pmw3610_cpi_##n,                                                  \
        [PMW3610_SETTING_REPORT_INTERVAL_MIN] = &pmw3610_report_interval_min_ms_##n,               \
        [PMW3610_SETTING_RUN_DOWNSHIFT] = &pmw3610_run_downshift_ms_##n,                           \
        [PMW3610_SETTING_REST1_DOWNSHIFT] = &pmw3610_rest1_downshift_ms_##n,                       \
        [PMW3610_SETTING_REST2_DOWNSHIFT] = &pmw3610_rest2_downshift_ms_##n,                       \
        [PMW3610_SETTING_REST1_SAMPLE] = &pmw3610_rest1_sample_ms_##n,                             \
        [PMW3610_SETTING_REST2_SAMPLE] = &pmw3610_rest2_sample_ms_##n,                             \
        [PMW3610_SETTING_REST3_SAMPLE] = &pmw3610_rest3_sample_ms_##n,                             \
        [PMW3610_SETTING_FORCE_AWAKE] = &pmw3610_force_awake_##n,                                  \
    },

/* The same order as pmw3610_get_device(). */
static const struct zmk_custom_setting *const device_settings[][PMW3610_SETTING_COUNT] = {
    DT_INST_FOREACH_STATUS_OKAY(PMW3610_SETTINGS_ENTRY)};

const struct zmk_custom_setting *const *pmw3610_settings_get(size_t index) {
    return index < ARRAY_SIZE(device_settings) ? device_settings[index] : NULL;
}

static int set_force_awake(const struct device *dev, uint32_t value) {
    return pmw3610_set_force_awake(dev, value != 0);
}

static const struct {
    const char *field;
    int (*set)(const struct device *dev, uint32_t value);
} pmw3610_setters[] = {
    {"cpi", pmw3610_set_cpi_runtime},
    {"run_downshift_ms", pmw3610_set_run_downshift_ms},
    {"rest1_downshift_ms", pmw3610_set_rest1_downshift_ms},
    {"rest2_downshift_ms", pmw3610_set_rest2_downshift_ms},
    {"rest1_sample_ms", pmw3610_set_rest1_sample_ms},
    {"rest2_sample_ms", pmw3610_set_rest2_sample_ms},
    {"rest3_sample_ms", pmw3610_set_rest3_sample_ms},
    {"report_interval_min_ms", pmw3610_set_report_interval_min},
    {"force_awake", set_force_awake},
};

static void pmw3610_settings_apply_to_device(const struct device *dev, const char *changed_key) {
    char id[PMW3610_SETTINGS_ID_BUF_SIZE];
    if (pmw3610_get_device_id(dev, id, sizeof(id)) != 0) {
        return;
    }

    for (size_t i = 0; i < ARRAY_SIZE(pmw3610_setters); i++) {
        char key[PMW3610_KEY_SIZE];
        snprintf(key, sizeof(key), "%s@%s", pmw3610_setters[i].field, id);
        if (changed_key && strcmp(key, changed_key) != 0) {
            continue;
        }

        struct zmk_custom_setting_value value;
        if (zmk_custom_setting_read_by_key(PMW3610_SETTINGS_SUBSYSTEM_ID, key, &value) != 0) {
            continue;
        }
        uint32_t raw =
            value.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BOOL ? value.bool_value : value.int32_value;
        int ret = pmw3610_setters[i].set(dev, raw);
        if (ret < 0) {
            LOG_ERR("Failed to apply %s: %d", key, ret);
        }
    }
}

static void pmw3610_settings_apply_to_all_devices(const char *changed_key) {
    size_t count = pmw3610_device_count();
    for (size_t i = 0; i < count; i++) {
        pmw3610_settings_apply_to_device(pmw3610_get_device(i), changed_key);
    }
}

static int pmw3610_settings_event_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) != NULL) {
        pmw3610_settings_apply_to_all_devices(NULL);
        return 0;
    }

    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (!ev || !ev->setting) {
        return 0;
    }

    if (strncmp(ev->setting->custom_subsystem_id, PMW3610_SETTINGS_SUBSYSTEM_ID,
                CONFIG_ZMK_CUSTOM_SETTINGS_CUSTOM_SUBSYSTEM_ID_MAX_LEN) != 0) {
        return 0;
    }

    pmw3610_settings_apply_to_all_devices(ev->setting->key);
    return 0;
}

ZMK_LISTENER(pmw3610_settings, pmw3610_settings_event_listener);
ZMK_SUBSCRIPTION(pmw3610_settings, zmk_custom_setting_changed);
ZMK_SUBSCRIPTION(pmw3610_settings, zmk_custom_settings_initialized);
