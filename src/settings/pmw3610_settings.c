/*
 * Copyright (c) 2026 cormoran
 *
 * SPDX-License-Identifier: MIT
 */

/* Keep the existing cpi@<id> key so Studio and stored CPI stay compatible. */
#include <stdio.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <cormoran/pmw3610/pmw3610_api.h>
#include <cormoran/pmw3610/pmw3610_settings_id.h>

#include <zmk/event_manager.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define DT_DRV_COMPAT cormoran_pmw3610

#define PMW3610_SETTINGS_SUBSYSTEM_ID "cormoran__pmw3610"

#define PMW3610_CPI_KEY_SIZE (sizeof("cpi@") + PMW3610_SETTINGS_ID_MAX_LEN)

#define PMW3610_DEFINE_CPI_SETTING(n)                                                              \
    static char cpi_key_##n[PMW3610_CPI_KEY_SIZE];                                                 \
    ZMK_CUSTOM_SETTING_DEFINE(                                                                     \
        pmw3610_cpi_##n, PMW3610_SETTINGS_SUBSYSTEM_ID, cpi_key_##n,                               \
        ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,                                                       \
        ZMK_CUSTOM_SETTING_VALUE_INT32(DT_INST_PROP_OR(n, cpi, 600)),                              \
        ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC, ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,     \
        ZMK_CUSTOM_SETTING_PERMISSION_SECURE, ZMK_CUSTOM_SETTING_RANGE_INT32(200, 3200));          \
    static int init_cpi_key_##n(void) {                                                            \
        char id[PMW3610_SETTINGS_ID_BUF_SIZE];                                                     \
        pmw3610_settings_id_resolve(DT_INST_PROP_OR(n, settings_id, NULL),                         \
                                    DT_NODE_PATH(DT_DRV_INST(n)), id);                             \
        snprintf(cpi_key_##n, sizeof(cpi_key_##n), "cpi@%s", id);                                  \
        return 0;                                                                                  \
    }                                                                                              \
    SYS_INIT(init_cpi_key_##n, POST_KERNEL, 0);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE_CPI_SETTING)

static void pmw3610_settings_apply_to_device(const struct device *dev, const char *changed_key) {
    char id[PMW3610_SETTINGS_ID_BUF_SIZE];
    if (pmw3610_get_device_id(dev, id, sizeof(id)) != 0) {
        return;
    }

    char key[PMW3610_CPI_KEY_SIZE];
    snprintf(key, sizeof(key), "cpi@%s", id);
    if (changed_key && strcmp(key, changed_key) != 0) {
        return;
    }

    struct zmk_custom_setting_value value;
    if (zmk_custom_setting_read_by_key(PMW3610_SETTINGS_SUBSYSTEM_ID, key, &value) == 0 &&
        value.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        int ret = pmw3610_set_cpi_runtime(dev, value.int32_value);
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
