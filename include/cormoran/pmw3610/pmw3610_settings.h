/*
 * Copyright (c) 2027 ihiroky
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stddef.h>

#include <cormoran/zmk/custom_settings.h>

enum pmw3610_setting {
    PMW3610_SETTING_CPI,
    PMW3610_SETTING_REPORT_INTERVAL_MIN,
    PMW3610_SETTING_RUN_DOWNSHIFT,
    PMW3610_SETTING_REST1_DOWNSHIFT,
    PMW3610_SETTING_REST2_DOWNSHIFT,
    PMW3610_SETTING_REST1_SAMPLE,
    PMW3610_SETTING_REST2_SAMPLE,
    PMW3610_SETTING_REST3_SAMPLE,
    PMW3610_SETTING_FORCE_AWAKE,
    PMW3610_SETTING_COUNT,
};

/** @brief The settings of a device, indexed by enum pmw3610_setting.
 *
 * @param index The same index as for pmw3610_get_device().
 * @return NULL if there is no such device.
 */
const struct zmk_custom_setting *const *pmw3610_settings_get(size_t index);
