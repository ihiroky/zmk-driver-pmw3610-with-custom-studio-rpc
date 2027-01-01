/*
 * Copyright (c) 2027 ihiroky
 *
 * SPDX-License-Identifier: MIT
 */

#include <stdio.h>
#include <string.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include <cormoran/pmw3610/pmw3610_settings.h>

#include "pmw3610_settings_exec.h"

/* The sensor holds downshift times as 1 to 255 times these multiples of the sample time. */
#define REST1_DOWNSHIFT_SAMPLES 16
#define REST2_DOWNSHIFT_SAMPLES 128
#define DOWNSHIFT_MAX 255
/* The sensor rounds other values down. */
#define CPI_STEP 200
#define SAMPLE_STEP_MS 10

typedef const struct zmk_custom_setting *const *settings_t;

static void set_error(cormoran_pmw3610_Response *resp, cormoran_pmw3610_ErrorCode code,
                      const char *message) {
    resp->which_response_type = cormoran_pmw3610_Response_error_tag;
    resp->response_type.error = (cormoran_pmw3610_ErrorResponse){.code = code};
    snprintf(resp->response_type.error.message, sizeof(resp->response_type.error.message), "%s",
             message);
}

static struct zmk_custom_setting_value to_setting_value(enum pmw3610_setting item, uint32_t value) {
    if (item == PMW3610_SETTING_FORCE_AWAKE) {
        return (struct zmk_custom_setting_value)ZMK_CUSTOM_SETTING_VALUE_BOOL(value != 0);
    }
    return (struct zmk_custom_setting_value)ZMK_CUSTOM_SETTING_VALUE_INT32((int32_t)value);
}

static uint32_t from_setting_value(const struct zmk_custom_setting_value *value) {
    return value->type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BOOL ? value->bool_value
                                                             : (uint32_t)value->int32_value;
}

static int read_values(settings_t settings, bool defaults, uint32_t values[PMW3610_SETTING_COUNT]) {
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        struct zmk_custom_setting_value value;
        int ret = defaults ? zmk_custom_setting_read_default(settings[i], &value)
                           : zmk_custom_setting_read(settings[i], &value);
        if (ret < 0) {
            return ret;
        }
        values[i] = from_setting_value(&value);
    }
    return 0;
}

static cormoran_pmw3610_SensorSettings to_pb(const uint32_t values[PMW3610_SETTING_COUNT]) {
#define FIELD(name, item) .has_##name = true, .name = values[item]
    return (cormoran_pmw3610_SensorSettings){
        FIELD(cpi, PMW3610_SETTING_CPI),
        FIELD(report_interval_min_ms, PMW3610_SETTING_REPORT_INTERVAL_MIN),
        FIELD(run_downshift_ms, PMW3610_SETTING_RUN_DOWNSHIFT),
        FIELD(rest1_downshift_ms, PMW3610_SETTING_REST1_DOWNSHIFT),
        FIELD(rest2_downshift_ms, PMW3610_SETTING_REST2_DOWNSHIFT),
        FIELD(rest1_sample_ms, PMW3610_SETTING_REST1_SAMPLE),
        FIELD(rest2_sample_ms, PMW3610_SETTING_REST2_SAMPLE),
        FIELD(rest3_sample_ms, PMW3610_SETTING_REST3_SAMPLE),
        FIELD(force_awake, PMW3610_SETTING_FORCE_AWAKE),
    };
#undef FIELD
}

/* Overwrites the given values and returns which ones were given. */
static uint32_t merge_pb(const cormoran_pmw3610_SensorSettings *in,
                         uint32_t values[PMW3610_SETTING_COUNT]) {
    uint32_t given = 0;
#define FIELD(name, item)                                                                          \
    if (in->has_##name) {                                                                          \
        values[item] = in->name;                                                                   \
        given |= BIT(item);                                                                        \
    }
    FIELD(cpi, PMW3610_SETTING_CPI)
    FIELD(report_interval_min_ms, PMW3610_SETTING_REPORT_INTERVAL_MIN)
    FIELD(run_downshift_ms, PMW3610_SETTING_RUN_DOWNSHIFT)
    FIELD(rest1_downshift_ms, PMW3610_SETTING_REST1_DOWNSHIFT)
    FIELD(rest2_downshift_ms, PMW3610_SETTING_REST2_DOWNSHIFT)
    FIELD(rest1_sample_ms, PMW3610_SETTING_REST1_SAMPLE)
    FIELD(rest2_sample_ms, PMW3610_SETTING_REST2_SAMPLE)
    FIELD(rest3_sample_ms, PMW3610_SETTING_REST3_SAMPLE)
    FIELD(force_awake, PMW3610_SETTING_FORCE_AWAKE)
#undef FIELD
    return given;
}

static uint32_t revision_of(const uint32_t values[PMW3610_SETTING_COUNT]) {
    uint32_t crc = 0;
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        uint8_t bytes[sizeof(uint32_t)];
        sys_put_le32(values[i], bytes);
        crc = crc32_ieee_update(crc, bytes, sizeof(bytes));
    }
    return crc;
}

static bool describe(settings_t settings, uint32_t device_index, cormoran_pmw3610_Response *resp) {
    uint32_t values[PMW3610_SETTING_COUNT];
    uint32_t defaults[PMW3610_SETTING_COUNT];
    if (read_values(settings, false, values) < 0 || read_values(settings, true, defaults) < 0) {
        return false;
    }

    resp->which_response_type = cormoran_pmw3610_Response_settings_tag;
    cormoran_pmw3610_SettingsState *state = &resp->response_type.settings;
    *state = (cormoran_pmw3610_SettingsState){
        .device_index = device_index,
        .has_values = true,
        .values = to_pb(values),
        .has_defaults = true,
        .defaults = to_pb(defaults),
        .revision = revision_of(values),
    };
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        state->unsaved |= zmk_custom_setting_has_unsaved_value(settings[i]);
    }
    /* The keys are "<field>@<id>". */
    const char *id = strchr(settings[PMW3610_SETTING_CPI]->key, '@');
    snprintf(state->settings_id, sizeof(state->settings_id), "%s", id ? id + 1 : "");
    return true;
}

static bool downshift_fits(const uint32_t values[PMW3610_SETTING_COUNT], uint32_t given,
                           enum pmw3610_setting downshift, enum pmw3610_setting sample,
                           uint32_t samples) {
    if (!(given & (BIT(downshift) | BIT(sample)))) {
        return true;
    }
    const uint32_t unit = samples * values[sample];
    return values[downshift] >= unit && values[downshift] <= DOWNSHIFT_MAX * unit;
}

static const char *find_invalid(settings_t settings, const uint32_t values[PMW3610_SETTING_COUNT],
                                uint32_t given) {
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        const struct zmk_custom_setting_value value = to_setting_value(i, values[i]);
        if ((given & BIT(i)) && zmk_custom_setting_validate(settings[i], &value) < 0) {
            return "A value is out of range";
        }
    }
    if ((given & BIT(PMW3610_SETTING_CPI)) && values[PMW3610_SETTING_CPI] % CPI_STEP != 0) {
        return "The CPI must be a multiple of 200";
    }
    for (size_t i = PMW3610_SETTING_REST1_SAMPLE; i <= PMW3610_SETTING_REST3_SAMPLE; i++) {
        if ((given & BIT(i)) && values[i] % SAMPLE_STEP_MS != 0) {
            return "A sample time must be a multiple of 10 ms";
        }
    }
    if (!downshift_fits(values, given, PMW3610_SETTING_REST1_DOWNSHIFT,
                        PMW3610_SETTING_REST1_SAMPLE, REST1_DOWNSHIFT_SAMPLES) ||
        !downshift_fits(values, given, PMW3610_SETTING_REST2_DOWNSHIFT,
                        PMW3610_SETTING_REST2_SAMPLE, REST2_DOWNSHIFT_SAMPLES)) {
        return "A downshift time does not fit its sample time";
    }
    return NULL;
}

static int store(const struct zmk_custom_setting *setting, enum pmw3610_setting item,
                 uint32_t value) {
    const struct zmk_custom_setting_value stored = to_setting_value(item, value);
    int ret = zmk_custom_setting_write(setting, &stored, ZMK_CUSTOM_SETTING_WRITE_MODE_PERSIST);
    if (ret < 0) {
        /* The write leaves the new value in RAM. */
        zmk_custom_setting_discard(setting);
    }
    return ret;
}

/* Returns ERROR_CODE_UNSPECIFIED on success. */
static cormoran_pmw3610_ErrorCode store_all(settings_t settings,
                                            const uint32_t old[PMW3610_SETTING_COUNT],
                                            const uint32_t new[PMW3610_SETTING_COUNT]) {
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        if (old[i] == new[i] || store(settings[i], i, new[i]) == 0) {
            continue;
        }
        cormoran_pmw3610_ErrorCode code = cormoran_pmw3610_ErrorCode_ERROR_CODE_STORAGE_FAILED;
        while (i-- > 0) {
            if (old[i] != new[i] && store(settings[i], i, old[i]) < 0) {
                code = cormoran_pmw3610_ErrorCode_ERROR_CODE_STATE_UNKNOWN;
            }
        }
        return code;
    }
    return cormoran_pmw3610_ErrorCode_ERROR_CODE_UNSPECIFIED;
}

static void handle_apply(settings_t settings, const cormoran_pmw3610_ApplyRequest *req,
                         cormoran_pmw3610_Response *resp) {
    uint32_t old[PMW3610_SETTING_COUNT];
    /* This is also the answer if nothing has to change. */
    if (read_values(settings, false, old) < 0 || !describe(settings, req->device_index, resp)) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_UNSPECIFIED,
                  "Failed to read the settings");
        return;
    }

    uint32_t new[PMW3610_SETTING_COUNT];
    memcpy(new, old, sizeof(new));
    const uint32_t given = req->has_values ? merge_pb(&req->values, new) : 0;
    const char *invalid = find_invalid(settings, new, given);
    if (invalid) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_INVALID_ARGUMENT, invalid);
        return;
    }
    if (resp->response_type.settings.unsaved) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_UNSAVED_CHANGES,
                  "Save or discard the unsaved changes first");
        return;
    }
    if (req->has_expected_revision &&
        req->expected_revision != resp->response_type.settings.revision) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_CONFLICT,
                  "The settings changed since they were read");
        return;
    }

    /* The answer has the new values. A notification for each one would delay it on a split link. */
    zmk_custom_settings_notify_suppress_begin();
    const cormoran_pmw3610_ErrorCode code = store_all(settings, old, new);
    zmk_custom_settings_notify_suppress_end();

    if (code == cormoran_pmw3610_ErrorCode_ERROR_CODE_STORAGE_FAILED) {
        set_error(resp, code, "Failed to store the settings");
    } else if (code == cormoran_pmw3610_ErrorCode_ERROR_CODE_STATE_UNKNOWN) {
        set_error(resp, code, "Only some of the settings were stored");
    } else if (!describe(settings, req->device_index, resp)) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_STATE_UNKNOWN,
                  "Failed to read the stored settings");
    }
}

static void handle_discard(settings_t settings, uint32_t device_index,
                           cormoran_pmw3610_Response *resp) {
    bool failed = false;
    zmk_custom_settings_notify_suppress_begin();
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        if (zmk_custom_setting_has_unsaved_value(settings[i])) {
            failed |= zmk_custom_setting_discard(settings[i]) < 0;
        }
    }
    zmk_custom_settings_notify_suppress_end();
    if (failed || !describe(settings, device_index, resp)) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_STATE_UNKNOWN,
                  "Failed to read the stored settings");
    }
}

bool pmw3610_settings_exec_handle(const cormoran_pmw3610_Request *req,
                                  cormoran_pmw3610_Response *resp) {
    uint32_t device_index;
    switch (req->which_request_type) {
    case cormoran_pmw3610_Request_get_settings_tag:
        device_index = req->request_type.get_settings.device_index;
        break;
    case cormoran_pmw3610_Request_apply_tag:
        device_index = req->request_type.apply.device_index;
        break;
    case cormoran_pmw3610_Request_discard_tag:
        device_index = req->request_type.discard.device_index;
        break;
    default:
        return false;
    }

    settings_t settings = pmw3610_settings_get(device_index);
    if (!settings) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_INVALID_ARGUMENT, "No such device");
    } else if (req->which_request_type == cormoran_pmw3610_Request_apply_tag) {
        handle_apply(settings, &req->request_type.apply, resp);
    } else if (req->which_request_type == cormoran_pmw3610_Request_discard_tag) {
        handle_discard(settings, device_index, resp);
    } else if (!describe(settings, device_index, resp)) {
        set_error(resp, cormoran_pmw3610_ErrorCode_ERROR_CODE_UNSPECIFIED,
                  "Failed to read the settings");
    }
    return true;
}
