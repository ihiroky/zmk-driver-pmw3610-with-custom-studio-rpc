/*
 * Copyright (c) 2027 ihiroky
 *
 * SPDX-License-Identifier: MIT
 *
 * Test only: see CONFIG_ZMK_PMW3610_SETTINGS_TEST.
 */

#include <string.h>

#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/iterable_sections.h>

#include <cormoran/pmw3610/pmw3610_request_exec.h>
#include <cormoran/pmw3610/pmw3610_settings.h>
#include <cormoran/zmk/custom_settings.h>
#include <zmk/event_manager.h>

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <cormoran/pmw3610/pmw3610_relay.h>
#include <zmk/split/transport/central.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define EXPECT(cond, name)                                                                         \
    do {                                                                                           \
        if (cond) {                                                                                \
            LOG_INF("PASS: %s", name);                                                             \
        } else {                                                                                   \
            LOG_ERR("FAIL: %s", name);                                                             \
        }                                                                                          \
    } while (0)

/* Settings storage in RAM. */
static struct record {
    char name[SETTINGS_MAX_NAME_LEN + 1];
    uint8_t data[16];
    size_t len;
} records[PMW3610_SETTING_COUNT + 1];

/* Writes from fail_from up to fail_to (exclusive) fail. */
static int writes;
static int fail_from;
static int fail_to;

/* Lets `after` writes succeed, then fails the next `count`. */
static void fail_writes(int after, int count) {
    fail_from = writes + after;
    fail_to = fail_from + count;
}

static ssize_t read_record(void *arg, void *data, size_t len) {
    const struct record *record = arg;
    size_t size = MIN(len, record->len);
    memcpy(data, record->data, size);
    return size;
}

static int test_load(struct settings_store *cs, const struct settings_load_arg *arg) {
    for (size_t i = 0; i < ARRAY_SIZE(records); i++) {
        if (records[i].name[0]) {
            settings_call_set_handler(records[i].name, records[i].len, read_record, &records[i],
                                      arg);
        }
    }
    return 0;
}

static int test_save(struct settings_store *cs, const char *name, const char *value, size_t len) {
    if (strncmp(name, "custom_settings/", strlen("custom_settings/")) != 0) {
        return 0;
    }
    int number = writes++;
    if (number >= fail_from && number < fail_to) {
        return -EIO;
    }
    struct record *record = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(records); i++) {
        if (strcmp(records[i].name, name) == 0) {
            record = &records[i];
            break;
        }
        if (!record && !records[i].name[0]) {
            record = &records[i];
        }
    }
    if (!record || len > sizeof(record->data)) {
        return -ENOMEM;
    }
    *record = (struct record){0};
    if (value) {
        strncpy(record->name, name, sizeof(record->name) - 1);
        memcpy(record->data, value, len);
        record->len = len;
    }
    return 0;
}

static const struct settings_store_itf store_itf = {.csi_load = test_load, .csi_save = test_save};
static struct settings_store store = {.cs_itf = &store_itf};

int settings_backend_init(void) {
    settings_dst_register(&store);
    settings_src_register(&store);
    return 0;
}

static cormoran_pmw3610_Response resp;
static const cormoran_pmw3610_SettingsState *const state = &resp.response_type.settings;
static const cormoran_pmw3610_SensorSettings *const values = &resp.response_type.settings.values;

static bool get(void) {
    const cormoran_pmw3610_Request req = {.which_request_type =
                                              cormoran_pmw3610_Request_get_settings_tag};
    return pmw3610_request_exec_handle(&req, &resp) &&
           resp.which_response_type == cormoran_pmw3610_Response_settings_tag;
}

static bool discard(void) {
    const cormoran_pmw3610_Request req = {.which_request_type =
                                              cormoran_pmw3610_Request_discard_tag};
    return pmw3610_request_exec_handle(&req, &resp) &&
           resp.which_response_type == cormoran_pmw3610_Response_settings_tag;
}

static bool send_apply(cormoran_pmw3610_ApplyRequest apply) {
    const cormoran_pmw3610_Request req = {.which_request_type = cormoran_pmw3610_Request_apply_tag,
                                          .request_type.apply = apply};
    return pmw3610_request_exec_handle(&req, &resp);
}

static bool apply_ok(cormoran_pmw3610_ApplyRequest apply) {
    return send_apply(apply) &&
           resp.which_response_type == cormoran_pmw3610_Response_settings_tag && !state->unsaved;
}

static bool apply_fails(cormoran_pmw3610_ApplyRequest apply, cormoran_pmw3610_ErrorCode code) {
    return send_apply(apply) && resp.which_response_type == cormoran_pmw3610_Response_error_tag &&
           resp.response_type.error.code == code;
}

#define APPLY(...)                                                                                 \
    (cormoran_pmw3610_ApplyRequest) { __VA_ARGS__ }
#define VALUES(...) .has_values = true, .values = {__VA_ARGS__}
#define SET(name, value) .has_##name = true, .name = value
#define REVISION(value) .has_expected_revision = true, .expected_revision = value
#define CODE(name) cormoran_pmw3610_ErrorCode_ERROR_CODE_##name

static void reload(void) {
    const struct zmk_custom_setting *const *settings = pmw3610_settings_get(0);
    for (size_t i = 0; i < PMW3610_SETTING_COUNT; i++) {
        zmk_custom_setting_discard(settings[i]);
    }
}

static void run(void) {
    const struct zmk_custom_setting *const *settings = pmw3610_settings_get(0);

    cormoran_pmw3610_Request info = {.which_request_type = cormoran_pmw3610_Request_get_info_tag};
    EXPECT(pmw3610_request_exec_handle(&info, &resp) &&
               resp.response_type.get_info.api_version == 1,
           "GetInfo reports the API version");

    EXPECT(get() && strcmp(state->settings_id, "ball") == 0 && values->has_cpi &&
               values->cpi == 800 && values->rest1_downshift_ms == 5000 &&
               values->rest2_sample_ms == 100 && !values->force_awake && !state->unsaved &&
               state->defaults.cpi == 800 && state->defaults.rest2_downshift_ms == 17000,
           "GetSettings returns the values and defaults");
    const uint32_t initial = state->revision;

    int before = writes;
    EXPECT(apply_ok(APPLY(VALUES(SET(cpi, 1200), SET(rest3_sample_ms, 600), SET(force_awake, true)),
                          REVISION(initial))) &&
               values->cpi == 1200 && values->rest3_sample_ms == 600 && values->force_awake &&
               values->run_downshift_ms == 128 && state->revision != initial &&
               writes == before + 3,
           "Apply stores the given settings only");
    const uint32_t current = state->revision;
    reload();
    EXPECT(get() && values->cpi == 1200 && values->force_awake && state->revision == current,
           "the settings remain after loading them again");

    before = writes;
    EXPECT(apply_ok(APPLY(VALUES(SET(cpi, 1200)))) && apply_ok(APPLY(0)) && writes == before,
           "Apply writes nothing if nothing changes");

    EXPECT(apply_fails(APPLY(VALUES(SET(cpi, 1400)), REVISION(initial)), CODE(CONFLICT)) &&
               apply_fails(APPLY(VALUES(SET(cpi, 1400)), REVISION(0)), CODE(CONFLICT)) && get() &&
               values->cpi == 1200,
           "Apply rejects an old revision");

    EXPECT(
        apply_fails(APPLY(VALUES(SET(run_downshift_ms, 256), SET(cpi, 3400))),
                    CODE(INVALID_ARGUMENT)) &&
            apply_fails(APPLY(VALUES(SET(cpi, 0xffffffff))), CODE(INVALID_ARGUMENT)) &&
            apply_fails(APPLY(VALUES(SET(cpi, 1300))), CODE(INVALID_ARGUMENT)) &&
            apply_fails(APPLY(VALUES(SET(rest3_sample_ms, 505))), CODE(INVALID_ARGUMENT)) &&
            apply_fails(APPLY(.device_index = 1, VALUES(SET(cpi, 1400))), CODE(INVALID_ARGUMENT)) &&
            get() && state->revision == current && writes == before,
        "Apply rejects a value or device that is not valid");

    EXPECT(apply_fails(APPLY(VALUES(SET(rest1_sample_ms, 400))), CODE(INVALID_ARGUMENT)) &&
               apply_fails(APPLY(VALUES(SET(rest2_sample_ms, 200))), CODE(INVALID_ARGUMENT)) &&
               apply_ok(APPLY(VALUES(SET(rest1_sample_ms, 400), SET(rest1_downshift_ms, 6400)))) &&
               apply_ok(APPLY(VALUES(SET(rest1_sample_ms, 40), SET(rest1_downshift_ms, 5000)))) &&
               state->revision == current,
           "Apply checks a downshift time against the new sample time");

    zmk_custom_setting_set_int32(settings[PMW3610_SETTING_RUN_DOWNSHIFT], 256,
                                 ZMK_CUSTOM_SETTING_WRITE_MODE_MEMORY);
    EXPECT(get() && state->unsaved && values->run_downshift_ms == 256 &&
               apply_fails(APPLY(VALUES(SET(cpi, 1400))), CODE(UNSAVED_CHANGES)) && discard() &&
               !state->unsaved && state->revision == current,
           "Apply refuses to store unsaved changes, and Discard drops them");

    const cormoran_pmw3610_ApplyRequest three =
        APPLY(VALUES(SET(cpi, 1600), SET(run_downshift_ms, 256), SET(rest3_sample_ms, 700)));
    fail_writes(0, 1);
    EXPECT(apply_fails(three, CODE(STORAGE_FAILED)) && get() && state->revision == current &&
               !state->unsaved,
           "a failure on the first write changes nothing");
    fail_writes(2, 1);
    EXPECT(apply_fails(three, CODE(STORAGE_FAILED)) && get() && state->revision == current &&
               !state->unsaved,
           "a failure on the last write restores the others");
    reload();
    EXPECT(get() && state->revision == current, "the restored settings are also in storage");
    fail_writes(2, 2);
    EXPECT(apply_fails(three, CODE(STATE_UNKNOWN)), "Apply reports a failure to restore");
    EXPECT(get() &&
               apply_ok(APPLY(VALUES(SET(cpi, 800), SET(run_downshift_ms, 128),
                                     SET(rest3_sample_ms, 500), SET(force_awake, false)),
                              REVISION(state->revision))) &&
               state->revision == initial,
           "Apply returns to the defaults");
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static int connected;

static int send_command(uint8_t source, struct zmk_split_transport_central_command cmd) {
    return 0;
}
static int get_available_source_ids(uint8_t *sources) {
    sources[0] = 0;
    return connected;
}
static int set_status_callback(zmk_split_transport_central_status_changed_cb_t cb) { return 0; }
static const struct zmk_split_transport_central_api transport_api = {
    .send_command = send_command,
    .get_available_source_ids = get_available_source_ids,
    .set_status_callback = set_status_callback,
};
ZMK_SPLIT_TRANSPORT_CENTRAL_REGISTER(test_central, &transport_api, 0);

static bool unavailable(uint32_t source) {
    const cormoran_pmw3610_Request req = {.which_request_type = cormoran_pmw3610_Request_apply_tag,
                                          .request_type.apply.source = source};
    pmw3610_relay_dispatch_request(source, &req, &resp);
    return resp.which_response_type == cormoran_pmw3610_Response_error_tag &&
           resp.response_type.error.code == CODE(PERIPHERAL_UNAVAILABLE);
}

static void run_central(void) {
    const cormoran_pmw3610_Request info = {.which_request_type =
                                               cormoran_pmw3610_Request_get_info_tag};
    connected = 0;
    EXPECT(unavailable(1) && pmw3610_relay_broadcast_request(&info) == 0,
           "a request fails if the peripheral is not connected");
    connected = 1;
    EXPECT(unavailable(2) && unavailable(PMW3610_SOURCE_ALL), "a request to another source fails");
    EXPECT(!unavailable(1) && resp.which_response_type == cormoran_pmw3610_Response_deferred_tag &&
               resp.response_type.deferred.request_id != 0 &&
               pmw3610_relay_broadcast_request(&info) != 0,
           "a request to a connected peripheral is relayed");
}
#endif

static int on_initialized(const zmk_event_t *event) {
    run();
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    run_central();
#endif
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pmw3610_settings_test, on_initialized);
ZMK_SUBSCRIPTION(pmw3610_settings_test, zmk_custom_settings_initialized);
