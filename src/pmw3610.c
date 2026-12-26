/*
 * Copyright (c) 2022 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT cormoran_pmw3610

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/input/input.h>
#include <zephyr/init.h>
#include <zephyr/pm/device.h>
#include <zmk/keymap.h>
#include <zmk/activity.h>
#include <zmk/events/activity_state_changed.h>
#if IS_ENABLED(CONFIG_PMW3610_RUN_HOLD_USB)
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>
#endif
#include "pmw3610.h"
#include <cormoran/pmw3610/pmw3610_api.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pmw3610, CONFIG_PMW3610_LOG_LEVEL);

/* This worker owns the sensor's SPI sequences and motion accumulators. */
static struct k_work_q sensor_queue;
K_THREAD_STACK_DEFINE(sensor_stack, CONFIG_PMW3610_WORKQUEUE_STACK_SIZE);

enum sensor_io_state {
    SENSOR_IDLE,
    SENSOR_BUSY,
    SENSOR_SUSPENDED,
};

static int sensor_queue_init(void) {
    static const struct k_work_queue_config config = {.name = "PMW3610"};
    k_work_queue_start(&sensor_queue, sensor_stack, K_THREAD_STACK_SIZEOF(sensor_stack),
                       CONFIG_SYSTEM_WORKQUEUE_PRIORITY, &config);
    return 0;
}

SYS_INIT(sensor_queue_init, POST_KERNEL, 0);

struct sensor_request {
    struct k_work work;
    const struct device *dev;
    int (*execute)(const struct device *, void *);
    void *arg;
    int result;
};

static void sensor_request_run(struct k_work *work) {
    struct sensor_request *request = CONTAINER_OF(work, struct sensor_request, work);
    request->result = request->execute(request->dev, request->arg);
}

/* Studio and split relay may wait for a result. The system queue must stay
 * available to scan keys, including while the sensor's SPI is stalled. */
static int sensor_call(const struct device *dev, int (*execute)(const struct device *, void *),
                       void *arg) {
    if (k_is_in_isr()) {
        return -EWOULDBLOCK;
    }
    if (k_current_get() == k_work_queue_thread_get(&sensor_queue)) {
        return execute(dev, arg);
    }
    if (k_current_get() == k_work_queue_thread_get(&k_sys_work_q)) {
        return -EWOULDBLOCK;
    }

    struct sensor_request request = {.dev = dev, .execute = execute, .arg = arg};
    struct k_work_sync sync;
    k_work_init(&request.work, sensor_request_run);
    int ret = k_work_submit_to_queue(&sensor_queue, &request.work);
    if (ret < 0) {
        return ret;
    }
    k_work_flush(&request.work, &sync);
    return request.result;
}

//////// Sensor initialization steps definition //////////
// init is done in non-blocking manner (i.e., async), a //
// delayable work is defined for this purpose           //
enum pmw3610_init_step {
    ASYNC_INIT_STEP_POWER_UP,  // reset cs line and assert power-up reset
    ASYNC_INIT_STEP_CLEAR_OB1, // clear observation1 register for self-test check
    ASYNC_INIT_STEP_CHECK_OB1, // check the value of observation1 register after self-test check
    ASYNC_INIT_STEP_CONFIGURE, // set other registes like cpi and donwshift time (run, rest1, rest2)
                               // and clear motion registers

    ASYNC_INIT_STEP_COUNT // end flag
};

/* Timings (in ms) needed in between steps to allow each step finishes succussfully. */
// - Since MCU is not involved in the sensor init process, i is allowed to do other tasks.
//   Thus, k_sleep or delayed schedule can be used.
static const int32_t async_init_delay[ASYNC_INIT_STEP_COUNT] = {
    [ASYNC_INIT_STEP_POWER_UP] = 10 + CONFIG_PMW3610_INIT_POWER_UP_EXTRA_DELAY_MS, // >10ms needed
    [ASYNC_INIT_STEP_CLEAR_OB1] =
        200,                          // 150 us required, test shows too short,
                                      // also power-up reset is added in this step, thus using 50 ms
    [ASYNC_INIT_STEP_CHECK_OB1] = 50, // 10 ms required in spec,
                                      // test shows too short,
                                      // especially when integrated with display,
                                      // > 50ms is needed
    [ASYNC_INIT_STEP_CONFIGURE] = 0,
};

static int pmw3610_async_init_power_up(const struct device *dev);
static int pmw3610_async_init_clear_ob1(const struct device *dev);
static int pmw3610_async_init_check_ob1(const struct device *dev);
static int pmw3610_async_init_configure(const struct device *dev);

static int (*const async_init_fn[ASYNC_INIT_STEP_COUNT])(const struct device *dev) = {
    [ASYNC_INIT_STEP_POWER_UP] = pmw3610_async_init_power_up,
    [ASYNC_INIT_STEP_CLEAR_OB1] = pmw3610_async_init_clear_ob1,
    [ASYNC_INIT_STEP_CHECK_OB1] = pmw3610_async_init_check_ob1,
    [ASYNC_INIT_STEP_CONFIGURE] = pmw3610_async_init_configure,
};

//////// Function definitions //////////

static int pmw3610_read(const struct device *dev, uint8_t addr, uint8_t *value, uint8_t len) {
    const struct pixart_config *cfg = dev->config;
    const struct spi_buf tx_buf = {.buf = &addr, .len = sizeof(addr)};
    const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
    struct spi_buf rx_buf[] = {
        {
            .buf = NULL,
            .len = sizeof(addr),
        },
        {
            .buf = value,
            .len = len,
        },
    };
    const struct spi_buf_set rx = {.buffers = rx_buf, .count = ARRAY_SIZE(rx_buf)};
    return spi_transceive_dt(&cfg->spi, &tx, &rx);
}

static int pmw3610_read_reg(const struct device *dev, uint8_t addr, uint8_t *value) {
    return pmw3610_read(dev, addr, value, 1);
}

static int pmw3610_write_reg(const struct device *dev, uint8_t addr, uint8_t value) {
    const struct pixart_config *cfg = dev->config;
    uint8_t write_buf[] = {addr | SPI_WRITE_BIT, value};
    const struct spi_buf tx_buf = {
        .buf = write_buf,
        .len = sizeof(write_buf),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };
    return spi_write_dt(&cfg->spi, &tx);
}

static int pmw3610_write(const struct device *dev, uint8_t reg, uint8_t val) {
    int err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    if (err) {
        return err;
    }
    k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    err = pmw3610_write_reg(dev, reg, val);
    int clock_err =
        pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    return err ? err : clock_err;
}

/* Called on the sensor queue with I/O claimed. */
static int pmw3610_write_cpi(const struct device *dev, uint32_t cpi) {
    /* Set resolution with CPI step of 200 cpi
     * 0x1: 200 cpi (minimum cpi)
     * 0x2: 400 cpi
     * 0x3: 600 cpi
     * :
     */

    if ((cpi > PMW3610_MAX_CPI) || (cpi < PMW3610_MIN_CPI)) {
        LOG_ERR("CPI value %u out of range", cpi);
        return -EINVAL;
    }

    // Convert CPI to register value
    uint8_t value = (cpi / 200);
    LOG_INF("Setting CPI to %u (reg value 0x%x)", cpi, value);

    int err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    if (err) {
        return err;
    }
    k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    err = pmw3610_write_reg(dev, 0x7F, 0xFF);
    if (!err) {
        err = pmw3610_write_reg(dev, PMW3610_REG_RES_STEP, value);
    }

    /* Restore the navigation page even when setting the resolution failed. */
    int page_err = pmw3610_write_reg(dev, 0x7F, 0x00);
    int clock_err =
        pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    if (err) {
        return err;
    }
    return page_err ? page_err : clock_err;
}

/* Set sampling rate in each mode (in ms) */
static int pmw3610_set_sample_time(const struct device *dev, uint8_t reg_addr,
                                   uint32_t sample_time) {
    uint32_t maxtime = 2550;
    uint32_t mintime = 10;
    if ((sample_time > maxtime) || (sample_time < mintime)) {
        LOG_WRN("Sample time %u out of range [%u, %u]", sample_time, mintime, maxtime);
        return -EINVAL;
    }

    uint8_t value = sample_time / mintime;
    LOG_INF("Set sample time to %u ms (reg value: 0x%x)", sample_time, value);

    /* The sample time is (reg_value * mintime ) ms. 0x00 is rounded to 0x1 */
    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change sample time");
    }

    return err;
}

/* Set downshift time in ms.
 *
 * NOTE: The unit of run-mode downshift is related to pos mode rate, which is
 * hard coded to be 4 ms (configured in pmw3610_async_init_configure). The
 * unit of rest1/rest2 downshift depends on the *current* rest1/rest2 sample
 * time respectively, so the caller passes the currently configured sample
 * time in `sample_time_ms` (unused for PMW3610_REG_RUN_DOWNSHIFT).
 *
 * `time_ms` is clamped to what the register can hold for that sample time, and
 * updated to the clamped value. The two are separate settings, so a valid
 * sample time change must not leave the sensor unable to initialize. */
static int pmw3610_set_downshift_time(const struct device *dev, uint8_t reg_addr, uint32_t *time_ms,
                                      uint32_t sample_time_ms) {
    uint32_t maxtime;
    uint32_t mintime;

    switch (reg_addr) {
    case PMW3610_REG_RUN_DOWNSHIFT:
        /*
         * Run downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                      * 8 * pos-rate (fixed to 4ms)
         */
        maxtime = 8160; // 32 * 255;
        mintime = 32;   // hard-coded in pmw3610_async_init_configure
        break;

    case PMW3610_REG_REST1_DOWNSHIFT:
        /*
         * Rest1 downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                        * 16 * Rest1_sample_period (default 40 ms)
         */
        maxtime = 255 * 16 * sample_time_ms;
        mintime = 16 * sample_time_ms;
        break;

    case PMW3610_REG_REST2_DOWNSHIFT:
        /*
         * Rest2 downshift time = PMW3610_REG_REST2_DOWNSHIFT
         *                        * 128 * Rest2 rate (default 100 ms)
         */
        maxtime = 255 * 128 * sample_time_ms;
        mintime = 128 * sample_time_ms;
        break;

    default:
        LOG_ERR("Not supported");
        return -ENOTSUP;
    }

    uint32_t time = CLAMP(*time_ms, mintime, maxtime);
    if (time != *time_ms) {
        LOG_WRN("Downshift time %u out of range (%u - %u), using %u", *time_ms, mintime, maxtime,
                time);
        *time_ms = time;
    }

    __ASSERT_NO_MSG((mintime > 0) && (maxtime / mintime <= UINT8_MAX));

    /* Convert time to register value */
    uint8_t value = time / mintime;

    LOG_INF("Set downshift time to %u ms (reg value 0x%x)", time, value);

    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change downshift time");
    }

    return err;
}

/* Write all timings. Called on the sensor queue with I/O claimed. */
static int pmw3610_write_timings(const struct device *dev) {
    struct pixart_data *data = dev->data;
    uint32_t timing[PIXART_TIMING_COUNT];
    for (size_t i = 0; i < PIXART_TIMING_COUNT; i++) {
        timing[i] = atomic_get(&data->requested_timing[i]);
    }

    int err = pmw3610_set_sample_time(dev, PMW3610_REG_REST1_RATE, timing[PIXART_REST1_SAMPLE]);
    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST2_RATE, timing[PIXART_REST2_SAMPLE]);
    }
    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST3_RATE, timing[PIXART_REST3_SAMPLE]);
    }
    /* Downshift register units depend on the sample times. */
    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT,
                                         &timing[PIXART_RUN_DOWNSHIFT], 0);
    }
    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT,
                                         &timing[PIXART_REST1_DOWNSHIFT],
                                         timing[PIXART_REST1_SAMPLE]);
    }
    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT,
                                         &timing[PIXART_REST2_DOWNSHIFT],
                                         timing[PIXART_REST2_SAMPLE]);
    }
    if (err) {
        return err;
    }

    for (size_t i = 0; i < PIXART_TIMING_COUNT; i++) {
        atomic_set(&data->applied_timing[i], timing[i]);
    }
    return 0;
}

static bool pmw3610_run_hold_wanted(const struct pixart_data *data) {
#if IS_ENABLED(CONFIG_PMW3610_RUN_HOLD_USB)
    if (zmk_usb_is_powered()) {
        return true;
    }
#endif
    return atomic_get(&data->force_awake) && atomic_get(&data->active);
}

/* Force RUN mode or release it. Called on the sensor queue with I/O claimed. */
static int pmw3610_update_run_hold(const struct device *dev) {
    struct pixart_data *data = dev->data;
    bool hold = pmw3610_run_hold_wanted(data);
    if (hold == (bool)atomic_get(&data->run_held)) {
        return 0;
    }

    uint8_t value;
    int err = pmw3610_read_reg(dev, PMW3610_REG_PERFORMANCE, &value);
    if (err) {
        LOG_ERR("Can't read performance register: %d", err);
        return err;
    }

    /* Bits 7:4 are 0xF to force RUN mode and 0x0 for normal operation. */
    value = (value & 0x0F) | (hold ? 0xF0 : 0x00);
    err = pmw3610_write(dev, PMW3610_REG_PERFORMANCE, value);
    if (err) {
        LOG_ERR("Can't write performance register: %d", err);
        return err;
    }
    LOG_INF("Set performance register (reg value 0x%x)", value);
    atomic_set(&data->run_held, hold);
    return 0;
}

static int pmw3610_set_interrupt(const struct device *dev, const bool en) {
    const struct pixart_config *config = dev->config;
    int ret = gpio_pin_interrupt_configure_dt(&config->irq_gpio,
                                              en ? GPIO_INT_LEVEL_ACTIVE : GPIO_INT_DISABLE);
    if (ret < 0) {
        LOG_ERR("can't set interrupt");
    }
    return ret;
}

static int pmw3610_async_init_power_up(const struct device *dev) {
    int ret = pmw3610_write_reg(dev, PMW3610_REG_POWER_UP_RESET, PMW3610_POWERUP_CMD_RESET);
    if (ret < 0) {
        return ret;
    }
    return 0;
}

static int pmw3610_async_init_clear_ob1(const struct device *dev) {
    return pmw3610_write(dev, PMW3610_REG_OBSERVATION, 0x00);
}

static int pmw3610_async_init_check_ob1(const struct device *dev) {
    uint8_t value;
    int err = pmw3610_read_reg(dev, PMW3610_REG_OBSERVATION, &value);
    if (err) {
        LOG_ERR("Can't do self-test");
        return err;
    }

    if ((value & 0x0F) != 0x0F) {
        LOG_ERR("Failed self-test (0x%x)", value);
        return -EINVAL;
    }

    uint8_t product_id = 0x01;
    err = pmw3610_read_reg(dev, PMW3610_REG_PRODUCT_ID, &product_id);
    if (err) {
        LOG_ERR("Cannot obtain product id");
        return err;
    }

    if (product_id != PMW3610_PRODUCT_ID) {
        LOG_ERR("Incorrect product id 0x%x (expecting 0x%x)!", product_id, PMW3610_PRODUCT_ID);
        return -EIO;
    }

    return 0;
}

static int pmw3610_async_init_configure(const struct device *dev) {
    int err = 0;
    struct pixart_data *data = dev->data;

    // clear motion registers first (required in datasheet)
    for (uint8_t reg = 0x02; (reg <= 0x05) && !err; reg++) {
        uint8_t buf[1];
        err = pmw3610_read_reg(dev, reg, buf);
    }

    if (!err) {
        err = pmw3610_update_run_hold(dev);
    }

    if (!err) {
        uint32_t cpi = atomic_get(&data->requested_cpi);
        err = pmw3610_write_cpi(dev, cpi);
        if (!err) {
            atomic_set(&data->applied_cpi, cpi);
        }
    }

    if (!err) {
        err = pmw3610_write_timings(dev);
    }

    if (err) {
        LOG_ERR("Config the sensor failed");
        return err;
    }

    return 0;
}

static void pmw3610_init_step(struct pixart_data *data) {
    const struct device *dev = data->dev;
    int current_step = data->async_init_step;
    LOG_INF("PMW3610 async init step %d", current_step);

    if (current_step >= ASYNC_INIT_STEP_COUNT) {
        LOG_ERR("Invalid async init step %d", current_step);
        return;
    }

    int err = async_init_fn[current_step](dev);
    atomic_set(&data->err, err);
    if (err) {
        if (data->async_init_retry_count < 10) {
            data->async_init_retry_count++;
            data->async_init_step = 0;
            LOG_WRN("PMW3610 async init step %d failed, retrying from "
                    "beginning(%d/10)",
                    current_step, data->async_init_retry_count);
            k_work_schedule_for_queue(&sensor_queue, &data->init_work,
                                      K_MSEC(async_init_delay[current_step]));
            return;
        }
        LOG_ERR("PMW3610 initialization failed in step %d", current_step);
    } else {
        int next_step = ++data->async_init_step;

        if (next_step == ASYNC_INIT_STEP_COUNT) {
            atomic_set(&data->ready, true); // sensor is ready to work
            LOG_INF("PMW3610 initialized");
            pmw3610_set_interrupt(dev, true);
        } else if (next_step < ASYNC_INIT_STEP_COUNT) {
            k_work_schedule_for_queue(&sensor_queue, &data->init_work,
                                      K_MSEC(async_init_delay[next_step]));
        }
    }
}

static void pmw3610_async_init(struct k_work *work) {
    struct pixart_data *data =
        CONTAINER_OF(k_work_delayable_from_work(work), struct pixart_data, init_work);
    if (atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        pmw3610_init_step(data);
        atomic_set(&data->io_state, SENSOR_IDLE);
    }
}

static int pmw3610_report_data(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    uint8_t buf[PMW3610_BURST_SIZE];

    uint32_t report_interval_min_ms = atomic_get(&data->report_interval_min_ms);
    int64_t now = k_uptime_get();

    if (!config->disable_burst_read) {
        // Burst mode requires cs pin to reset
        int err = pmw3610_read(dev, PMW3610_REG_MOTION_BURST, buf, sizeof(buf));
        if (err) {
            return err;
        }
    } else {
        for (size_t i = 0; i < PMW3610_BURST_SIZE; i++) {
            int err = pmw3610_read(dev, PMW3610_REG_MOTION + i, &buf[i], 1);
            if (err) {
                return err;
            }
        }
    }
    // LOG_HEXDUMP_DBG(buf, sizeof(buf), "buf");

// 12-bit two's complement value to int16_t
// adapted from https://stackoverflow.com/questions/70802306/convert-a-12-bit-signed-number-in-c
#define TOINT16(val, bits) (((struct { int16_t value : bits; }){val}).value)

    int16_t x = TOINT16((buf[PMW3610_X_L_POS] + ((buf[PMW3610_XY_H_POS] & 0xF0) << 4)), 12);
    int16_t y = TOINT16((buf[PMW3610_Y_L_POS] + ((buf[PMW3610_XY_H_POS] & 0x0F) << 8)), 12);
    LOG_DBG("x/y: %d/%d", x, y);

    if (IS_ENABLED(CONFIG_PMW3610_SWAP_XY)) {
        int16_t a = x;
        x = y;
        y = a;
    }
    if (IS_ENABLED(CONFIG_PMW3610_INVERT_X)) {
        x = -x;
    }
    if (IS_ENABLED(CONFIG_PMW3610_INVERT_Y)) {
        y = -y;
    }

    if (IS_ENABLED(CONFIG_PMW3610_SMART_ALGORITHM)) {
        int16_t shutter =
            ((int16_t)(buf[PMW3610_SHUTTER_H_POS] & 0x01) << 8) + buf[PMW3610_SHUTTER_L_POS];
        if (data->sw_smart_flag && shutter < 45 && pmw3610_write(dev, 0x32, 0x00) == 0) {
            data->sw_smart_flag = false;
        }
        if (!data->sw_smart_flag && shutter > 45 && pmw3610_write(dev, 0x32, 0x80) == 0) {
            data->sw_smart_flag = true;
        }
    }

    if (report_interval_min_ms > 0) {
        // purge accumulated delta, if last sampled had not been reported on last report tick
        if (now - data->last_smp_time >= report_interval_min_ms) {
            data->dx = 0;
            data->dy = 0;
        }
        data->last_smp_time = now;
    }

    // accumulate delta until report in next iteration
    data->dx += x;
    data->dy += y;

    if (report_interval_min_ms > 0) {
        // strict to report inerval
        if (now - data->last_rpt_time < report_interval_min_ms) {
            return 0;
        }
    }

    // fetch report value
    int16_t rx = (int16_t)CLAMP(data->dx, INT16_MIN, INT16_MAX);
    int16_t ry = (int16_t)CLAMP(data->dy, INT16_MIN, INT16_MAX);
    bool have_x = rx != 0;
    bool have_y = ry != 0;

    if (have_x || have_y) {
        if (report_interval_min_ms > 0) {
            data->last_rpt_time = now;
        }
        data->dx = 0;
        data->dy = 0;
        if (have_x) {
            input_report(dev, config->evt_type, config->x_input_code, rx, !have_y, K_NO_WAIT);
        }
        if (have_y) {
            input_report(dev, config->evt_type, config->y_input_code, ry, true, K_NO_WAIT);
        }
    }

    return 0;
}

static void pmw3610_gpio_callback(const struct device *gpiob, struct gpio_callback *cb,
                                  uint32_t pins) {
    struct pixart_data *data = CONTAINER_OF(cb, struct pixart_data, irq_gpio_cb);
    const struct device *dev = data->dev;
    pmw3610_set_interrupt(dev, false);
    k_work_submit_to_queue(&sensor_queue, &data->trigger_work);
}

static void pmw3610_work_callback(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, trigger_work);
    const struct device *dev = data->dev;
    if (atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        if (atomic_get(&data->ready)) {
            pmw3610_report_data(dev);
            pmw3610_set_interrupt(dev, true);
        }
        atomic_set(&data->io_state, SENSOR_IDLE);
    }
}

static int pmw3610_enable_irq(const struct device *dev) {
    int err;
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;

    err = gpio_pin_configure_dt(&config->irq_gpio, GPIO_INPUT);
    if (err) {
        LOG_ERR("Cannot configure IRQ GPIO");
        return err;
    }
    err = gpio_add_callback(config->irq_gpio.port, &data->irq_gpio_cb);
    if (err) {
        LOG_ERR("Cannot add IRQ GPIO callback");
    }

    return err;
}

static int pmw3610_disable_irq(const struct device *dev) {
    const struct pixart_config *config = dev->config;
    struct pixart_data *data = dev->data;
    int ret = pmw3610_set_interrupt(dev, false);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_pin_configure_dt(&config->irq_gpio, GPIO_DISCONNECTED);
    if (ret < 0) {
        return ret;
    }
    ret = gpio_remove_callback(config->irq_gpio.port, &data->irq_gpio_cb);
    return ret;
}

static void pmw3610_restart_init(struct pixart_data *data) {
    data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
    data->async_init_retry_count = 0;
    data->sw_smart_flag = false;
    data->dx = 0;
    data->dy = 0;
    data->last_smp_time = 0;
    data->last_rpt_time = 0;
    atomic_clear(&data->run_held); /* The power-up reset releases RUN mode. */
    atomic_set(&data->io_state, SENSOR_IDLE);
    k_work_reschedule_for_queue(&sensor_queue, &data->init_work,
                                K_MSEC(async_init_delay[ASYNC_INIT_STEP_POWER_UP]));
}

static int pmw3610_resume(const struct device *dev) {
    struct pixart_data *data = dev->data;
    int err = pmw3610_enable_irq(dev);
    if (err) {
        return err;
    }

    pmw3610_restart_init(data);
    return 0;
}

static void pmw3610_run_hold_work(struct k_work *work);
static void pmw3610_cpi_work(struct k_work *work);
static void pmw3610_timing_work(struct k_work *work);

static int pmw3610_init(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    int err;

    if (!spi_is_ready_dt(&config->spi)) {
        LOG_ERR("%s is not ready", config->spi.bus->name);
        return -ENODEV;
    }

    // init device pointer
    data->dev = dev;

    // init smart algorithm flag;
    data->sw_smart_flag = false;

    pmw3610_settings_id_resolve(config->settings_id, config->dt_node_path, data->device_id);

    atomic_set(&data->requested_cpi, config->cpi);
    atomic_set(&data->applied_cpi, config->cpi);
    static const uint32_t default_timing[PIXART_TIMING_COUNT] = {
        [PIXART_RUN_DOWNSHIFT] = CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS,
        [PIXART_REST1_DOWNSHIFT] = CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS,
        [PIXART_REST2_DOWNSHIFT] = CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS,
        [PIXART_REST1_SAMPLE] = CONFIG_PMW3610_REST1_SAMPLE_TIME_MS,
        [PIXART_REST2_SAMPLE] = CONFIG_PMW3610_REST2_SAMPLE_TIME_MS,
        [PIXART_REST3_SAMPLE] = CONFIG_PMW3610_REST3_SAMPLE_TIME_MS,
    };
    for (size_t i = 0; i < PIXART_TIMING_COUNT; i++) {
        atomic_set(&data->requested_timing[i], default_timing[i]);
        atomic_set(&data->applied_timing[i], default_timing[i]);
    }
    atomic_set(&data->report_interval_min_ms, CONFIG_PMW3610_REPORT_INTERVAL_MIN);
    atomic_set(&data->io_state, SENSOR_SUSPENDED);
    atomic_set(&data->active, true);
    atomic_set(&data->force_awake, config->force_awake);

    // init trigger handler work
    k_work_init(&data->trigger_work, pmw3610_work_callback);
    k_work_init(&data->run_hold_work, pmw3610_run_hold_work);
    k_work_init(&data->cpi_work, pmw3610_cpi_work);
    k_work_init(&data->timing_work, pmw3610_timing_work);

    // Setup delayable and non-blocking init jobs, including following steps:
    // 1. power reset
    // 2. upload initial settings
    // 3. other configs like cpi, downshift time, sample time etc.
    // The sensor is ready to work (i.e., data->ready=true after the above steps
    // are finished)
    k_work_init_delayable(&data->init_work, pmw3610_async_init);

    if (!device_is_ready(config->irq_gpio.port)) {
        LOG_ERR("IRQ GPIO device not ready");
        return -ENODEV;
    }
    gpio_init_callback(&data->irq_gpio_cb, pmw3610_gpio_callback, BIT(config->irq_gpio.pin));
    err = pmw3610_resume(dev);
    return err;
}

static int pmw3610_attr_set(const struct device *dev, enum sensor_channel chan,
                            enum sensor_attribute attr, const struct sensor_value *val) {
    if (chan != SENSOR_CHAN_ALL || (uint32_t)attr != PMW3610_ATTR_CPI) {
        return -ENOTSUP;
    }

    return pmw3610_set_cpi_runtime(dev, PMW3610_SVALUE_TO_CPI(*val));
}

static const struct sensor_driver_api pmw3610_driver_api = {
    .attr_set = pmw3610_attr_set,
};

#if IS_ENABLED(CONFIG_PM_DEVICE)

static int pmw3610_suspend(const struct device *dev) {
    struct pixart_data *data = dev->data;
    /* The sensor stays powered in deep sleep, so never leave it in forced RUN
     * mode. The event that ends the hold has already queued its release. */
    if (atomic_get(&data->run_held) ||
        !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_SUSPENDED)) {
        /* ZMK retries sleep on the next activity timer tick. */
        return -EBUSY;
    }

    int ret = pmw3610_disable_irq(dev);
    if (ret < 0) {
        atomic_set(&data->io_state, SENSOR_IDLE);
        pmw3610_set_interrupt(dev, atomic_get(&data->ready));
        return ret;
    }
    k_work_cancel_delayable(&data->init_work);
    atomic_clear(&data->ready);
    return 0;
}

static int pmw3610_pm_action(const struct device *dev, enum pm_device_action action) {
    LOG_DBG("pmw3610_pm_action %d", action);
    switch (action) {
    case PM_DEVICE_ACTION_SUSPEND:
        return pmw3610_suspend(dev);
    case PM_DEVICE_ACTION_RESUME:
        return pmw3610_resume(dev);
    default:
        return -ENOTSUP;
    }
    return 0;
}

#endif // IS_ENABLED(CONFIG_PM_DEVICE)

#define PMW3610_SPI_MODE                                                                           \
    (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_TRANSFER_MSB)

#define PMW3610_DEFINE(n)                                                                          \
    static struct pixart_data data##n;                                                             \
    static const struct pixart_config config##n = {                                                \
        .spi = SPI_DT_SPEC_INST_GET(n, PMW3610_SPI_MODE, 0),                                       \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .cpi = DT_PROP(DT_DRV_INST(n), cpi),                                                       \
        .evt_type = DT_PROP(DT_DRV_INST(n), evt_type),                                             \
        .x_input_code = DT_PROP(DT_DRV_INST(n), x_input_code),                                     \
        .y_input_code = DT_PROP(DT_DRV_INST(n), y_input_code),                                     \
        .force_awake = DT_PROP(DT_DRV_INST(n), force_awake),                                       \
        .disable_burst_read = DT_PROP(DT_DRV_INST(n), disable_burst_read),                         \
        .settings_id = DT_PROP_OR(DT_DRV_INST(n), settings_id, NULL),                              \
        .dt_node_path = DT_NODE_PATH(DT_DRV_INST(n)),                                              \
    };                                                                                             \
    PM_DEVICE_DT_INST_DEFINE(n, pmw3610_pm_action);                                                \
    DEVICE_DT_INST_DEFINE(n, pmw3610_init, PM_DEVICE_DT_INST_GET(n), &data##n, &config##n,         \
                          POST_KERNEL, CONFIG_INPUT_PMW3610_INIT_PRIORITY, &pmw3610_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE)

#define GET_PMW3610_DEV(node_id) DEVICE_DT_GET(node_id),

static const struct device *pmw3610_devs[] = {
    DT_FOREACH_STATUS_OKAY(cormoran_pmw3610, GET_PMW3610_DEV)};

static int pmw3610_run_hold_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *activity = as_zmk_activity_state_changed(eh);

    for (size_t i = 0; i < ARRAY_SIZE(pmw3610_devs); i++) {
        const struct device *dev = pmw3610_devs[i];
        struct pixart_data *data = dev->data;
        if (!device_is_ready(dev)) {
            continue;
        }
        if (activity) {
            atomic_set(&data->active, activity->state == ZMK_ACTIVITY_ACTIVE);
        }
        k_work_submit_to_queue(&sensor_queue, &data->run_hold_work);
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pmw3610_run_hold, pmw3610_run_hold_listener);
ZMK_SUBSCRIPTION(pmw3610_run_hold, zmk_activity_state_changed);
#if IS_ENABLED(CONFIG_PMW3610_RUN_HOLD_USB)
ZMK_SUBSCRIPTION(pmw3610_run_hold, zmk_usb_conn_state_changed);
#endif

//////// Public API (see include/cormoran/pmw3610/pmw3610_api.h) //////////

size_t pmw3610_device_count(void) { return ARRAY_SIZE(pmw3610_devs); }

const struct device *pmw3610_get_device(size_t index) {
    if (index >= ARRAY_SIZE(pmw3610_devs)) {
        return NULL;
    }
    return pmw3610_devs[index];
}

bool pmw3610_is_ready(const struct device *dev) {
    if (!dev) {
        return false;
    }
    struct pixart_data *data = dev->data;
    return atomic_get(&data->ready);
}

int pmw3610_get_device_id(const struct device *dev, char *buf, size_t buf_len) {
    if (!dev || !buf || buf_len == 0) {
        return -EINVAL;
    }
    struct pixart_data *data = dev->data;
    strncpy(buf, data->device_id, buf_len - 1);
    buf[buf_len - 1] = '\0';
    return 0;
}

int pmw3610_get_init_error(const struct device *dev) {
    if (!dev) {
        return -ENODEV;
    }
    struct pixart_data *data = dev->data;
    return atomic_get(&data->err);
}

struct register_read {
    uint8_t address;
    uint8_t *value;
};

static int read_register(const struct device *dev, void *arg) {
    struct pixart_data *data = dev->data;
    struct register_read *read = arg;
    if (!atomic_get(&data->ready) || !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        return -EBUSY;
    }
    int ret = pmw3610_read_reg(dev, read->address, read->value);
    atomic_set(&data->io_state, SENSOR_IDLE);
    return ret;
}

int pmw3610_read_register(const struct device *dev, uint8_t addr, uint8_t *value) {
    if (!dev || !value) {
        return -EINVAL;
    }
    struct register_read read = {.address = addr, .value = value};
    return sensor_call(dev, read_register, &read);
}

static int read_diagnostics(const struct device *dev, void *arg) {
    struct pixart_data *data = dev->data;
    struct pmw3610_diagnostics *out = arg;
    if (!atomic_get(&data->ready) || !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        return -EBUSY;
    }

    uint8_t squal, shutter_hi, shutter_lo, pix_max, pix_avg, pix_min;
    int err;

    do {
        if ((err = pmw3610_read_reg(dev, PMW3610_REG_SQUAL, &squal)) != 0) {
            break;
        }
        if ((err = pmw3610_read_reg(dev, PMW3610_REG_SHUTTER_HIGHER, &shutter_hi)) != 0) {
            break;
        }
        if ((err = pmw3610_read_reg(dev, PMW3610_REG_SHUTTER_LOWER, &shutter_lo)) != 0) {
            break;
        }
        if ((err = pmw3610_read_reg(dev, PMW3610_REG_PIX_MAX, &pix_max)) != 0) {
            break;
        }
        if ((err = pmw3610_read_reg(dev, PMW3610_REG_PIX_AVG, &pix_avg)) != 0) {
            break;
        }
        err = pmw3610_read_reg(dev, PMW3610_REG_PIX_MIN, &pix_min);
    } while (0);
    atomic_set(&data->io_state, SENSOR_IDLE);

    if (err) {
        return err;
    }

    out->squal = squal;
    out->shutter = ((uint16_t)(shutter_hi & 0x01) << 8) + shutter_lo;
    out->pix_max = pix_max;
    out->pix_avg = pix_avg;
    out->pix_min = pix_min;
    return 0;
}

int pmw3610_read_diagnostics(const struct device *dev, struct pmw3610_diagnostics *out) {
    if (!dev || !out) {
        return -EINVAL;
    }
    return sensor_call(dev, read_diagnostics, out);
}

int pmw3610_get_runtime_config(const struct device *dev, struct pmw3610_runtime_config *out) {
    if (!dev || !out) {
        return -ENODEV;
    }
    struct pixart_data *data = dev->data;

    *out = (struct pmw3610_runtime_config){
        .cpi = atomic_get(&data->applied_cpi),
        .swap_xy = IS_ENABLED(CONFIG_PMW3610_SWAP_XY),
        .invert_x = IS_ENABLED(CONFIG_PMW3610_INVERT_X),
        .invert_y = IS_ENABLED(CONFIG_PMW3610_INVERT_Y),
        .force_awake = atomic_get(&data->force_awake),
        .smart_algorithm = IS_ENABLED(CONFIG_PMW3610_SMART_ALGORITHM),
        .run_downshift_ms = atomic_get(&data->applied_timing[PIXART_RUN_DOWNSHIFT]),
        .rest1_downshift_ms = atomic_get(&data->applied_timing[PIXART_REST1_DOWNSHIFT]),
        .rest2_downshift_ms = atomic_get(&data->applied_timing[PIXART_REST2_DOWNSHIFT]),
        .rest1_sample_ms = atomic_get(&data->applied_timing[PIXART_REST1_SAMPLE]),
        .rest2_sample_ms = atomic_get(&data->applied_timing[PIXART_REST2_SAMPLE]),
        .rest3_sample_ms = atomic_get(&data->applied_timing[PIXART_REST3_SAMPLE]),
        .report_interval_min_ms = atomic_get(&data->report_interval_min_ms),
    };
    return 0;
}

/* Re-initialize after a failed write; init applies the latest settings. */
static void pmw3610_reinit_after_error(struct pixart_data *data) {
    pmw3610_set_interrupt(data->dev, false);
    atomic_clear(&data->ready);
    pmw3610_restart_init(data);
}

static void pmw3610_cpi_work(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, cpi_work);
    const struct device *dev = data->dev;
    uint32_t cpi = atomic_get(&data->requested_cpi);

    /* Init or resume will apply the latest request if the device is offline. */
    if (!atomic_get(&data->ready) || cpi == atomic_get(&data->applied_cpi) ||
        !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        return;
    }
    int ret = pmw3610_write_cpi(dev, cpi);
    if (ret) {
        LOG_ERR("Failed to set CPI to %u: %d, reinitializing", cpi, ret);
        pmw3610_reinit_after_error(data);
        return;
    }
    atomic_set(&data->applied_cpi, cpi);
    atomic_set(&data->io_state, SENSOR_IDLE);
}

int pmw3610_set_cpi_runtime(const struct device *dev, uint32_t cpi) {
    /* The work item is only initialized if device init succeeded. */
    if (!dev || !device_is_ready(dev)) {
        return -ENODEV;
    }
    if (cpi < PMW3610_MIN_CPI || cpi > PMW3610_MAX_CPI) {
        return -EINVAL;
    }

    struct pixart_data *data = dev->data;
    atomic_set(&data->requested_cpi, cpi);
    int ret = k_work_submit_to_queue(&sensor_queue, &data->cpi_work);
    return ret < 0 ? ret : 0;
}

static void pmw3610_run_hold_work(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, run_hold_work);

    /* Init or resume will apply the latest state if the device is offline. */
    if (!atomic_get(&data->ready) || !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        return;
    }
    int ret = pmw3610_update_run_hold(data->dev);
    if (ret) {
        LOG_ERR("Failed to update RUN mode hold: %d, reinitializing", ret);
        pmw3610_reinit_after_error(data);
        return;
    }
    atomic_set(&data->io_state, SENSOR_IDLE);
}

int pmw3610_set_force_awake(const struct device *dev, bool enabled) {
    if (!dev || !device_is_ready(dev)) {
        return -ENODEV;
    }

    struct pixart_data *data = dev->data;
    atomic_set(&data->force_awake, enabled);
    int ret = k_work_submit_to_queue(&sensor_queue, &data->run_hold_work);
    return ret < 0 ? ret : 0;
}

static void pmw3610_timing_work(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, timing_work);

    /* Init or resume will apply the latest request if the device is offline. */
    if (!atomic_get(&data->ready) || !atomic_cas(&data->io_state, SENSOR_IDLE, SENSOR_BUSY)) {
        return;
    }
    int ret = pmw3610_write_timings(data->dev);
    if (ret) {
        LOG_ERR("Failed to set timings: %d, reinitializing", ret);
        pmw3610_reinit_after_error(data);
        return;
    }
    atomic_set(&data->io_state, SENSOR_IDLE);
}

static int pmw3610_request_timing(const struct device *dev, enum pixart_timing timing,
                                  uint32_t value, uint32_t min, uint32_t max) {
    if (!dev || !device_is_ready(dev)) {
        return -ENODEV;
    }
    if (value < min || value > max) {
        return -EINVAL;
    }

    struct pixart_data *data = dev->data;
    if (atomic_set(&data->requested_timing[timing], value) == value) {
        return 0;
    }
    int ret = k_work_submit_to_queue(&sensor_queue, &data->timing_work);
    return ret < 0 ? ret : 0;
}

int pmw3610_set_run_downshift_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_RUN_DOWNSHIFT, value, 32, 8160);
}

/* The rest1/rest2 downshift limits depend on the sample time in effect when the
 * value is written, so the sensor worker clamps them. */
int pmw3610_set_rest1_downshift_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_REST1_DOWNSHIFT, value, 0, INT32_MAX);
}

int pmw3610_set_rest2_downshift_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_REST2_DOWNSHIFT, value, 0, INT32_MAX);
}

int pmw3610_set_rest1_sample_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_REST1_SAMPLE, value, 10, 2550);
}

int pmw3610_set_rest2_sample_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_REST2_SAMPLE, value, 10, 2550);
}

int pmw3610_set_rest3_sample_ms(const struct device *dev, uint32_t value) {
    return pmw3610_request_timing(dev, PIXART_REST3_SAMPLE, value, 10, 2550);
}

int pmw3610_set_report_interval_min(const struct device *dev, uint32_t value_ms) {
    if (!dev || !device_is_ready(dev)) {
        return -ENODEV;
    }
    if (value_ms > 1000) {
        return -EINVAL;
    }
    struct pixart_data *data = dev->data;
    atomic_set(&data->report_interval_min_ms, value_ms);
    return 0;
}
