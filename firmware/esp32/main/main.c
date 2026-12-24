#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_cap.h"
#include "driver/uart.h"
#include "esp_timer.h"

#define PIN_PWM_IN     GPIO_NUM_25
#define PIN_PULSE_OUT  GPIO_NUM_26
#define PIN_DBG_TICK   GPIO_NUM_27

/* First-order DC motor plant parameters (Tp = 1 ms) */
#define PLANT_K_DC     3000.0f      /* RPM at 100% duty */
#define PLANT_TAU_S    0.20f        /* Mechanical time constant (s) */
#define PLANT_A        0.99501248f  /* exp(-0.001 / 0.20) */
#define PLANT_B        0.00498752f  /* 1 - a */

static portMUX_TYPE      cap_mux       = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t cap_last_pos  = 0;
static volatile uint32_t cap_period    = 0;
static volatile uint32_t cap_high      = 0;
static volatile int64_t  cap_last_us   = 0;
static volatile bool     cap_pos_valid = false;
static uint32_t          cap_res_hz    = 80000000;

static portMUX_TYPE      plant_mux     = portMUX_INITIALIZER_UNLOCKED;
static volatile float    sim_rpm       = 0.0f;
static volatile float    load_rpm      = 0.0f;
static volatile float    last_duty     = 0.0f;
static volatile bool     pulse_fault   = false;
static volatile uint32_t last_pulse_hz     = 0;
static int64_t           last_ledc_us      = 0;
static bool              ledc_first_update = false;

// internal ram, fast.
static bool IRAM_ATTR pwm_cap_cb(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *edata,
                                 void *user_ctx) {
    (void)chan; (void)user_ctx;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&cap_mux);
    if (edata->cap_edge == MCPWM_CAP_EDGE_POS) {
        if (cap_pos_valid && (now - cap_last_us) < 2000) {
            cap_period = edata->cap_value - cap_last_pos;
        }
        cap_last_pos  = edata->cap_value;
        cap_last_us   = now;
        cap_pos_valid = true;
    } else if (cap_pos_valid && (now - cap_last_us) < 1000) {
        cap_high = edata->cap_value - cap_last_pos;
    }
    portEXIT_CRITICAL_ISR(&cap_mux);
    return false;
}

static void pwm_capture_init(void) {
    mcpwm_cap_timer_handle_t cap_timer = NULL;
    mcpwm_capture_timer_config_t t_cfg = {
        .clk_src  = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
        .group_id = 0,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&t_cfg, &cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &cap_res_hz));

    mcpwm_cap_channel_handle_t cap_chan = NULL;
    mcpwm_capture_channel_config_t c_cfg = {
        .gpio_num = PIN_PWM_IN,
        .prescale = 1,
        .flags.pos_edge  = true,
        .flags.neg_edge  = true,
        .flags.pull_down = true,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(cap_timer, &c_cfg, &cap_chan));

    mcpwm_capture_event_callbacks_t cbs = { .on_cap = pwm_cap_cb };
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(cap_chan, &cbs, NULL));
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(cap_chan));
    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(cap_timer));
}

static void pulse_out_init(void) {
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 100,
        .clk_cfg         = LEDC_USE_APB_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    ledc_channel_config_t ch = {
        .gpio_num   = PIN_PULSE_OUT,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

static void pulse_out_set_hz(uint32_t hz, int64_t now_us) {
    if (hz < 10) {
        if (last_pulse_hz != 0) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            last_pulse_hz     = 0;
            last_ledc_us      = now_us;
            ledc_first_update = false;
        }
        return;
    }
    if (hz > 1200) hz = 1200;
    if (hz == last_pulse_hz) return;

    /* Don't rate-limit pulse start or the first frequency update after start. */
    if (last_pulse_hz != 0 && !ledc_first_update) {
        uint32_t ref_hz = (last_pulse_hz >= 20) ? last_pulse_hz : 20;
        int64_t min_interval_us = 1000000LL / (int64_t)ref_hz;
        if (min_interval_us < 5000) min_interval_us = 5000;
        if ((now_us - last_ledc_us) < min_interval_us) {
            return;
        }
    }

    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, hz);
    if (last_pulse_hz == 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 4096);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        ledc_first_update = true;
    } else {
        ledc_first_update = false;
    }
    last_pulse_hz = hz;
    last_ledc_us  = now_us;
}

static float read_pwm_duty(void) {
    uint32_t per, hi;
    int64_t last_us;
    portENTER_CRITICAL(&cap_mux);
    per     = cap_period;
    hi      = cap_high;
    last_us = cap_last_us;
    portEXIT_CRITICAL(&cap_mux);

    if ((esp_timer_get_time() - last_us) > 5000 || per == 0 || hi > per) {
        return gpio_get_level(PIN_PWM_IN) ? 1.0f : 0.0f;
    }
    float d = (float)hi / (float)per;
    if (d < 0.0f) d = 0.0f;
    if (d > 1.0f) d = 1.0f;
    return d;
}

static void plant_step_cb(void *arg) {
    (void)arg;
    gpio_set_level(PIN_DBG_TICK, 1);

    int64_t now_us = esp_timer_get_time();
    float u = read_pwm_duty();
    float w, d_l;
    bool fault;
    portENTER_CRITICAL(&plant_mux);
    w     = sim_rpm;
    d_l   = load_rpm;
    fault = pulse_fault;
    w     = PLANT_A * w + PLANT_B * (PLANT_K_DC * u - d_l);
    if (w < 0.0f) w = 0.0f;
    sim_rpm   = w;
    last_duty = u;
    portEXIT_CRITICAL(&plant_mux);

    uint32_t hz = fault ? 0U : (uint32_t)lroundf(w / 3.0f);
    pulse_out_set_hz(hz, now_us);

    gpio_set_level(PIN_DBG_TICK, 0);
}

static void uart0_init(void) {
    uart_config_t cfg = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &cfg));
}

static void handle_pc_line(const char *line) {
    float val = 0.0f;
    int ival  = 0;
    if (sscanf(line, "load %f", &val) == 1) {
        if (val < 0.0f) val = 0.0f;
        portENTER_CRITICAL(&plant_mux);
        load_rpm = val;
        portEXIT_CRITICAL(&plant_mux);
    } else if (sscanf(line, "fault %d", &ival) == 1) {
        portENTER_CRITICAL(&plant_mux);
        pulse_fault = (ival != 0);
        portEXIT_CRITICAL(&plant_mux);
    } else if (strncmp(line, "reset", 5) == 0) {
        portENTER_CRITICAL(&plant_mux);
        sim_rpm     = 0.0f;
        load_rpm    = 0.0f;
        pulse_fault = false;
        portEXIT_CRITICAL(&plant_mux);
    }
}

void app_main(void) {
    gpio_config_t dbg = {
        .pin_bit_mask = (1ULL << PIN_DBG_TICK),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&dbg));

    uart0_init();
    pwm_capture_init();
    pulse_out_init();

    esp_timer_handle_t plant_timer;
    esp_timer_create_args_t pt_args = {
        .callback = plant_step_cb,
        .name     = "plant_1ms",
    };
    ESP_ERROR_CHECK(esp_timer_create(&pt_args, &plant_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(plant_timer, 1000)); /* 1 ms */

    const char *hdr = "t_ms,fault,pwm_duty,sim_rpm,load_rpm,pulse_hz\n";
    uart_write_bytes(UART_NUM_0, hdr, strlen(hdr));

    char rx_buf[64];
    int rx_idx = 0;
    char tx_line[96];
    int64_t next_tx = esp_timer_get_time();

    while (1) {
        uint8_t ch;
        while (uart_read_bytes(UART_NUM_0, &ch, 1, 0) > 0) {
            if (ch == '\n' || ch == '\r') {
                if (rx_idx > 0) {
                    rx_buf[rx_idx] = '\0';
                    handle_pc_line(rx_buf);
                    rx_idx = 0;
                }
            } else if (rx_idx < (int)sizeof(rx_buf) - 1) {
                rx_buf[rx_idx++] = (char)ch;
            }
        }

        int64_t now = esp_timer_get_time();
        if (now >= next_tx) {
            next_tx += 10000; /* 10 ms = 100 Hz telemetry */
            float w, d, dl;
            bool flt;
            uint32_t hz;
            portENTER_CRITICAL(&plant_mux);
            w   = sim_rpm;
            d   = last_duty;
            dl  = load_rpm;
            flt = pulse_fault;
            portEXIT_CRITICAL(&plant_mux);
            hz = last_pulse_hz;

            int n = snprintf(tx_line, sizeof(tx_line), "%lld,%d,%.4f,%.1f,%.1f,%lu\n",
                             (long long)(now / 1000), flt ? 1 : 0, d, w, dl, (unsigned long)hz);
            uart_write_bytes(UART_NUM_0, tx_line, n);
        }
        vTaskDelay(1); /* 1 FreeRTOS tick (10 ms) — feeds IDLE task WDT */
    }
}
