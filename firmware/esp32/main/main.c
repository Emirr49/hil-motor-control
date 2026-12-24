#include <stdio.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_cap.h"
#include "esp_timer.h"

#define PIN_PWM_IN     GPIO_NUM_25
#define PIN_PULSE_OUT  GPIO_NUM_26
#define PIN_DBG_TICK   GPIO_NUM_27

static volatile uint32_t cap_last_pos   = 0;
static volatile uint32_t cap_period     = 0;
static volatile uint32_t cap_high       = 0;
static volatile int64_t  cap_last_us    = 0;
static uint32_t          cap_res_hz     = 80000000;

// internal ram, fast.
static bool IRAM_ATTR pwm_cap_cb(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *edata,
                                 void *user_ctx) {
    (void)chan; (void)user_ctx;
    if (edata->cap_edge == MCPWM_CAP_EDGE_POS) {
        if (cap_last_pos != 0) {
            cap_period = edata->cap_value - cap_last_pos;
        }
        cap_last_pos = edata->cap_value;
        cap_last_us  = esp_timer_get_time();
    } else {
        cap_high = edata->cap_value - cap_last_pos;
    }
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
        .freq_hz         = 500, /* 1500 RPM bring-up test */
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    ledc_channel_config_t ch = {
        .gpio_num   = PIN_PULSE_OUT,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 4096, /* 50% of 8192 */
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

static float read_pwm_duty(float *out_freq_hz) {
    int64_t age_us = esp_timer_get_time() - cap_last_us;
    if (age_us > 5000 || cap_period == 0) {
        if (out_freq_hz) *out_freq_hz = 0.0f;
        return gpio_get_level(PIN_PWM_IN) ? 1.0f : 0.0f;
    }
    uint32_t per = cap_period;
    uint32_t hi  = cap_high;
    if (out_freq_hz) *out_freq_hz = (float)cap_res_hz / (float)per;
    float d = (float)hi / (float)per;
    if (d < 0.0f) d = 0.0f;
    if (d > 1.0f) d = 1.0f;
    return d;
}

void app_main(void) {
    pwm_capture_init();
    pulse_out_init();

    while (1) {
        float freq = 0.0f;
        float duty = read_pwm_duty(&freq);
        printf("PWM_IN: freq=%.1f Hz, duty=%.2f%%\n", freq, duty * 100.0f);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
