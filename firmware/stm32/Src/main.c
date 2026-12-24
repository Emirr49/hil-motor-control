#include "stm32f1xx_hal.h"
#include <stdint.h>

#define PWM_ARR           3599U   /* 72 MHz / 10 / 3600 = 2000 Hz */
#define IC_TIMEOUT_MIN_MS 20U     /* Adaptive pulse timeout min (ms) */
#define IC_TIMEOUT_MAX_MS 120U    /* Adaptive pulse timeout max / no-period default (ms) */
#define FAULT_LOST_MS     50U     /* Lost pulses after valid speed => MODE_FAULT (ms) */
#define FAULT_STARTUP_MS  300U    /* Startup >5% duty without valid speed => MODE_FAULT (ms) */
#define FAULT_DUTY_THRESH 0.05f
#define DUTY_SLEW_STEP    0.03f   /* Max duty change per 10 ms tick */
#define CTRL_DT_S         0.01f   /* 10 ms fixed control period */

/* PI gains for K_dc=3000 RPM, tau=0.20s (wn ~ 10 rad/s, zeta ~ 0.85) */
#define PI_KP             0.00080f
#define PI_KI             0.00667f

typedef enum {
    MODE_IDLE        = 0,
    MODE_OPEN_LOOP   = 1,
    MODE_CLOSED_LOOP = 2,
    MODE_FAULT       = 3
} ctrl_mode_t;

TIM_HandleTypeDef  htim1;
TIM_HandleTypeDef  htim3;
TIM_HandleTypeDef  htim4;
IWDG_HandleTypeDef hiwdg;

static volatile uint32_t ic_overflows = 0;
static volatile uint32_t ic_last_ts   = 0;
static volatile uint32_t ic_period_us = 0;
static volatile uint32_t ic_last_ms   = 0;
static volatile uint8_t  ic_has_edge  = 0;
static volatile uint32_t ic_hist[3]   = {0, 0, 0};
static volatile uint8_t  ic_hist_idx  = 0;
static volatile uint8_t  ic_hist_cnt  = 0;
static volatile uint8_t  ctrl_tick    = 0;

/* Live calibration / setpoint variables (written over SWD XCP-style) */
volatile uint32_t mode        = MODE_IDLE;
volatile float    ref_rpm     = 0.0f;
volatile float    open_duty   = 0.0f;
volatile float    pi_integral = 0.0f;
volatile float    last_rpm    = 0.0f;

static void Error_Handler(void) {
    __disable_irq();
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
    while (1) {
        /* Wait for IWDG reset */
    }
}

static uint32_t median3(uint32_t a, uint32_t b, uint32_t c) {
    if (a > b) { uint32_t t = a; a = b; b = t; }
    if (b > c) { uint32_t t = b; b = c; c = t; }
    if (a > b) { uint32_t t = a; a = b; b = t; }
    return b;
}

static void SystemClock_Config(void) {
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSI;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.LSIState       = RCC_LSI_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* PC13 onboard LED OFF (active-low) */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    GPIO_InitTypeDef g = {0};
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);

    /* PA8 TIM1_CH1 PWM output */
    g.Pin   = GPIO_PIN_8;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    /* PB0 TIM3_CH3 speed pulse input capture */
    g.Pin  = GPIO_PIN_0;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &g);
}

static void TIM1_PWM_Init(void) {
    __HAL_RCC_TIM1_CLK_ENABLE();
    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 9;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = PWM_ARR;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
}

static void TIM3_IC_Init(void) {
    __HAL_RCC_TIM3_CLK_ENABLE();
    htim3.Instance           = TIM3;
    htim3.Init.Prescaler     = 71; /* 72 MHz / 72 = 1 MHz (1 us/tick) */
    htim3.Init.CounterMode   = TIM_COUNTERMODE_UP;
    htim3.Init.Period        = 0xFFFF;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_IC_Init(&htim3) != HAL_OK) Error_Handler();

    TIM_IC_InitTypeDef ic = {0};
    ic.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
    ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
    ic.ICPrescaler = TIM_ICPSC_DIV1;
    ic.ICFilter    = 4;
    if (HAL_TIM_IC_ConfigChannel(&htim3, &ic, TIM_CHANNEL_3) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(TIM3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK) Error_Handler();
    if (HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
}

static void TIM4_ControlTick_Init(void) {
    __HAL_RCC_TIM4_CLK_ENABLE();
    htim4.Instance           = TIM4;
    htim4.Init.Prescaler     = 7199; /* 72 MHz / 7200 = 10 kHz */
    htim4.Init.CounterMode   = TIM_COUNTERMODE_UP;
    htim4.Init.Period        = 99;   /* 100 Hz = 10.00 ms */
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(TIM4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK) Error_Handler();
}

static void IWDG_Init(void) {
    /* LSI ~40 kHz / 32 = 1.25 kHz; reload 625 => ~500 ms timeout */
    hiwdg.Instance       = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg.Init.Reload    = 625U;
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) Error_Handler();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) {
        ic_overflows++;
    } else if (htim->Instance == TIM4) {
        ctrl_tick = 1;
    }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
        uint32_t ccr = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
        uint32_t ovf = ic_overflows;
        if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) && ccr < 0x8000U) {
            ovf++;
        }
        uint32_t ts = (ovf << 16) | ccr;
        if (ic_has_edge) {
            uint32_t dt = ts - ic_last_ts;
            ic_hist[ic_hist_idx] = dt;
            ic_hist_idx = (uint8_t)((ic_hist_idx + 1U) % 3U);
            if (ic_hist_cnt < 3U) {
                ic_hist_cnt++;
                ic_period_us = dt;
            } else {
                ic_period_us = median3(ic_hist[0], ic_hist[1], ic_hist[2]);
            }
        }
        ic_last_ts  = ts;
        ic_last_ms  = HAL_GetTick();
        ic_has_edge = 1U;
    }
}

static float read_speed_rpm(uint8_t *has_valid_speed) {
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    uint32_t period   = ic_period_us;
    uint32_t last     = ic_last_ms;
    uint8_t  has_edge = ic_has_edge;

    uint32_t timeout_ms = IC_TIMEOUT_MAX_MS;
    if (period > 0U) {
        timeout_ms = (period * 5U + 999U) / 1000U;
        if (timeout_ms < IC_TIMEOUT_MIN_MS) timeout_ms = IC_TIMEOUT_MIN_MS;
        if (timeout_ms > IC_TIMEOUT_MAX_MS) timeout_ms = IC_TIMEOUT_MAX_MS;
    }

    if (has_edge && (HAL_GetTick() - last) > timeout_ms) {
        ic_period_us = 0U;
        ic_last_ts   = 0U;
        ic_has_edge  = 0U;
        ic_hist_cnt  = 0U;
        ic_hist_idx  = 0U;
        period       = 0U;
    }
    HAL_NVIC_EnableIRQ(TIM3_IRQn);

    if (period == 0U) {
        if (has_valid_speed) *has_valid_speed = 0U;
        return 0.0f;
    }
    if (has_valid_speed) *has_valid_speed = 1U;
    return (1000000.0f / (float)period) * 3.0f;
}

static float slew_limit(float target, float prev) {
    if (target < 0.0f) target = 0.0f;
    if (target > 1.0f) target = 1.0f;
    float hi = prev + DUTY_SLEW_STEP;
    float lo = prev - DUTY_SLEW_STEP;
    if (hi > 1.0f) hi = 1.0f;
    if (lo < 0.0f) lo = 0.0f;
    if (target > hi) return hi;
    if (target < lo) return lo;
    return target;
}

static void set_pwm_duty(float duty) {
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    uint32_t ccr = (uint32_t)(duty * (float)(PWM_ARR + 1U) + 0.5f);
    if (ccr > PWM_ARR + 1U) ccr = PWM_ARR + 1U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
}

int main(void) {
    if (HAL_Init() != HAL_OK) Error_Handler();
    SystemClock_Config();
    GPIO_Init();
    TIM1_PWM_Init();
    TIM3_IC_Init();
    TIM4_ControlTick_Init();
    IWDG_Init();

    float    last_duty        = 0.0f;
    uint8_t  had_valid_speed  = 0U;
    uint8_t  fault_latched    = 0U;
    uint32_t lost_ms          = 0U;
    uint32_t startup_stall_ms = 0U;
    uint32_t fault_tick       = 0U;

    while (1) {
        if (ctrl_tick) {
            ctrl_tick = 0;
            HAL_IWDG_Refresh(&hiwdg);

            uint8_t valid_speed = 0U;
            float meas_rpm = read_speed_rpm(&valid_speed);
            last_rpm = meas_rpm;

            uint32_t m = mode;
            if (fault_latched) {
                if (m == MODE_IDLE) {
                    fault_latched = 0U;
                } else {
                    mode = MODE_FAULT;
                    m    = MODE_FAULT;
                }
            } else if (m == MODE_FAULT) {
                fault_latched = 1U;
            }

            float duty = 0.0f;

            if (m == MODE_OPEN_LOOP) {
                duty             = slew_limit(open_duty, last_duty);
                pi_integral      = 0.0f;
                had_valid_speed  = 0U;
                lost_ms          = 0U;
                startup_stall_ms = 0U;
            } else if (m == MODE_CLOSED_LOOP) {
                if (valid_speed) {
                    had_valid_speed  = 1U;
                    lost_ms          = 0U;
                    startup_stall_ms = 0U;

                    float err     = ref_rpm - meas_rpm;
                    float u_unsat = PI_KP * err + pi_integral;
                    duty = slew_limit(u_unsat, last_duty);

                    uint8_t blocked_hi = (u_unsat > duty) && (err > 0.0f);
                    uint8_t blocked_lo = (u_unsat < duty) && (err < 0.0f);
                    if (!blocked_hi && !blocked_lo) {
                        pi_integral += PI_KI * CTRL_DT_S * err;
                        if (pi_integral > 1.0f) pi_integral = 1.0f;
                        if (pi_integral < 0.0f) pi_integral = 0.0f;
                    }
                } else if (had_valid_speed) {
                    /* Pulses lost after valid speed: hold duty, freeze integrator, fault after 50 ms */
                    lost_ms += 10U;
                    if (lost_ms >= FAULT_LOST_MS) {
                        fault_latched   = 1U;
                        mode            = MODE_FAULT;
                        m               = MODE_FAULT;
                        duty            = 0.0f;
                        pi_integral     = 0.0f;
                        had_valid_speed = 0U;
                    } else {
                        duty = last_duty;
                    }
                } else {
                    /* Startup with no valid speed yet: run PI with 0 RPM, fault if >5% duty for 300 ms */
                    if (last_duty > FAULT_DUTY_THRESH) {
                        startup_stall_ms += 10U;
                    } else {
                        startup_stall_ms = 0U;
                    }

                    if (startup_stall_ms >= FAULT_STARTUP_MS) {
                        fault_latched = 1U;
                        mode          = MODE_FAULT;
                        m             = MODE_FAULT;
                        duty          = 0.0f;
                        pi_integral   = 0.0f;
                    } else {
                        float err     = ref_rpm; /* meas_rpm = 0 */
                        float u_unsat = PI_KP * err + pi_integral;
                        duty = slew_limit(u_unsat, last_duty);

                        uint8_t blocked_hi = (u_unsat > duty) && (err > 0.0f);
                        uint8_t blocked_lo = (u_unsat < duty) && (err < 0.0f);
                        if (!blocked_hi && !blocked_lo) {
                            pi_integral += PI_KI * CTRL_DT_S * err;
                            if (pi_integral > 1.0f) pi_integral = 1.0f;
                            if (pi_integral < 0.0f) pi_integral = 0.0f;
                        }
                    }
                }
            } else if (m == MODE_FAULT) {
                /* Latched safe state: bypass slew limit, force 0% immediately */
                duty             = 0.0f;
                pi_integral      = 0.0f;
                had_valid_speed  = 0U;
                lost_ms          = 0U;
                startup_stall_ms = 0U;
            } else {
                /* MODE_IDLE: bypass slew limit, force 0% immediately */
                duty             = 0.0f;
                pi_integral      = 0.0f;
                had_valid_speed  = 0U;
                lost_ms          = 0U;
                startup_stall_ms = 0U;
            }

            set_pwm_duty(duty);
            last_duty = duty;

            /* PC13 active-low: OFF in IDLE, ON in RUN, 5 Hz blink in FAULT */
            if (m == MODE_FAULT) {
                if (++fault_tick >= 10U) {
                    fault_tick = 0U;
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
                }
            } else {
                fault_tick = 0U;
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13,
                                  (m == MODE_IDLE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            }
        }
    }
}
