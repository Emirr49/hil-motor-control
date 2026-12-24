#include "stm32f1xx_hal.h"
#include <stdint.h>

#define PWM_ARR           3599U   /* 72 MHz / 10 / 3600 = 2000 Hz */
#define IC_TIMEOUT_MS     100U    /* >100 ms without pulse => 0 RPM */
#define FAULT_STALL_MS    200U    /* >200 ms missing pulses while duty > 5% => MODE_FAULT */
#define FAULT_DUTY_THRESH 0.05f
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
        if (ic_last_ts != 0U) {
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
        ic_last_ts = ts;
        ic_last_ms = HAL_GetTick();
    }
}

static float read_speed_rpm(uint8_t *pulse_missing) {
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
    uint32_t period = ic_period_us;
    uint32_t last   = ic_last_ms;
    uint8_t  stale  = (period == 0U || (HAL_GetTick() - last) > IC_TIMEOUT_MS);
    if (stale) {
        ic_period_us = 0U;
        ic_last_ts   = 0U;
        ic_hist_cnt  = 0U;
        ic_hist_idx  = 0U;
    }
    HAL_NVIC_EnableIRQ(TIM3_IRQn);

    if (stale) {
        if (pulse_missing) *pulse_missing = 1U;
        return 0.0f;
    }
    if (pulse_missing) *pulse_missing = 0U;
    return (1000000.0f / (float)period) * 3.0f;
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

    float    last_duty  = 0.0f;
    uint32_t stall_ms   = 0U;
    uint32_t fault_tick = 0U;

    while (1) {
        if (ctrl_tick) {
            ctrl_tick = 0;
            HAL_IWDG_Refresh(&hiwdg);

            uint8_t pulse_missing = 0U;
            float meas_rpm = read_speed_rpm(&pulse_missing);
            last_rpm = meas_rpm;

            float duty = 0.0f;
            uint32_t m = mode;

            if (m == MODE_OPEN_LOOP) {
                duty        = open_duty;
                pi_integral = 0.0f;
                stall_ms    = 0U;
            } else if (m == MODE_CLOSED_LOOP) {
                /* Latched feedback-loss protection: prevent runaway if pulses drop while driving */
                if (last_duty > FAULT_DUTY_THRESH && pulse_missing) {
                    stall_ms += 10U;
                    if (stall_ms >= FAULT_STALL_MS) {
                        mode        = MODE_FAULT;
                        m           = MODE_FAULT;
                        pi_integral = 0.0f;
                        duty        = 0.0f;
                    }
                } else {
                    stall_ms = 0U;
                }

                if (m == MODE_CLOSED_LOOP) {
                    float err     = ref_rpm - meas_rpm;
                    float u_unsat = PI_KP * err + pi_integral;
                    duty = u_unsat;
                    if (duty > 1.0f) duty = 1.0f;
                    if (duty < 0.0f) duty = 0.0f;

                    /* Clamping anti-windup */
                    uint8_t sat_hi = (u_unsat > 1.0f) && (err > 0.0f);
                    uint8_t sat_lo = (u_unsat < 0.0f) && (err < 0.0f);
                    if (!sat_hi && !sat_lo) {
                        pi_integral += PI_KI * CTRL_DT_S * err;
                        if (pi_integral > 1.0f) pi_integral = 1.0f;
                        if (pi_integral < 0.0f) pi_integral = 0.0f;
                    }
                }
            } else if (m == MODE_FAULT) {
                /* Latched safe state: hold PWM at 0% until explicitly reset to MODE_IDLE */
                duty        = 0.0f;
                pi_integral = 0.0f;
            } else {
                pi_integral = 0.0f;
                stall_ms    = 0U;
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
