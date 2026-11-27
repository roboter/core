#include <string.h>
#include "driver.h"
#include "state_machine.h"
#include "system.h"
#include "protocol.h"
#include "shm_stream.h"
#include "gpio_imx.h"

#define USER_LED_PORT    GPIO4
#define USER_LED_PIN     6u

#define M4_TRACE_FLAGS   (*(volatile uint32_t *)0xBFF0FFF4u)
#define M4_STOP_FLAG     (*(volatile uint8_t  *)0xBFF0FFFFu)

static volatile grbl_shm_t *const shm = (volatile grbl_shm_t *)GRBL_SHM_PHYS_ADDR;

static volatile uint32_t elapsed_ticks = 0;
static volatile uint32_t delay_ms_cnt = 0;
static delay_callback_ptr delay_cb = NULL;

static uint32_t pulse_us_ticks = 10u; /* 1 us per GPT tick */
static axes_signals_t next_dir = {0};
static bool dir_invert_mask_applied = false;
static enqueue_realtime_command_ptr enqueue_realtime_command = NULL;
static bool user_led_state = false;

static status_code_t cmd_led(sys_state_t state, char *args) {
    (void)state;
    if (args == NULL || *args == '\0') {
        user_led_state = !user_led_state;
    } else if (strcmp(args, "1") == 0 || strcmp(args, "on") == 0 || strcmp(args, "ON") == 0) {
        user_led_state = true;
    } else if (strcmp(args, "0") == 0 || strcmp(args, "off") == 0 || strcmp(args, "OFF") == 0) {
        user_led_state = false;
    } else {
        return Status_InvalidStatement;
    }

    CCM->CCGR3 |= CCM_CCGR3_CG6(3u); /* Ensure GPIO4 clock is enabled */
    GPIO_WritePinOutput(USER_LED_PORT, USER_LED_PIN, user_led_state ? gpioPinSet : gpioPinClear);
    hal.stream.write(user_led_state ? "[LED:ON]\r\n" : "[LED:OFF]\r\n");
    return Status_OK;
}

static const sys_command_t udoo_sys_commands[] = {
    { "LED", cmd_led, { .allow_blocking = On }, { .str = "LED[=0|1|OFF|ON] - toggle or set built-in user LED" } },
};

static sys_commands_t udoo_commands = {
    .n_commands = sizeof(udoo_sys_commands) / sizeof(sys_command_t),
    .commands = udoo_sys_commands,
};

/* ---------------- Atomic & IRQ Helpers ---------------- */

static void irq_enable(void)  { __enable_irq(); }
static void irq_disable(void) { __disable_irq(); }

static void set_bits_atomic(volatile uint_fast16_t *value, uint_fast16_t bits) {
    __disable_irq();
    *value |= bits;
    __enable_irq();
}

static uint_fast16_t clear_bits_atomic(volatile uint_fast16_t *value, uint_fast16_t bits) {
    __disable_irq();
    uint_fast16_t prev = *value;
    *value &= ~bits;
    __enable_irq();
    return prev;
}

static uint_fast16_t set_value_atomic(volatile uint_fast16_t *value, uint_fast16_t v) {
    __disable_irq();
    uint_fast16_t prev = *value;
    *value = v;
    __enable_irq();
    return prev;
}

/* ---------------- Timing (SysTick 1 ms) ---------------- */

static uint32_t get_elapsed_ticks(void) {
    return elapsed_ticks;
}

static uint64_t get_micros(void) {
    uint32_t ms = elapsed_ticks;
    uint32_t val = SysTick->VAL;
    if (elapsed_ticks != ms) {
        ms = elapsed_ticks;
        val = SysTick->VAL;
    }
    return (uint64_t)ms * 1000ULL + (uint64_t)((227000u - val) / 227u);
}

static void driver_delay_ms(uint32_t ms, delay_callback_ptr callback) {
    if ((delay_ms_cnt = ms) > 0) {
        if (!(delay_cb = callback)) {
            while (delay_ms_cnt) {
                grbl.on_execute_delay(state_get());
            }
        }
    } else if (delay_cb) {
        delay_cb = NULL;
    }
}

void SysTick_Handler(void) {
    if (M4_STOP_FLAG) {
        __disable_irq();
        EPIT1->CR &= ~EPIT_CR_EN_MASK;
        M4_TRACE_FLAGS = 0x00000800u; /* TRACE_FLAG_MQX_EXIT */
        __DSB();
        while (1) { __WFI(); }
    }

    elapsed_ticks++;

    if (delay_ms_cnt && !(--delay_ms_cnt)) {
        if (delay_cb) {
            delay_cb();
            delay_cb = NULL;
        }
    }
}

/* ---------------- Shared-Memory Stream (A9 <-> M4) ---------------- */

static void shm_init(void) {
    shm->a9_to_m4_wr = 0;
    shm->a9_to_m4_rd = 0;
    shm->m4_to_a9_wr = 0;
    shm->m4_to_a9_rd = 0;
    __DMB();
    shm->magic = GRBL_SHM_MAGIC;
    __DMB();
}

static bool shm_is_connected(void) {
    return shm->magic == GRBL_SHM_MAGIC;
}

static uint16_t shm_rx_free(void) {
    uint32_t used = (shm->a9_to_m4_wr - shm->a9_to_m4_rd) & (GRBL_SHM_RX_SIZE - 1u);
    return (uint16_t)((GRBL_SHM_RX_SIZE - 1u) - used);
}

static uint16_t shm_rx_count(void) {
    return (uint16_t)((shm->a9_to_m4_wr - shm->a9_to_m4_rd) & (GRBL_SHM_RX_SIZE - 1u));
}

static int32_t shm_read(void) {
    uint32_t rd = shm->a9_to_m4_rd;
    if (rd == shm->a9_to_m4_wr)
        return SERIAL_NO_DATA;
    __DMB();
    uint8_t c = shm->rx_buf[rd & (GRBL_SHM_RX_SIZE - 1u)];
    __DMB();
    shm->a9_to_m4_rd = rd + 1u;
    if (enqueue_realtime_command && enqueue_realtime_command(c))
        return SERIAL_NO_DATA;
    return (int32_t)c;
}

static bool shm_write_char(const uint8_t c) {
    uint32_t wr = shm->m4_to_a9_wr;
    if (((wr - shm->m4_to_a9_rd) & (GRBL_SHM_TX_SIZE - 1u)) >= (GRBL_SHM_TX_SIZE - 1u))
        return false;
    shm->tx_buf[wr & (GRBL_SHM_TX_SIZE - 1u)] = c;
    __DMB();
    shm->m4_to_a9_wr = wr + 1u;
    return true;
}

static void shm_write(const char *s) {
    while (*s) {
        while (!shm_write_char((uint8_t)*s)) {
            if (hal.stream_blocking_callback && !hal.stream_blocking_callback())
                return;
        }
        s++;
    }
}

static void shm_reset_read(void) {
    shm->a9_to_m4_rd = shm->a9_to_m4_wr;
}

static void shm_cancel_read(void) {
    shm->a9_to_m4_rd = shm->a9_to_m4_wr;
    if (enqueue_realtime_command)
        enqueue_realtime_command(ASCII_CAN);
}

static enqueue_realtime_command_ptr shm_set_rt_handler(enqueue_realtime_command_ptr handler) {
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;
    enqueue_realtime_command = handler;
    return prev;
}

/* ---------------- Stepper Engine (TCML + EPIT1 + EPIT2) ---------------- */

TCM_CODE static inline void set_dir_pins(axes_signals_t dir) {
    if (dir.x) X_DIR_PORT->DR |=  (1u << X_DIR_PIN); else X_DIR_PORT->DR &= ~(1u << X_DIR_PIN);
    if (dir.y) Y_DIR_PORT->DR |=  (1u << Y_DIR_PIN); else Y_DIR_PORT->DR &= ~(1u << Y_DIR_PIN);
    if (dir.z) Z_DIR_PORT->DR |=  (1u << Z_DIR_PIN); else Z_DIR_PORT->DR &= ~(1u << Z_DIR_PIN);
}

TCM_CODE static inline void set_step_pins(axes_signals_t step) {
    if (step.x) X_STEP_PORT->DR |=  (1u << X_STEP_PIN); else X_STEP_PORT->DR &= ~(1u << X_STEP_PIN);
    if (step.y) Y_STEP_PORT->DR |=  (1u << Y_STEP_PIN); else Y_STEP_PORT->DR &= ~(1u << Y_STEP_PIN);
    if (step.z) Z_STEP_PORT->DR |=  (1u << Z_STEP_PIN); else Z_STEP_PORT->DR &= ~(1u << Z_STEP_PIN);
}

TCM_CODE void EPIT1_Handler(void) {
    EPIT1->SR = EPIT_SR_OCIF_MASK;
    hal.stepper.interrupt_callback();
}

TCM_CODE void EPIT2_Handler(void) {
    EPIT2->SR = EPIT_SR_OCIF_MASK;
    EPIT2->CR &= ~EPIT_CR_EN_MASK;
    /* End step pulse: return step pins to idle polarity */
    set_step_pins(settings.steppers.step_invert);
}

static void stepper_wake_up(void) {
    EPIT1->LR = 24000u - 1u; /* 1 ms initial delay */
    EPIT1->SR = EPIT_SR_OCIF_MASK;
    EPIT1->CR |= EPIT_CR_EN_MASK;
}

static void stepper_go_idle(bool clear_signals) {
    EPIT1->CR &= ~EPIT_CR_EN_MASK;
    EPIT2->CR &= ~EPIT_CR_EN_MASK;
    if (clear_signals) {
        set_step_pins(settings.steppers.step_invert);
        set_dir_pins(settings.steppers.dir_invert);
    }
}

static void stepper_enable(axes_signals_t enable, bool hold) {
    (void)hold;
    /* CNC Shield EN pin is active LOW */
    bool en = enable.x || enable.y || enable.z;
    if (settings.steppers.enable_invert.x) en = !en;
    if (en) STEP_EN_PORT->DR &= ~(1u << STEP_EN_PIN);
    else    STEP_EN_PORT->DR |=  (1u << STEP_EN_PIN);
}

TCM_CODE static void stepper_cycles_per_tick(uint32_t cycles_per_tick) {
    EPIT1->LR = (cycles_per_tick > 2u) ? (cycles_per_tick - 1u) : 1u;
}

TCM_CODE static void stepper_pulse_start(stepper_t *stepper) {
    if (stepper->dir_changed.bits) {
        next_dir.value = stepper->dir_out.value;
        set_dir_pins(next_dir);
    }
    if (stepper->step_out.bits) {
        set_step_pins(stepper->step_out);
        EPIT2->CR &= ~EPIT_CR_EN_MASK;
        EPIT2->LR = pulse_us_ticks * 24u - 1u;
        EPIT2->SR = EPIT_SR_OCIF_MASK;
        EPIT2->CR |= EPIT_CR_EN_MASK;
    }
}

static axes_signals_t stepper_get_ganged(bool auto_square) {
    (void)auto_square;
    return (axes_signals_t){0};
}

/* ---------------- Limits, Control, Coolant ---------------- */

static void limits_enable(bool on, axes_signals_t homing_cycle) {
    (void)on;
    (void)homing_cycle;
}

static limit_signals_t limits_get_state(void) {
    limit_signals_t signals = {0};
    uint32_t p5 = GPIO5->PSR;
    signals.min.x = !(p5 & (1u << X_LIMIT_PIN));
    signals.min.y = !(p5 & (1u << Y_LIMIT_PIN));
    signals.min.z = !(p5 & (1u << Z_LIMIT_PIN));
    if (settings.limits.invert.mask)
        signals.min.mask ^= settings.limits.invert.mask;
    return signals;
}

static control_signals_t control_get_state(void) {
    return (control_signals_t){0};
}

static void coolantSetState(coolant_state_t mode) {
    (void)mode;
}

static coolant_state_t coolantGetState(void) {
    return (coolant_state_t){0};
}

/* ---------------- Driver Setup & Init ---------------- */

static void gpio_out(GPIO_Type *port, uint32_t pin) {
    const gpio_init_config_t cfg = {
        .pin = pin,
        .direction = gpioDigitalOutput,
        .interruptMode = gpioNoIntmode,
    };
    GPIO_Init(port, &cfg);
}

static void gpio_in(GPIO_Type *port, uint32_t pin) {
    const gpio_init_config_t cfg = {
        .pin = pin,
        .direction = gpioDigitalInput,
        .interruptMode = gpioNoIntmode,
    };
    GPIO_Init(port, &cfg);
}

static bool driver_setup(settings_t *settings) {
    shm_write("[D1]\r\n");
    if (settings->version.id != 23) {
        shm_write("[D_VER_ERR]\r\n");
        return false;
    }

    /* Enable GPIO4, GPIO5, EPIT1, EPIT2 clocks (do not touch GPT used by Linux) */
    CCM->CCGR3 |= CCM_CCGR3_CG6(3u); /* GPIO4 */
    CCM->CCGR1 |= CCM_CCGR1_CG15(3u) /* GPIO5 */
               |  CCM_CCGR1_CG6(3u)  /* EPIT1 */
               |  CCM_CCGR1_CG7(3u); /* EPIT2 */

    gpio_out(X_STEP_PORT, X_STEP_PIN);
    gpio_out(Y_STEP_PORT, Y_STEP_PIN);
    gpio_out(Z_STEP_PORT, Z_STEP_PIN);
    gpio_out(X_DIR_PORT,  X_DIR_PIN);
    gpio_out(Y_DIR_PORT,  Y_DIR_PIN);
    gpio_out(Z_DIR_PORT,  Z_DIR_PIN);
    gpio_out(STEP_EN_PORT, STEP_EN_PIN);
    gpio_out(SPINDLE_EN_PORT, SPINDLE_EN_PIN);
    gpio_out(SPINDLE_DIR_PORT, SPINDLE_DIR_PIN);

    gpio_in(X_LIMIT_PORT, X_LIMIT_PIN);
    gpio_in(Y_LIMIT_PORT, Y_LIMIT_PIN);
    gpio_in(Z_LIMIT_PORT, Z_LIMIT_PIN);
    gpio_out(USER_LED_PORT, USER_LED_PIN);
    shm_write("[D2]\r\n");

    /* Configure EPIT1: 24 MHz OSC, reload mode, disabled until wake_up */
    EPIT1->CR = EPIT_CR_SWR_MASK;
    for (volatile uint32_t t = 0; t < 100000u && (EPIT1->CR & EPIT_CR_SWR_MASK); t++) {}
    EPIT1->CR = EPIT_CR_CLKSRC(3u) | EPIT_CR_RLD_MASK | EPIT_CR_OCIEN_MASK |
                EPIT_CR_IOVW_MASK  | EPIT_CR_ENMOD_MASK;
    NVIC_SetPriority(EPIT1_IRQn, 1u);
    NVIC_EnableIRQ(EPIT1_IRQn);
    shm_write("[D3]\r\n");

    /* Configure EPIT2: 24 MHz OSC one-shot for step pulse off-time */
    EPIT2->CR = EPIT_CR_SWR_MASK;
    for (volatile uint32_t t = 0; t < 100000u && (EPIT2->CR & EPIT_CR_SWR_MASK); t++) {}
    EPIT2->CR = EPIT_CR_CLKSRC(3u) | EPIT_CR_RLD_MASK | EPIT_CR_OCIEN_MASK |
                EPIT_CR_IOVW_MASK  | EPIT_CR_ENMOD_MASK;
    NVIC_SetPriority(EPIT2_IRQn, 2u);
    NVIC_EnableIRQ(EPIT2_IRQn);
    shm_write("[D4]\r\n");

    pulse_us_ticks = (uint32_t)settings->steppers.pulse_microseconds;
    if (pulse_us_ticks < 2u) pulse_us_ticks = 2u;

    (void)dir_invert_mask_applied;
    stepper_go_idle(true);
    shm_write("[D5]\r\n");

    return true;
}

bool driver_init(void) {
    if (hal.version != HAL_VERSION)
        return false;

    shm_init();
    SysTick_Config(227000u);
    __enable_irq();

    hal.info = "i.MX 6SoloX Cortex-M4 (UDOO Neo)";
    hal.driver_version = "261127";
    hal.board = BOARD_NAME;
    hal.step_us_min = 2.0f;
    hal.f_step_timer = 24000000u;
    hal.f_mcu = 227u;
    hal.rx_buffer_size = GRBL_SHM_RX_SIZE;

    hal.driver_setup = driver_setup;
    hal.delay_ms = driver_delay_ms;
    hal.set_bits_atomic = set_bits_atomic;
    hal.clear_bits_atomic = clear_bits_atomic;
    hal.set_value_atomic = set_value_atomic;
    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.get_elapsed_ticks = get_elapsed_ticks;
    hal.get_micros = get_micros;

    hal.stepper.wake_up = stepper_wake_up;
    hal.stepper.go_idle = stepper_go_idle;
    hal.stepper.enable = stepper_enable;
    hal.stepper.cycles_per_tick = stepper_cycles_per_tick;
    hal.stepper.pulse_start = stepper_pulse_start;
    hal.stepper.get_ganged = stepper_get_ganged;

    hal.limits.enable = limits_enable;
    hal.limits.get_state = limits_get_state;

    hal.control.get_state = control_get_state;
    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;

    hal.stream.type = StreamType_Serial;
    hal.stream.is_connected = shm_is_connected;
    hal.stream.get_rx_buffer_free = shm_rx_free;
    hal.stream.get_rx_buffer_count = shm_rx_count;
    hal.stream.read = shm_read;
    hal.stream.write = shm_write;
    hal.stream.write_all = shm_write;
    hal.stream.write_char = shm_write_char;
    hal.stream.reset_read_buffer = shm_reset_read;
    hal.stream.cancel_read_buffer = shm_cancel_read;
    hal.stream.set_enqueue_rt_handler = shm_set_rt_handler;
    /* hal.stream is assigned directly (not via stream_connect), so register the
       realtime handler ourselves - otherwise '?', '!', '~', 0x18 are never picked off */
    enqueue_realtime_command = protocol_enqueue_realtime_command;

    hal.driver_cap.control_pull_up = On;
    hal.driver_cap.limits_pull_up = On;
    hal.driver_cap.step_pulse_delay = On;
    hal.limits_cap.min.mask = AXES_BITMASK;

    system_register_commands(&udoo_commands);

    shm_write("[I1]\r\n");
    return true;
}
