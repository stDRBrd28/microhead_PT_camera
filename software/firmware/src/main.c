// micro PTZ v6 - RP2040-Zero firmware (Pico SDK)
// Hardware: DRV8833 (pan motor = A, inner-shaft/tilt motor = B), MT6701 x2 on I2C0 / I2C1, UART0 to the Pi.
// Commands are accepted on UART0 (Pi) and on USB CDC (debug through the side USB-C). See ../../PROTOCOL.md
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "hardware/regs/addressmap.h"
#include "pico/bootrom.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "ptz_core.h"
#include "ws2812.pio.h"

// ---- pins (cad/hat/hat_design.py = the HAT schematic)
#define PIN_CAM_EN 0        // TPS2051C enable, camera VBUS (10k pull-up on the HAT: on by default)
#define PIN_LAN_EN 1        // TPS2051C enable, LAN-adapter VBUS (same)
#define PIN_UART_TX 12      // UART0 -> Pi GPIO15 (RXD) through 1k
#define PIN_UART_RX 13      // UART0 <- Pi GPIO14 (TXD) through 1k
#define PIN_HUB_RST 14      // CH334F RESET# through a Schottky: drive low to reset the hub, else leave as input
#define PIN_BIN1 2          // inner-shaft (tilt) motor, PWM slice 1 (order chosen by the HAT routing)
#define PIN_BIN2 3
#define PIN_AIN2 4          // pan motor, PWM slice 2: GP4 -> AIN2, GP5 -> AIN1
#define PIN_AIN1 5
#define PIN_NSLEEP 6
#define PIN_NFAULT 7
#define PIN_SDA0 8          // sensor: pan axis P
#define PIN_SCL0 9
#define PIN_SDA1 10         // sensor: inner shaft S
#define PIN_SCL1 11
#define PIN_LED 16          // on-board WS2812
#define ADC_ISEN_A 1        // GP27 (HAT: U1 pin 18)
#define ADC_ISEN_B 0        // GP26 (HAT: U1 pin 17)

#define UART_ID uart0
#define UART_BAUD 115200
#define CTRL_US 1000        // 1 kHz control loop
#define PWM_HZ 25000        // above the audible range
#define I2C_HZ 400000
#define MT6701_ADDR 0x06
#define RSENSE_OHM 0.5f
#define CFG_FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

enum { CH_UART = 0, CH_USB = 1 };

static ptz_t ptz;
static uint32_t pwm_top;
static bool drv_awake;
static absolute_time_t wake_done;
static int stream_hz, stream_ch, cur_ch;
static bool reboot_pending, reboot_bootsel;

// ------------------------------------------------------------------ UART TX ring (never block the loop)
static char txbuf[1024];
static volatile uint32_t tx_head, tx_tail;

static void uart_queue(const char *s) {
    for (; *s; s++) {
        uint32_t nh = (tx_head + 1) % sizeof(txbuf);
        if (nh == tx_tail) return;                  // full: drop (state lines are periodic anyway)
        txbuf[tx_head] = *s;
        tx_head = nh;
    }
}

static void uart_pump(void) {
    while (tx_tail != tx_head && uart_is_writable(UART_ID)) {
        uart_putc_raw(UART_ID, txbuf[tx_tail]);
        tx_tail = (tx_tail + 1) % sizeof(txbuf);
    }
}

static void send_line(int ch, const char *s) {
    if (ch == CH_UART) {
        uart_queue(s);
        uart_queue("\n");
    } else if (stdio_usb_connected()) {
        printf("%s\n", s);
    }
}

// ------------------------------------------------------------------ motors (DRV8833, slow decay)
static void motor_init(void) {
    pwm_top = clock_get_hz(clk_sys) / PWM_HZ - 1;
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, pwm_top);
    pwm_config_set_clkdiv(&c, 1.0f);
    const uint pins[4] = {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2};
    for (int i = 0; i < 4; i++) {
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
        pwm_set_gpio_level(pins[i], 0);
    }
    pwm_init(pwm_gpio_to_slice_num(PIN_AIN1), &c, true);
    pwm_init(pwm_gpio_to_slice_num(PIN_BIN1), &c, true);
    gpio_init(PIN_NSLEEP);
    gpio_set_dir(PIN_NSLEEP, GPIO_OUT);
    gpio_put(PIN_NSLEEP, 0);
    gpio_init(PIN_NFAULT);
    gpio_set_dir(PIN_NFAULT, GPIO_IN);
    gpio_pull_up(PIN_NFAULT);
}

// duty > 0: IN1 high, IN2 PWM'd between drive and brake (slow decay -> speed ~ duty, quiet)
static void motor_set(int m, float duty, bool brake) {
    uint in1 = m ? PIN_BIN1 : PIN_AIN1, in2 = m ? PIN_BIN2 : PIN_AIN2;
    uint32_t full = pwm_top + 1;
    uint32_t l1, l2;
    if (duty == 0.0f) {
        l1 = l2 = brake ? full : 0;                 // brake (both high) or coast (both low)
    } else if (duty > 0.0f) {
        l1 = full;
        l2 = (uint32_t)((1.0f - duty) * (float)full);
    } else {
        l2 = full;
        l1 = (uint32_t)((1.0f + duty) * (float)full);
    }
    pwm_set_gpio_level(in1, l1);
    pwm_set_gpio_level(in2, l2);
}

static void motors_apply(const ptz_out_t *o) {
    if (o->sleep) {
        motor_set(0, 0.0f, false);
        motor_set(1, 0.0f, false);
        gpio_put(PIN_NSLEEP, 0);
        drv_awake = false;
        return;
    }
    if (!drv_awake) {                               // DRV8833 needs up to 1 ms after nSLEEP rises
        gpio_put(PIN_NSLEEP, 1);
        drv_awake = true;
        wake_done = make_timeout_time_us(1000);
    }
    if (!time_reached(wake_done)) return;
    motor_set(0, o->duty[0], o->brake);
    motor_set(1, o->duty[1], o->brake);
}

static float isense_ma(uint input) {
    adc_select_input(input);
    float v = (float)adc_read() * (3.3f / 4096.0f);
    return v / RSENSE_OHM * 1000.0f;
}

// ------------------------------------------------------------------ MT6701 (I2C, 14 bit)
static bool mt6701_read(i2c_inst_t *i2c, float *deg) {
    uint8_t reg = 0x03, b[2];
    if (i2c_write_timeout_us(i2c, MT6701_ADDR, &reg, 1, true, 1000) != 1) return false;
    if (i2c_read_timeout_us(i2c, MT6701_ADDR, b, 2, false, 1000) != 2) return false;
    uint16_t raw = (uint16_t)(((uint16_t)b[0] << 6) | (b[1] >> 2));
    *deg = (float)raw * (360.0f / 16384.0f);
    return true;
}

static void i2c_bus_init(i2c_inst_t *i2c, uint sda, uint scl) {
    i2c_init(i2c, I2C_HZ);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);                              // weak; the sensor flex has 4.7k pull-ups
    gpio_pull_up(scl);
}

// ------------------------------------------------------------------ config in the last flash sector
static void cfg_load(ptz_cfg_t *c) {
    const ptz_cfg_t *f = (const ptz_cfg_t *)(XIP_BASE + CFG_FLASH_OFFSET);
    if (f->magic == PTZ_CFG_MAGIC && f->size == sizeof(ptz_cfg_t) &&
        f->crc == ptz_crc32(f, (int)offsetof(ptz_cfg_t, crc)))
        *c = *f;
    else
        ptz_cfg_default(c);
}

static void cfg_save(const ptz_cfg_t *c) {
    static uint8_t page[FLASH_PAGE_SIZE * ((sizeof(ptz_cfg_t) + FLASH_PAGE_SIZE - 1) / FLASH_PAGE_SIZE)];
    memset(page, 0xFF, sizeof(page));
    memcpy(page, c, sizeof(*c));
    motor_set(0, 0.0f, true);                       // hold still while the loop is paused (~50 ms)
    motor_set(1, 0.0f, true);
    watchdog_update();
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(CFG_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CFG_FLASH_OFFSET, page, sizeof(page));
    restore_interrupts(irq);
    watchdog_update();
}

static void hook_reboot(bool bootsel) {
    reboot_pending = true;
    reboot_bootsel = bootsel;
}

static void hook_stream(int hz) {
    stream_hz = hz;
    stream_ch = cur_ch;
}

static const ptz_hooks_t hooks = {cfg_save, hook_reboot, hook_stream};

// ------------------------------------------------------------------ status LED
static void led_put(uint8_t r, uint8_t g, uint8_t b) {
    pio_sm_put_blocking(pio0, 0, ((uint32_t)g << 24) | ((uint32_t)r << 16) | ((uint32_t)b << 8));
}

static void led_update(uint32_t ms) {
    bool blink = (ms / 250) & 1;
    if (!ptz_ready(&ptz)) led_put(16, 12, 0);                       // yellow: waiting for sensors
    else switch (ptz.mode) {
        case MODE_FAULT: led_put(blink ? 32 : 0, 0, 0); break;      // red blink
        case MODE_MOVE:
        case MODE_VEL: led_put(0, 0, 24); break;                    // blue
        case MODE_IDLE: led_put(0, 16, 0); break;                   // green
        default: led_put(0, 3, 0); break;                           // dim green: sleeping
    }
}

// ------------------------------------------------------------------ line input
typedef struct { char buf[96]; int len; bool overflow; } linebuf_t;
static linebuf_t lb[2];

static void feed(int ch, int c) {
    linebuf_t *l = &lb[ch];
    if (c == '\r') return;
    if (c == '\n') {
        if (l->overflow) {
            char out[32];
            snprintf(out, sizeof(out), "ERR LONG");
            send_line(ch, out);
        } else if (l->len) {
            char out[96];
            l->buf[l->len] = 0;
            cur_ch = ch;
            ptz_proto_line(&ptz, l->buf, out, sizeof(out), &hooks);
            send_line(ch, out);
        }
        l->len = 0;
        l->overflow = false;
        return;
    }
    if (l->len < (int)sizeof(l->buf) - 1) l->buf[l->len++] = (char)c;
    else l->overflow = true;
}

int main(void) {
    // downstream USB power on (the HAT pull-ups already do this; keep it that way once the GPIOs are claimed)
    for (uint pin = PIN_CAM_EN; pin <= PIN_LAN_EN; pin++) {
        gpio_init(pin);
        gpio_put(pin, 1);
        gpio_set_dir(pin, GPIO_OUT);
    }
    gpio_init(PIN_HUB_RST);                         // input, no pull: the hub's own pull-up keeps it out of reset
    gpio_disable_pulls(PIN_HUB_RST);
    stdio_init_all();                               // USB CDC only (stdio_uart disabled in CMake)
    uart_init(UART_ID, UART_BAUD);
    gpio_set_function(PIN_UART_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_UART_RX, GPIO_FUNC_UART);
    uart_set_fifo_enabled(UART_ID, true);

    motor_init();
    i2c_bus_init(i2c0, PIN_SDA0, PIN_SCL0);
    i2c_bus_init(i2c1, PIN_SDA1, PIN_SCL1);
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    uint off = pio_add_program(pio0, &ws2812_program);
    ws2812_program_init(pio0, 0, off, PIN_LED, 800000.0f);

    ptz_cfg_t cfg;
    cfg_load(&cfg);
    ptz_init(&ptz, &cfg);
    watchdog_enable(500, true);

    absolute_time_t next = get_absolute_time();
    uint32_t tick = 0, last_stream = 0;
    while (true) {
        watchdog_update();
        while (uart_is_readable(UART_ID)) feed(CH_UART, uart_getc(UART_ID));
        for (int c; (c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT;) feed(CH_USB, c);
        uart_pump();

        if (reboot_pending) {
            while (tx_tail != tx_head) uart_pump();
            uart_tx_wait_blocking(UART_ID);
            sleep_ms(20);
            if (reboot_bootsel) reset_usb_boot(0, 0);
            watchdog_reboot(0, 0, 0);
            while (true) tight_loop_contents();
        }

        if (!time_reached(next)) continue;
        next = delayed_by_us(next, CTRL_US);
        if (absolute_time_diff_us(next, get_absolute_time()) > 5 * CTRL_US) next = make_timeout_time_us(CTRL_US);
        tick++;

        float d = 0.0f;
        bool ok = mt6701_read(i2c0, &d);
        ptz_sensor(&ptz, SH_P, d, ok);
        ok = mt6701_read(i2c1, &d);
        ptz_sensor(&ptz, SH_S, d, ok);
        float ia = isense_ma(ADC_ISEN_A), ib = isense_ma(ADC_ISEN_B);
        motors_apply(ptz_step(&ptz, CTRL_US * 1e-6f, !gpio_get(PIN_NFAULT), ia, ib));

        if (stream_hz > 0 && tick - last_stream >= (uint32_t)(1000 / stream_hz)) {
            char s[96];
            last_stream = tick;
            ptz_format_state(&ptz, s, sizeof(s));
            send_line(stream_ch, s);
        }
        if (tick % 50 == 0) led_update(tick);
    }
}
