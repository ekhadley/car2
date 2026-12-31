// The ESP32 between the torque sensor and the power steering computer. It passes the driver's push through and adds the push that the laptop asks for.
//
// D35 and D34 read the sensor's two signals (red and green) through 3.3k and 6.8k resistors. D26 and D25 create the two voltages for the computer
// (black and white). D23 switches both relays: off, the sensor itself is connected to the computer.
//
// core.c decides everything. This file only connects it to the hardware:
// - control() has the second processor for itself. It runs once per millisecond, and it alone touches the pins and the watchdog.
// - The first processor reads commands from USB and answers each one, so a slow or broken laptop can't hold up the driver's push.
// - It also sends every sensor reading. control() drops them into a queue and never waits for it, so when they can't be sent they are lost.
// - The chip's RTC watchdog resets it when control() stops for 10 ms. A reset releases D23, and the relays go back to the sensor.
// - A program error restarts only the processors, and the pins would keep their state meanwhile. So the first thing that happens then is that D23 is released.
#include "core.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include "driver/dac_oneshot.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hal/wdt_hal.h"
#include "soc/gpio_reg.h"
#include "soc/rtc.h"

#define RELAYS GPIO_NUM_23
#define RED ADC_CHANNEL_7       // D35
#define GREEN ADC_CHANNEL_6     // D34
#define PERIOD 1000             // microseconds
#define WATCHDOG 10             // milliseconds
#define SAMPLES 4
#define BAUD 460800

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t calibration;
static dac_oneshot_handle_t black, white;
static wdt_hal_context_t watchdog = RWDT_HAL_CONTEXT_DEFAULT();

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;   // guards the three below, which both processors use
static Command waiting;
static bool has_waiting;
static Core shown;
static int slowest;
static QueueHandle_t blocks;    // of Readings, from control() to send_readings()

// ESP-IDF calls this function first after any program error, and the linker puts ours in front of it (--wrap in platformio.ini).
// It releases the pin and doesn't only set it low, because control() may still be running on the other processor and would set it high again.
void __real_esp_panic_handler_increment_entry_count(void);
void IRAM_ATTR __wrap_esp_panic_handler_increment_entry_count(void) {
    REG_WRITE(GPIO_ENABLE_W1TC_REG, BIT(RELAYS));
    __real_esp_panic_handler_increment_entry_count();
}

static int millivolts(adc_channel_t channel) {
    int raw, mv;
    ESP_ERROR_CHECK(adc_oneshot_read(adc, channel, &raw));
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(calibration, raw, &mv));
    return mv;
}

static void feed(void) {
    wdt_hal_write_protect_disable(&watchdog);
    wdt_hal_feed(&watchdog);
    wdt_hal_write_protect_enable(&watchdog);
}

static void start_watchdog(void) {
    wdt_hal_init(&watchdog, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&watchdog);
    wdt_hal_config_stage(&watchdog, WDT_STAGE0, rtc_clk_slow_freq_get_hz() * WATCHDOG / 1000, WDT_STAGE_ACTION_RESET_RTC);
    wdt_hal_enable(&watchdog);
    wdt_hal_write_protect_enable(&watchdog);
}

static void control(void *unused) {
    Core core;
    Readings readings = {0};
    core_start(&core, (uint32_t)esp_timer_get_time());
    start_watchdog();
    int64_t next = esp_timer_get_time(), before = next;
    while (true) {
        while (esp_timer_get_time() < next) {}
        next = esp_timer_get_time() + PERIOD;
        feed();

        int red = 0, green = 0;
        for (int i = 0; i < SAMPLES; i++) {
            red += millivolts(RED);
            green += millivolts(GREEN);
        }

        Command command;
        portENTER_CRITICAL(&lock);
        bool fresh = has_waiting;
        command = waiting;
        has_waiting = false;
        portEXIT_CRITICAL(&lock);
        if (fresh && command.kind == COMMAND_CRASH) abort();
        while (fresh && command.kind == COMMAND_HANG) {}

        int64_t now = esp_timer_get_time();
        core_step(&core, (uint32_t)now, red / SAMPLES, green / SAMPLES, fresh ? &command : NULL);
        ESP_ERROR_CHECK(dac_oneshot_output_voltage(black, core.black));
        ESP_ERROR_CHECK(dac_oneshot_output_voltage(white, core.white));
        gpio_set_level(RELAYS, core.relays);
        if (collect(&readings, &core, (uint32_t)(now / 1000))) xQueueSend(blocks, &readings, 0);

        portENTER_CRITICAL(&lock);
        shown = core;
        if (now - before > slowest) slowest = (int)(now - before);
        portEXIT_CRITICAL(&lock);
        before = now;
    }
}

static void send_readings(void *unused) {
    static Readings readings;
    static char text[192];
    while (true) {
        if (xQueueReceive(blocks, &readings, portMAX_DELAY)) uart_write_bytes(UART_NUM_0, text, format_readings(text, sizeof text, &readings));
    }
}

// Drives both outputs high and low and reads the pins back, with the relays off
static void check_outputs(void) {
    for (int high = 1; high >= 0; high--) {
        ESP_ERROR_CHECK(dac_oneshot_output_voltage(black, high ? 230 : 20));
        ESP_ERROR_CHECK(dac_oneshot_output_voltage(white, high ? 230 : 20));
        vTaskDelay(pdMS_TO_TICKS(5));
        if (gpio_get_level(GPIO_NUM_25) != high || gpio_get_level(GPIO_NUM_26) != high) {
            while (true) {
                uart_write_bytes(UART_NUM_0, "D25 or D26 has no output voltage\n", 33);
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        }
    }
}

void app_main(void) {
    gpio_set_level(RELAYS, 0);
    gpio_set_direction(RELAYS, GPIO_MODE_OUTPUT);
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 4096, 0, NULL, 0));
    uart_config_t line_settings = {.baud_rate = BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &line_settings));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, GPIO_NUM_1, GPIO_NUM_3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));   // without the console, nothing else connects the pins

    adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &adc));
    adc_oneshot_chan_cfg_t channel = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, RED, &channel));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, GREEN, &channel));
    adc_cali_line_fitting_config_t fitting = {.unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12, .default_vref = 1100};
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&fitting, &calibration));

    dac_oneshot_config_t black_pin = {.chan_id = DAC_CHAN_1}, white_pin = {.chan_id = DAC_CHAN_0};   // D26, D25
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&black_pin, &black));
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&white_pin, &white));
    gpio_input_enable(GPIO_NUM_25);
    gpio_input_enable(GPIO_NUM_26);
    check_outputs();

    blocks = xQueueCreate(8, sizeof(Readings));
    assert(blocks);
    xTaskCreatePinnedToCore(send_readings, "readings", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(control, "control", 8192, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    char line[64], answer[160];
    int length = 0;
    while (true) {
        char letter;
        if (uart_read_bytes(UART_NUM_0, &letter, 1, portMAX_DELAY) != 1) continue;
        if (letter != '\n') {
            if (length < (int)sizeof line - 1) line[length++] = letter;   // a line that is too long fails its checksum
            continue;
        }
        line[length] = 0;
        length = 0;
        Command command;
        if (!parse_command(line, &command)) continue;   // garbled: no answer, and the laptop notices that
        portENTER_CRITICAL(&lock);
        waiting = command;
        has_waiting = true;
        portEXIT_CRITICAL(&lock);
        vTaskDelay(pdMS_TO_TICKS(2));                   // control() has taken it by then
        portENTER_CRITICAL(&lock);
        Core core = shown;
        int worst = slowest;
        slowest = 0;
        portEXIT_CRITICAL(&lock);
        uart_write_bytes(UART_NUM_0, answer, format_status(answer, sizeof answer, &core, worst, (uint32_t)(esp_timer_get_time() / 1000), esp_reset_reason()));
    }
}
