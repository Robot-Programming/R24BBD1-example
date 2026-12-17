#include <stdio.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "wifi_provisioning.h"

#define WIFI_PROVISIONING_AP_SSID "MR24BSD1-Setup"

// XIAO ESP32C3: D6 = GPIO21 (TX), D7 = GPIO20 (RX)
#define SENSOR_UART_PORT UART_NUM_1
#define SENSOR_TX_PIN    GPIO_NUM_21
#define SENSOR_RX_PIN    GPIO_NUM_20
#define SENSOR_BAUD_RATE 9600
#define UART_BUF_SIZE    1024

// XIAO ESP32C3: D8 = GPIO8 (sensor S2), D9 = GPIO9 (sensor S1)
// Undocumented in the MR24BSD1 manual's protocol section (shown dashed/
// unconnected in the reference schematic) -- logged read-only for now.
#define SENSOR_S2_PIN GPIO_NUM_8
#define SENSOR_S1_PIN GPIO_NUM_9

#define FRAME_MAX_LEN 64
#define FRAME_START   0x55

// MR24BSD1 frame: 55 LEN_L LEN_H FUNC ADDR1 ADDR2 DATA... CRC_L CRC_H
// Per the manual: LEN = FUNC + ADDR1 + ADDR2 + DATA + CRC (2 bytes), i.e. it
// does NOT include the start byte or the two LEN bytes themselves.
// Total frame length = 1 (start) + 2 (LEN_L/LEN_H) + LEN.

static uint16_t calc_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static const char *environment_status_str(const uint8_t *d)
{
    // 3-byte pattern per manual: Nobody 00 FF FF, Static 01 00 FF, Movement 01 01 01
    if (d[0] == 0x00 && d[1] == 0xFF && d[2] == 0xFF) return "unoccupied";
    if (d[0] == 0x01 && d[1] == 0x00 && d[2] == 0xFF) return "someone stationary";
    if (d[0] == 0x01 && d[1] == 0x01 && d[2] == 0x01) return "someone moving";
    return "unknown";
}

static const char *in_out_bed_str(uint8_t v)
{
    switch (v) {
        case 0x00: return "out of bed";
        case 0x01: return "in bed";
        case 0x02: return "none (switch off)";
        default: return "unknown";
    }
}

static const char *sleep_state_str(uint8_t v)
{
    switch (v) {
        case 0x00: return "awake";
        case 0x01: return "light sleep";
        case 0x02: return "deep sleep";
        case 0x03: return "none (switch off)";
        default: return "unknown";
    }
}

static void decode_frame(const uint8_t *f, int len)
{
    // f[0]=0x55 f[1..2]=len f[3]=func f[4]=addr1 f[5]=addr2 f[6..]=data f[len-2..len-1]=crc
    if (len < 8) return;
    uint8_t func = f[3];
    uint8_t addr1 = f[4];
    uint8_t addr2 = f[5];
    const uint8_t *data = &f[6];
    int data_len = len - 8; // total - (start+len2+func+addr1+addr2) - crc2

    printf("func=0x%02X addr1=0x%02X addr2=0x%02X data_len=%d\n", func, addr1, addr2, data_len);

    if (addr1 == 0x05 && addr2 == 0x05 && data_len >= 3) {
        printf("[environment] %s\n", environment_status_str(data));
    } else if (addr1 == 0x03 && addr2 == 0x07 && data_len >= 1) {
        printf("[in/out bed] %s (raw=0x%02X)", in_out_bed_str(data[0]), data[0]);
        if (data_len > 1) {
            printf(" extra_bytes=");
            for (int i = 1; i < data_len; i++) printf("%02X ", data[i]);
        }
        printf("\n");
    } else if (addr1 == 0x03 && addr2 == 0x03 && data_len >= 1) {
        printf("[sleep state] %s (raw=0x%02X)\n", sleep_state_str(data[0]), data[0]);
    } else if (addr1 == 0x06 && addr2 == 0x01 && data_len >= 1) {
        printf("[heart rate] %u bpm\n", data[0]);
    } else if (addr1 == 0x01 && addr2 == 0x01 && data_len >= 1) {
        printf("[breathing rate] %u\n", data[0]);
    } else {
        printf("[data] ");
        for (int i = 0; i < data_len; i++) printf("%02X ", data[i]);
        printf("\n");
    }
}

// One-shot diagnostic: samples raw bytes at a handful of candidate baud
// rates and counts how many look like plausible frame data (0x55 start
// bytes, or bytes that are plain ASCII/printable) vs. noise, to help spot
// a baud-rate mismatch. Leaves the UART configured at SENSOR_BAUD_RATE
// when done, regardless of what it found.
static void scan_baud_rates(void)
{
    static const int candidates[] = { 9600, 19200, 38400, 57600, 115200, 256000 };
    uint8_t buf[64];

    printf("=== baud rate scan ===\n");
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        uart_set_baudrate(SENSOR_UART_PORT, candidates[i]);
        uart_flush_input(SENSOR_UART_PORT);

        int total = 0, start_bytes = 0, printable = 0;
        int64_t deadline = esp_timer_get_time() + 1500 * 1000; // 1.5s per rate
        while (esp_timer_get_time() < deadline) {
            int n = uart_read_bytes(SENSOR_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(50));
            for (int j = 0; j < n; j++) {
                total++;
                if (buf[j] == FRAME_START) start_bytes++;
                if (buf[j] >= 0x20 && buf[j] <= 0x7E) printable++;
            }
        }
        printf("  %7d baud: %4d bytes, %4d are 0x55, %4d printable\n",
               candidates[i], total, start_bytes, printable);
    }
    printf("=== end baud rate scan ===\n");

    uart_set_baudrate(SENSOR_UART_PORT, SENSOR_BAUD_RATE);
    uart_flush_input(SENSOR_UART_PORT);
}

static void uart_read_task(void *arg)
{
    uint8_t rx_byte;
    uint8_t frame[FRAME_MAX_LEN];
    int frame_idx = 0;
    int frame_expected_len = 0;
    int idle_count = 0;

    while (1) {
        int len = uart_read_bytes(SENSOR_UART_PORT, &rx_byte, 1, pdMS_TO_TICKS(100));
        if (len <= 0) {
            if (++idle_count % 50 == 0) { // ~every 5s of silence
                printf("uart_read_task alive, no RX for %d ms\n", idle_count * 100);
            }
            continue;
        }
        idle_count = 0;

        printf("RX byte: %02X\n", rx_byte);

        if (frame_idx == 0) {
            if (rx_byte == FRAME_START) {
                frame[frame_idx++] = rx_byte;
            }
            continue;
        }

        if (frame_idx < FRAME_MAX_LEN) {
            frame[frame_idx++] = rx_byte;
        }

        if (frame_idx == 3) {
            // LEN = FUNC + ADDR1 + ADDR2 + DATA + CRC: total frame length is
            // 1 (start) + 2 (LEN_L/LEN_H) + LEN.
            uint16_t len_field = frame[1] | (frame[2] << 8);
            frame_expected_len = 1 + 2 + len_field;
            if (frame_expected_len > FRAME_MAX_LEN || frame_expected_len < 8) {
                frame_idx = 0;
                frame_expected_len = 0;
                continue;
            }
        }

        if (frame_expected_len > 0 && frame_idx >= frame_expected_len) {
            // printf("Frame: ");
            for (int i = 0; i < frame_idx; i++) printf("%02X ", frame[i]);
            printf("\n");

            uint16_t received_crc = frame[frame_idx - 2] | (frame[frame_idx - 1] << 8);
            uint16_t computed_crc = calc_crc16(frame, frame_idx - 2);
            if (received_crc == computed_crc) {
                decode_frame(frame, frame_idx);
            } else {
                printf("CRC mismatch: got 0x%04X expected 0x%04X\n", received_crc, computed_crc);
            }

            frame_idx = 0;
            frame_expected_len = 0;
        }
    }
}

static QueueHandle_t s1_s2_evt_queue = NULL;

static void IRAM_ATTR s1_s2_isr_handler(void *arg)
{
    uint32_t gpio_num = (uint32_t)(uintptr_t)arg;
    xQueueSendFromISR(s1_s2_evt_queue, &gpio_num, NULL);
}

static void s1_s2_log_task(void *arg)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << SENSOR_S1_PIN) | (1ULL << SENSOR_S2_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&io_conf);

    s1_s2_evt_queue = xQueueCreate(16, sizeof(uint32_t));
    gpio_install_isr_service(0);
    gpio_isr_handler_add(SENSOR_S1_PIN, s1_s2_isr_handler, (void *)(uintptr_t)SENSOR_S1_PIN);
    gpio_isr_handler_add(SENSOR_S2_PIN, s1_s2_isr_handler, (void *)(uintptr_t)SENSOR_S2_PIN);

    // printf("[S1/S2] initial S1=%d S2=%d\n", gpio_get_level(SENSOR_S1_PIN), gpio_get_level(SENSOR_S2_PIN));

    uint32_t gpio_num;
    while (1) {
        if (xQueueReceive(s1_s2_evt_queue, &gpio_num, portMAX_DELAY)) {
            int s1 = gpio_get_level(SENSOR_S1_PIN);
            int s2 = gpio_get_level(SENSOR_S2_PIN);
            // printf("[S1/S2] changed pin=%u -> S1=%d S2=%d\n", (unsigned)gpio_num, s1, s2);
        }
    }
}

void app_main(void)
{
    uart_config_t uart_config = {
        .baud_rate = SENSOR_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(SENSOR_UART_PORT, UART_BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(SENSOR_UART_PORT, &uart_config);
    uart_set_pin(SENSOR_UART_PORT, SENSOR_TX_PIN, SENSOR_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    // uart_set_pin() does not touch the pin's pull resistors. A UART idles
    // HIGH, so if RX is actually floating (nothing driving it: sensor not
    // transmitting, or not really wired), noise can trip the start-bit
    // detector and produce a steady stream of garbage bytes that looks like
    // real traffic. Pulling RX up removes that false signal: if the bytes
    // stop (or become rare) after this, they were noise, not the sensor.
    gpio_set_pull_mode(SENSOR_RX_PIN, GPIO_PULLUP_ONLY);

    scan_baud_rates();

    // Start reading the sensor immediately: this must not wait on Wi-Fi
    // provisioning, which can block for a long time (or indefinitely, until
    // someone completes the captive portal) on first boot or when no AP is
    // in range.
    xTaskCreate(uart_read_task, "uart_read_task", 4096, NULL, 10, NULL);
    xTaskCreate(s1_s2_log_task, "s1_s2_log_task", 2048, NULL, 5, NULL);

    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    wifi_provisioning_config_t wifi_cfg = {
        .ap_ssid = WIFI_PROVISIONING_AP_SSID,
    };
    wifi_provisioning_connect(&wifi_cfg);
}
