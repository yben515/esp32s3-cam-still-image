#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_camera.h"
#include "esp_psram.h"

static const char *TAG = "ESP32-S3-CAM-STILL";

#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 15
#define CAM_PIN_SIOD 4
#define CAM_PIN_SIOC 5
#define CAM_PIN_D7 16
#define CAM_PIN_D6 17
#define CAM_PIN_D5 18
#define CAM_PIN_D4 12
#define CAM_PIN_D3 10
#define CAM_PIN_D2 8
#define CAM_PIN_D1 9
#define CAM_PIN_D0 11
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF 7
#define CAM_PIN_PCLK 13

#define STATUS_LED_GPIO 2
#define UART_PORT UART_NUM_0
#define UART_BAUD_RATE 921600
#define UART_RX_BUFFER_SIZE 2048
#define UART_TX_BUFFER_SIZE 4096
#define UART_TIMEOUT_MS 100
#define MJPEG_QUALITY 10
#define MAX_JPEG_SIZE (2500 * 1024)
#define CMD_BUFFER_SIZE 64
#define CAPTURE_FB_RETRIES 3

typedef enum {
    TRANSPORT_NONE = 0,
    TRANSPORT_UART0 = 1,
    TRANSPORT_USB_JTAG = 2,
} transport_t;

static framesize_t s_frame_size = FRAMESIZE_VGA;

static void init_status_led(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << STATUS_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(STATUS_LED_GPIO, 0);
}

static esp_err_t init_psram(void)
{
    esp_err_t ret = esp_psram_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PSRAM init failed: 0x%x", ret);
        return ret;
    }
    ESP_LOGI(TAG, "PSRAM: %d MB", esp_psram_get_size() / (1024 * 1024));
    return ESP_OK;
}

static esp_err_t init_camera(void)
{
    camera_config_t camera_config = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sscb_sda = CAM_PIN_SIOD,
        .pin_sscb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 8000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = s_frame_size,
        .jpeg_quality = MJPEG_QUALITY,
        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t ret = esp_camera_init(&camera_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", ret);
        return ret;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        sensor->set_brightness(sensor, 0);
        sensor->set_contrast(sensor, 0);
        sensor->set_saturation(sensor, 0);
        sensor->set_special_effect(sensor, 0);
        sensor->set_whitebal(sensor, 1);
        sensor->set_awb_gain(sensor, 1);
        sensor->set_wb_mode(sensor, 0);
        sensor->set_exposure_ctrl(sensor, 1);
        sensor->set_ae_level(sensor, 0);
        sensor->set_aec2(sensor, 0);
        sensor->set_gain_ctrl(sensor, 1);
        sensor->set_gainceiling(sensor, GAINCEILING_8X);
        sensor->set_bpc(sensor, 1);
        sensor->set_wpc(sensor, 1);
        sensor->set_hmirror(sensor, 0);
        sensor->set_vflip(sensor, 0);
        sensor->set_dcw(sensor, 1);
    }

    return ESP_OK;
}

static bool is_valid_jpeg(const camera_fb_t *fb)
{
    if (!fb || fb->len < 4) {
        return false;
    }
    return fb->buf[0] == 0xFF && fb->buf[1] == 0xD8 &&
           fb->buf[fb->len - 2] == 0xFF && fb->buf[fb->len - 1] == 0xD9;
}

static esp_err_t init_serial(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, UART_TX_BUFFER_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        usb_cfg.rx_buffer_size = 1024;
        usb_cfg.tx_buffer_size = 2048;
        ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));
    }
    return ESP_OK;
}

static int quality_for_framesize(framesize_t fs)
{
    if (fs >= FRAMESIZE_QXGA) {
        return 24;
    }
    if (fs >= FRAMESIZE_UXGA) {
        return 14;
    }
    if (fs >= FRAMESIZE_SXGA) {
        return 13;
    }
    if (fs >= FRAMESIZE_XGA) {
        return 12;
    }
    if (fs >= FRAMESIZE_SVGA) {
        return 11;
    }
    if (fs >= FRAMESIZE_VGA) {
        return 10;
    }
    return 9;
}

static bool transport_write(transport_t transport, const uint8_t *data, size_t len, TickType_t ticks_to_wait)
{
    size_t sent = 0;
    int idle_retries = 0;
    const int max_idle_retries = (transport == TRANSPORT_USB_JTAG) ? 5000 : 100;
    while (sent < len) {
        int n = 0;
        if (transport == TRANSPORT_UART0) {
            n = uart_write_bytes(UART_PORT, (const char *)(data + sent), len - sent);
        } else if (transport == TRANSPORT_USB_JTAG) {
            size_t to_write = len - sent;
            if (to_write > 256) {
                to_write = 256;
            }
            n = usb_serial_jtag_write_bytes(data + sent, to_write, ticks_to_wait);
        } else {
            return false;
        }
        if (n < 0) {
            return false;
        }
        if (n == 0) {
            idle_retries++;
            if (idle_retries > max_idle_retries) {
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        idle_retries = 0;
        sent += (size_t)n;
    }
    return true;
}

static esp_err_t transport_wait_tx_done(transport_t transport, TickType_t ticks_to_wait)
{
    if (transport == TRANSPORT_UART0) {
        return uart_wait_tx_done(UART_PORT, ticks_to_wait);
    }
    if (transport == TRANSPORT_USB_JTAG) {
        return usb_serial_jtag_wait_tx_done(ticks_to_wait);
    }
    return ESP_ERR_INVALID_ARG;
}

static int read_command_line(char *buffer, size_t buffer_len, transport_t *out_transport)
{
    size_t idx = 0;
    uint8_t byte_uart = 0;
    uint8_t byte_usb = 0;
    transport_t src_transport = TRANSPORT_NONE;
    while (idx < (buffer_len - 1)) {
        int n_uart = uart_read_bytes(UART_PORT, &byte_uart, 1, pdMS_TO_TICKS(1));
        int n_usb = usb_serial_jtag_read_bytes(&byte_usb, 1, pdMS_TO_TICKS(1));
        uint8_t byte = 0;
        if (n_uart > 0) {
            src_transport = TRANSPORT_UART0;
            byte = byte_uart;
        } else if (n_usb > 0) {
            src_transport = TRANSPORT_USB_JTAG;
            byte = byte_usb;
        } else {
            vTaskDelay(pdMS_TO_TICKS(UART_TIMEOUT_MS));
            continue;
        }
        if (byte == '\r') {
            continue;
        }
        if (byte == '\n') {
            break;
        }
        buffer[idx++] = (char)byte;
    }
    buffer[idx] = '\0';
    *out_transport = src_transport;
    return (int)idx;
}

static void send_header(transport_t transport, const char *magic, uint32_t len, uint16_t width, uint16_t height, uint32_t status)
{
    uint8_t header[16];
    memcpy(&header[0], magic, 4);
    header[4] = (uint8_t)(len & 0xFF);
    header[5] = (uint8_t)((len >> 8) & 0xFF);
    header[6] = (uint8_t)((len >> 16) & 0xFF);
    header[7] = (uint8_t)((len >> 24) & 0xFF);
    header[8] = (uint8_t)(width & 0xFF);
    header[9] = (uint8_t)((width >> 8) & 0xFF);
    header[10] = (uint8_t)(height & 0xFF);
    header[11] = (uint8_t)((height >> 8) & 0xFF);
    header[12] = (uint8_t)(status & 0xFF);
    header[13] = (uint8_t)((status >> 8) & 0xFF);
    header[14] = (uint8_t)((status >> 16) & 0xFF);
    header[15] = (uint8_t)((status >> 24) & 0xFF);
    transport_write(transport, header, sizeof(header), pdMS_TO_TICKS(200));
}

static void send_error(transport_t transport, uint32_t code)
{
    send_header(transport, "ERR0", 0, 0, 0, code);
}

static void handle_capture(transport_t transport)
{
    camera_fb_t *fb = NULL;
    for (int i = 0; i < CAPTURE_FB_RETRIES; i++) {
        gpio_set_level(STATUS_LED_GPIO, 1);
        fb = esp_camera_fb_get();
        gpio_set_level(STATUS_LED_GPIO, 0);
        if (fb) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    if (!fb) {
        send_error(transport, 1);
        return;
    }
    if (!is_valid_jpeg(fb)) {
        esp_camera_fb_return(fb);
        send_error(transport, 2);
        return;
    }
    if (fb->len > MAX_JPEG_SIZE) {
        esp_camera_fb_return(fb);
        send_error(transport, 3);
        return;
    }
    send_header(transport, "IMG0", fb->len, fb->width, fb->height, 0);
    if (!transport_write(transport, fb->buf, fb->len, pdMS_TO_TICKS(10000))) {
        esp_camera_fb_return(fb);
        return;
    }
    int tx_timeout_ms = (int)((fb->len * 12) / (UART_BAUD_RATE / 1000));
    if (tx_timeout_ms < 1000) {
        tx_timeout_ms = 1000;
    }
    tx_timeout_ms += 500;
    if (transport == TRANSPORT_USB_JTAG && tx_timeout_ms < 6000) {
        tx_timeout_ms = 6000;
    }
    transport_wait_tx_done(transport, pdMS_TO_TICKS(tx_timeout_ms));
    esp_camera_fb_return(fb);
}

static bool parse_framesize(const char *token, framesize_t *out)
{
    if (strcmp(token, "QQVGA") == 0) {
        *out = FRAMESIZE_QQVGA;
        return true;
    }
    if (strcmp(token, "QCIF") == 0) {
        *out = FRAMESIZE_QCIF;
        return true;
    }
    if (strcmp(token, "HQVGA") == 0) {
        *out = FRAMESIZE_HQVGA;
        return true;
    }
    if (strcmp(token, "QVGA") == 0) {
        *out = FRAMESIZE_QVGA;
        return true;
    }
    if (strcmp(token, "CIF") == 0) {
        *out = FRAMESIZE_CIF;
        return true;
    }
    if (strcmp(token, "HVGA") == 0) {
        *out = FRAMESIZE_HVGA;
        return true;
    }
    if (strcmp(token, "VGA") == 0) {
        *out = FRAMESIZE_VGA;
        return true;
    }
    if (strcmp(token, "SVGA") == 0) {
        *out = FRAMESIZE_SVGA;
        return true;
    }
    if (strcmp(token, "XGA") == 0) {
        *out = FRAMESIZE_XGA;
        return true;
    }
    if (strcmp(token, "HD") == 0) {
        *out = FRAMESIZE_HD;
        return true;
    }
    if (strcmp(token, "SXGA") == 0) {
        *out = FRAMESIZE_SXGA;
        return true;
    }
    if (strcmp(token, "UXGA") == 0) {
        *out = FRAMESIZE_UXGA;
        return true;
    }
    if (strcmp(token, "QXGA") == 0) {
        *out = FRAMESIZE_QXGA;
        return true;
    }
    return false;
}

static bool parse_wb_mode(const char *token, int *out_mode)
{
    if (strcmp(token, "AUTO") == 0) {
        *out_mode = 0;
        return true;
    }
    if (strcmp(token, "SUNNY") == 0) {
        *out_mode = 1;
        return true;
    }
    if (strcmp(token, "CLOUDY") == 0) {
        *out_mode = 2;
        return true;
    }
    if (strcmp(token, "OFFICE") == 0) {
        *out_mode = 3;
        return true;
    }
    if (strcmp(token, "HOME") == 0) {
        *out_mode = 4;
        return true;
    }
    return false;
}

static void handle_set_size(const char *cmd, transport_t transport)
{
    const char *prefix = "SET ";
    if (strncmp(cmd, prefix, strlen(prefix)) != 0) {
        send_error(transport, 4);
        return;
    }
    const char *size_name = cmd + strlen(prefix);
    framesize_t fs = FRAMESIZE_VGA;
    if (!parse_framesize(size_name, &fs)) {
        send_error(transport, 5);
        return;
    }
    sensor_t *sensor = esp_camera_sensor_get();
    if (!sensor) {
        send_error(transport, 6);
        return;
    }
    if (sensor->set_framesize(sensor, fs) != 0) {
        send_error(transport, 7);
        return;
    }
    if (sensor->set_quality(sensor, quality_for_framesize(fs)) != 0) {
        send_error(transport, 9);
        return;
    }
    if (fs >= FRAMESIZE_SXGA) {
        sensor->set_dcw(sensor, 0);
    } else {
        sensor->set_dcw(sensor, 1);
    }
    for (int i = 0; i < 3; i++) {
        camera_fb_t *warmup_fb = esp_camera_fb_get();
        if (!warmup_fb) {
            break;
        }
        esp_camera_fb_return(warmup_fb);
    }
    s_frame_size = fs;
    send_header(transport, "ACK0", 0, 0, 0, 0);
}

static void handle_set_wb(const char *cmd, transport_t transport)
{
    const char *prefix = "SETWB ";
    if (strncmp(cmd, prefix, strlen(prefix)) != 0) {
        send_error(transport, 10);
        return;
    }

    int wb_mode = 0;
    if (!parse_wb_mode(cmd + strlen(prefix), &wb_mode)) {
        send_error(transport, 11);
        return;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (!sensor) {
        send_error(transport, 6);
        return;
    }

    if (sensor->set_whitebal(sensor, 1) != 0) {
        send_error(transport, 12);
        return;
    }

    int awb_gain = (wb_mode == 0) ? 1 : 0;
    if (sensor->set_awb_gain(sensor, awb_gain) != 0) {
        send_error(transport, 13);
        return;
    }

    if (sensor->set_wb_mode(sensor, wb_mode) != 0) {
        send_error(transport, 14);
        return;
    }

    send_header(transport, "ACK0", 0, 0, 0, 0);
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 still image server starting");
    ESP_LOGI(TAG, "IDF: %s", esp_get_idf_version());

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_status_led();
    ESP_ERROR_CHECK(init_psram());
    ESP_ERROR_CHECK(init_camera());
    ESP_ERROR_CHECK(init_serial());

    for (int i = 0; i < 4; i++) {
        camera_fb_t *warmup_fb = esp_camera_fb_get();
        if (!warmup_fb) {
            break;
        }
        esp_camera_fb_return(warmup_fb);
    }

    esp_log_level_set("*", ESP_LOG_NONE);

    ESP_LOGI(TAG, "Ready on UART0 @ %d baud and USB Serial/JTAG", UART_BAUD_RATE);
    ESP_LOGI(TAG, "Commands: CAP, PING, SET <QQVGA|QCIF|HQVGA|QVGA|CIF|HVGA|VGA|SVGA|XGA|HD|SXGA|UXGA|QXGA>, SETWB <AUTO|SUNNY|CLOUDY|OFFICE|HOME>");

    char cmd[CMD_BUFFER_SIZE];
    transport_t transport = TRANSPORT_NONE;
    while (1) {
        int len = read_command_line(cmd, sizeof(cmd), &transport);
        if (len <= 0 || transport == TRANSPORT_NONE) {
            continue;
        }
        if (strcmp(cmd, "CAP") == 0) {
            handle_capture(transport);
            continue;
        }
        if (strcmp(cmd, "PING") == 0) {
            send_header(transport, "PONG", 0, 0, 0, 0);
            continue;
        }
        if (strncmp(cmd, "SET ", 4) == 0) {
            handle_set_size(cmd, transport);
            continue;
        }
        if (strncmp(cmd, "SETWB ", 6) == 0) {
            handle_set_wb(cmd, transport);
            continue;
        }
        send_error(transport, 8);
    }
}
