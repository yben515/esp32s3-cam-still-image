#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_camera.h"
#include "esp_psram.h"
#include "esp_heap_caps.h"
#include "usb_device_uvc.h"

static const char *TAG = "ESP32-S3-CAM-USB";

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
#define FRAME_RATE 10
#define MJPEG_QUALITY 14
#define UVC_BUFFER_SIZE (400 * 1024)

typedef struct {
    camera_fb_t *cam_fb;
    uvc_fb_t uvc_fb;
    bool streaming;
    int req_width;
    int req_height;
    int req_rate;
    int effective_rate;
    uint8_t warmup_frames;
} uvc_cam_ctx_t;

static uvc_cam_ctx_t s_uvc_ctx = {0};
static uint8_t *s_uvc_xfer_buffer = NULL;
static uint32_t s_drop_count = 0;
static uint32_t s_frame_count = 0;
static uint32_t s_bad_jpeg_count = 0;
static framesize_t width_height_to_framesize(int width, int height);
static bool is_valid_jpeg(const camera_fb_t *fb);

static int clamp_rate(int rate)
{
    if (rate <= 0) {
        return FRAME_RATE;
    }
    if (rate > 30) {
        return 30;
    }
    return rate;
}

static framesize_t select_framesize(int width, int height, int rate)
{
    framesize_t fs = width_height_to_framesize(width, height);
    if (rate >= 15 && fs > FRAMESIZE_VGA) {
        return FRAMESIZE_VGA;
    }
    return fs;
}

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

static framesize_t width_height_to_framesize(int width, int height)
{
    if (width >= 1280 || height >= 720) {
        return FRAMESIZE_HD;
    }
    if (width >= 800 || height >= 600) {
        return FRAMESIZE_SVGA;
    }
    if (width >= 640 || height >= 480) {
        return FRAMESIZE_VGA;
    }
    if (width >= 480 || height >= 320) {
        return FRAMESIZE_HVGA;
    }
    return FRAMESIZE_QVGA;
}

static esp_err_t init_psram(void)
{
    esp_err_t ret = esp_psram_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PSRAM init failed: 0x%x", ret);
        return ret;
    }
    size_t psram_size = esp_psram_get_size();
    ESP_LOGI(TAG, "PSRAM: %d MB", psram_size / (1024 * 1024));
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
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = MJPEG_QUALITY,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t ret = esp_camera_init(&camera_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", ret);
        return ret;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_brightness(s, 0);
        s->set_contrast(s, 0);
        s->set_saturation(s, 0);
        s->set_special_effect(s, 0);
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
        s->set_wb_mode(s, 0);
        s->set_exposure_ctrl(s, 1);
        s->set_ae_level(s, 0);
        s->set_aec2(s, 0);
        s->set_gain_ctrl(s, 1);
        s->set_gainceiling(s, GAINCEILING_8X);
        s->set_bpc(s, 1);
        s->set_wpc(s, 1);
        s->set_hmirror(s, 0);
        s->set_vflip(s, 0);
        s->set_dcw(s, 1);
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

static esp_err_t uvc_start_cb(uvc_format_t format, int width, int height, int rate, void *cb_ctx)
{
    uvc_cam_ctx_t *ctx = (uvc_cam_ctx_t *)cb_ctx;
    sensor_t *sensor = esp_camera_sensor_get();
    if (format != UVC_FORMAT_JPEG) {
        ESP_LOGW(TAG, "Host requested unsupported format: %d", format);
        return ESP_ERR_NOT_SUPPORTED;
    }

    ctx->req_width = width;
    ctx->req_height = height;
    ctx->req_rate = rate;
    ctx->effective_rate = clamp_rate(rate);
    ctx->warmup_frames = 4;

    if (sensor) {
        framesize_t fs = select_framesize(width, height, ctx->effective_rate);
        int quality = MJPEG_QUALITY;
        if (ctx->effective_rate >= 20) {
            quality = MJPEG_QUALITY + 4;
        } else if (ctx->effective_rate >= 15) {
            quality = MJPEG_QUALITY + 2;
        }
        if (quality > 30) {
            quality = 30;
        }
        sensor->set_framesize(sensor, fs);
        sensor->set_quality(sensor, quality);
    }

    for (int i = 0; i < ctx->warmup_frames; i++) {
        camera_fb_t *warmup_fb = esp_camera_fb_get();
        if (!warmup_fb) {
            break;
        }
        esp_camera_fb_return(warmup_fb);
    }
    ctx->warmup_frames = 0;
    ctx->streaming = true;
    gpio_set_level(STATUS_LED_GPIO, 1);
    ESP_LOGI(TAG, "UVC start: %dx%d @%dfps (effective=%dfps)", width, height, rate, ctx->effective_rate);
    return ESP_OK;
}

static uvc_fb_t *uvc_fb_get_cb(void *cb_ctx)
{
    uvc_cam_ctx_t *ctx = (uvc_cam_ctx_t *)cb_ctx;
    if (!ctx->streaming || ctx->cam_fb != NULL) {
        return NULL;
    }

    for (int attempt = 0; attempt < 3; attempt++) {
        ctx->cam_fb = esp_camera_fb_get();
        if (!ctx->cam_fb) {
            continue;
        }
        if (ctx->cam_fb->len > UVC_BUFFER_SIZE) {
            s_drop_count++;
            ESP_LOGW(TAG, "frame too large: %u > %u", (unsigned)ctx->cam_fb->len, (unsigned)UVC_BUFFER_SIZE);
            esp_camera_fb_return(ctx->cam_fb);
            ctx->cam_fb = NULL;
            continue;
        }
        if (!is_valid_jpeg(ctx->cam_fb)) {
            s_bad_jpeg_count++;
            s_drop_count++;
            if ((s_bad_jpeg_count % 20) == 1) {
                ESP_LOGW(TAG, "bad jpeg markers len=%u bad=%lu drops=%lu", (unsigned)ctx->cam_fb->len, (unsigned long)s_bad_jpeg_count, (unsigned long)s_drop_count);
            }
            esp_camera_fb_return(ctx->cam_fb);
            ctx->cam_fb = NULL;
            continue;
        }
        break;
    }

    if (!ctx->cam_fb) {
        s_drop_count++;
        if ((s_drop_count % 30) == 1) {
            ESP_LOGW(TAG, "camera frame unavailable, drops=%lu", (unsigned long)s_drop_count);
        }
        return NULL;
    }

    struct timeval tv = {0};
    gettimeofday(&tv, NULL);

    ctx->uvc_fb.buf = ctx->cam_fb->buf;
    ctx->uvc_fb.len = ctx->cam_fb->len;
    ctx->uvc_fb.width = ctx->cam_fb->width;
    ctx->uvc_fb.height = ctx->cam_fb->height;
    ctx->uvc_fb.format = UVC_FORMAT_JPEG;
    ctx->uvc_fb.timestamp = tv;
    s_frame_count++;
    if ((s_frame_count % 120) == 1) {
        ESP_LOGI(TAG, "uvc frame ok: %ux%u len=%u frames=%lu drops=%lu", (unsigned)ctx->uvc_fb.width, (unsigned)ctx->uvc_fb.height, (unsigned)ctx->uvc_fb.len, (unsigned long)s_frame_count, (unsigned long)s_drop_count);
    }
    return &ctx->uvc_fb;
}

static void uvc_fb_return_cb(uvc_fb_t *fb, void *cb_ctx)
{
    uvc_cam_ctx_t *ctx = (uvc_cam_ctx_t *)cb_ctx;
    (void)fb;
    if (ctx->cam_fb) {
        esp_camera_fb_return(ctx->cam_fb);
        ctx->cam_fb = NULL;
    }
}

static void uvc_stop_cb(void *cb_ctx)
{
    uvc_cam_ctx_t *ctx = (uvc_cam_ctx_t *)cb_ctx;
    ctx->streaming = false;
    ctx->warmup_frames = 0;
    if (ctx->cam_fb) {
        esp_camera_fb_return(ctx->cam_fb);
        ctx->cam_fb = NULL;
    }
    gpio_set_level(STATUS_LED_GPIO, 0);
    ESP_LOGI(TAG, "UVC stop");
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3-CAM USB UVC starting");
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

    s_uvc_xfer_buffer = heap_caps_malloc(UVC_BUFFER_SIZE, MALLOC_CAP_8BIT);
    if (!s_uvc_xfer_buffer) {
        ESP_LOGE(TAG, "UVC transfer buffer alloc failed");
        return;
    }

    uvc_device_config_t uvc_cfg = {
        .uvc_buffer = s_uvc_xfer_buffer,
        .uvc_buffer_size = UVC_BUFFER_SIZE,
        .start_cb = uvc_start_cb,
        .fb_get_cb = uvc_fb_get_cb,
        .fb_return_cb = uvc_fb_return_cb,
        .stop_cb = uvc_stop_cb,
        .cb_ctx = &s_uvc_ctx,
    };

    ESP_ERROR_CHECK(uvc_device_config(0, &uvc_cfg));
    ESP_ERROR_CHECK(uvc_device_init());

    ESP_LOGI(TAG, "UVC ready. Open QuickTime/OBS and select ESP UVC Device");
    ESP_LOGI(TAG, "Use native USB data port for video (not UART bridge)");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
