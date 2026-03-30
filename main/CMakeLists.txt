idf_component_register(SRCS "esp32s3-cam-webserver.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver nvs_flash freertos espressif__usb_device_uvc
                    PRIV_REQUIRES esp_psram)
