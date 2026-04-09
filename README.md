# ESP32-S3 CAM Still Image on Request

This project turns your ESP32-S3 + OV2640 board into a still-image camera that responds to commands from a host computer over USB serial.

## What it does

- Keeps camera in JPEG mode
- Uses VGA (`640x480`) by default
- Waits for a command from Python
- Captures one frame per request
- Sends image bytes back in a compact binary packet

## Host connection

Use two different ports:

- Flashing port: `/dev/tty.usbserial-*` (UART bridge)
- Image command/data port: `/dev/cu.usbmodem*` (USB Serial/JTAG)
- Default protocol speed: `921600`

## Firmware commands

Send one ASCII command followed by newline (`\n`):

- `PING`  
  Returns packet header with magic `PONG`
- `CAP`  
  Captures one JPEG frame and returns it
- `SET QVGA|VGA|SVGA|XGA|SXGA|UXGA`  
  Changes capture resolution

## Packet format

Every response starts with a 16-byte header:

- Bytes `0..3`: magic (`IMG0`, `ACK0`, `PONG`, or `ERR0`)
- Bytes `4..7`: payload length (little-endian `uint32`)
- Bytes `8..9`: width (`uint16`, for image packets)
- Bytes `10..11`: height (`uint16`, for image packets)
- Bytes `12..15`: status/error code (`uint32`)

For `IMG0`, the header is followed by `payload length` JPEG bytes.

## Build and flash

From this project directory:

```bash
export IDF_PYTHON_ENV_PATH=/Users/yben/.espressif/tools/python/v5.5.3/venv
export IDF_PYTHON_CHECK_CONSTRAINTS=no
source /Users/yben/.espressif/v5.5.3/esp-idf/export.sh --prefer-system
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/tty.usbserial-1110 flash
```

If the serial port changes, list ports and use the current one:

```bash
ls /dev/tty.usbserial-*
ls /dev/cu.usbmodem*
```

## Capture script

This repository includes `capture_once.py` for one-shot capture with retries, protocol sync, JPEG size verification, and optional frame discarding before final capture.

Install Python dependency in your environment if needed:

```bash
/Users/yben/Documents/slowplay/scripts/circle-recognition/.venv/bin/python -m pip install pyserial
```

Sample capture command (stable SXGA profile):

```bash
/Users/yben/Documents/slowplay/scripts/circle-recognition/.venv/bin/python /Users/yben/Documents/slowplay/scripts/esp_setup/esp_cam/esp32s3-cam-still-image/capture_once.py --skip-decode --port /dev/cu.usbmodem11201 --size SXGA --baud 460800 --payload-timeout 30 --retries 6 --max-bytes 500000 --discard-captures 2
```

Sample capture command (UXGA profile):

```bash
/Users/yben/Documents/slowplay/scripts/circle-recognition/.venv/bin/python /Users/yben/Documents/slowplay/scripts/esp_setup/esp_cam/esp32s3-cam-still-image/capture_once.py --skip-decode --port /dev/cu.usbmodem11201 --size UXGA --baud 460800 --payload-timeout 35 --retries 6 --max-bytes 1200000 --discard-captures 2
```

## Notes

- The current firmware is optimized for request/response still capture, not continuous UVC streaming.
- OV2640 max is `UXGA (1600x1200)`, supported by `SET UXGA`.
- Firmware auto-increases JPEG compression level at higher resolutions to keep transfer stable.
- Flash with `/dev/tty.usbserial-*`, then send capture commands on `/dev/cu.usbmodem*`.
