# ESP32-S3 CAM Still Image on Request

This project turns your ESP32-S3 + OV2640/OV3660 board into a still-image camera that responds to commands from a host computer over USB serial.

## What it does

- Keeps camera in JPEG mode
- Uses VGA (`640x480`) by default
- Waits for a command from Python
- Captures one frame per request
- Sends image bytes back in a compact binary packet
- Supports extended frame sizes for OV3660 builds (up to `QXGA`, if supported by your `esp32-camera` version)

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
- `SET QQVGA|QCIF|HQVGA|QVGA|CIF|HVGA|VGA|SVGA|XGA|HD|SXGA|UXGA|QXGA`  
  Changes capture resolution
- `SETWB AUTO|SUNNY|CLOUDY|OFFICE|HOME`  
  Sets white-balance mode (`AUTO` is default)

Notes:
- `QXGA` is available on OV3660-capable `esp32-camera` builds.
- On older component versions where `QXGA` is not defined, firmware will safely reject `SET QXGA`.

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

Current dual-port setup example (new board):

```bash
# flash/UART port
idf.py -p /dev/tty.usbmodem5C372145511 flash
```

Legacy flash port example (previous board):

```bash
idf.py -p /dev/tty.usbserial-1110 flash
```


If the serial port changes, list ports and use the current one:

```bash
ls /dev/tty.usbserial-*
ls /dev/tty.usbmodem*
ls /dev/cu.usbmodem*
```
/dev/cu.usbmodem5C372145511
/dev/cu.usbmodem11201
/dev/tty.usbmodem5C372145511 

## Capture script

This repository includes `capture_once.py` for one-shot capture with retries, protocol sync, JPEG size verification, white-balance selection, and optional frame discarding before final capture.

Install Python dependency in your environment if needed:

```bash
python -m pip install pyserial
```

Sample capture command (stable SXGA profile):

```bash
# current dual-port setup (capture on USB Serial/JTAG port)
python ./capture_once.py --skip-decode --port /dev/cu.usbmodem11201 --size SXGA --wb OFFICE --baud 460800 --payload-timeout 35 --retries 6 --max-bytes 1200000 --discard-captures 2
```

Legacy capture port example (previous board):

```bash
python ./capture_once.py --skip-decode --port /dev/cu.usbmodem5C372145511 --size SXGA --wb OFFICE --baud 460800 --payload-timeout 35 --retries 6 --max-bytes 1200000 --discard-captures 2
```


Sample capture command (UXGA profile):

```bash
python ./capture_once.py --skip-decode --port /dev/cu.usbmodem11201 --size UXGA --wb OFFICE --baud 460800 --payload-timeout 45 --retries 6 --max-bytes 2200000 --discard-captures 1
```

Fast repeated capture (skips `PING/SET/SETWB`; use only when camera is already configured to the desired size/WB):

```bash
python ./capture_once.py --skip-decode --fast-capture --port /dev/cu.usbmodem11201 --size UXGA --wb OFFICE --baud 460800 --payload-timeout 45 --retries 6 --max-bytes 2200000 --discard-captures 0
```

Sample capture command (OV3660 QXGA profile):

```bash
python ./capture_once.py --skip-decode --port /dev/cu.usbmodem11201 --size QXGA --wb OFFICE --baud 460800 --payload-timeout 40 --retries 6 --max-bytes 2200000 --discard-captures 2
```


## Notes

- The current firmware is optimized for request/response still capture, not continuous UVC streaming.
- OV2640 max is `UXGA (1600x1200)`. OV3660 supports higher resolutions including `QXGA (2048x1536)` when available in your component version.
- JPEG quality is tuned for clearer still images (`lower` quality number = better quality / larger files).
- Flash with `/dev/tty.usbserial-*`, then send capture commands on `/dev/cu.usbmodem*`.
