# Project History

## 2026-04-15 17:13:49 CST

- Extended firmware resolution handling for OV3660 workflow, including `QXGA` command parsing and size command updates.
- Added firmware white-balance command support: `SETWB AUTO|SUNNY|CLOUDY|OFFICE|HOME`.
- Added host-script white-balance option `--wb` and integrated `SETWB` into protocol sync.
- Added host-script fast mode `--fast-capture` to skip `PING/SET/SETWB` for repeated captures when camera settings are unchanged.
- Tuned image quality mapping for clarity/stability; current `UXGA` JPEG quality is set to `14`.
- Improved capture robustness in firmware by retrying `esp_camera_fb_get()` before returning `ERR0 code=1`.
- Improved host robustness by retrying transient `ERR0 code=1` CAP failures locally before failing.
- Added `--timing` diagnostics in `capture_once.py` to print sync, capture, payload-read, total time, attempts, and transient error counts.
- Updated `README.md` sample commands to use `--wb OFFICE`.
- Built and flashed firmware successfully after changes, and validated captures with `UXGA` settings.
