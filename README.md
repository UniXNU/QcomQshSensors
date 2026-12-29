# QcomQshSensors

Pure-kernel Qualcomm SM8550 ADSP/SSC QSH sensor stack over `Sm8550Platform` IPC (`QcomGlink`, `QcomQrtr`, `SmmuBypass`) with 16 KiB page-safe FastRPC/DMA mapping and self-contained CoreBrightness-aligned ALS HID core (`QcomQshAlsHidCore.h`).
Publishes pure-kernel HID services for Accel, Gyro, Mag, Orientation (`ashd`), ALS (`0xff00/0x04`), Raise-to-Wake, and Proximity (`0xff00/0x08` + `0x0c/0x0109` with `Built-In=true`, `Placement=1`, `NeedsHostState=false` plus `qcom_qsh_proximity_state()`), and exports a lock-free 512-entry 19.2 MHz QTimer gyroscope ring (`qcom_qsh_gyro_camera_demand`, `qcom_qsh_gyro_read_window`, `qcom_qsh_gyro_set_camera_sink`, `qcom_qsh_gyro_latest`, `qcom_qsh_gyro_sequence`) supporting 400 Hz (`2500 us`) camera OIS+EIS demand without disturbing normal 100 Hz iOS HID cadence.
`qcom_qsh_gyro_status_text` gives one line with the gyro stream's, its requests' and the camera window reads' counters. An empty window read counts as `before` (the window is older than the ring), `after` (newer than the last sample) or `between`. The `hid samples` log line counts what went to iOS over HID; samples for the camera alone are in `pushed`.
Includes `scripts/make-sensor-pack.py` for generating `SSCPACK1` sensor registry packs.
Run host unit tests with `clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined`.
