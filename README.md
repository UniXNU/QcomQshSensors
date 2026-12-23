# QcomQshSensors

Pure-kernel Qualcomm SM8550 ADSP/SSC QSH sensor stack over `Sm8550Platform` IPC (`QcomGlink`, `QcomQrtr`, `SmmuBypass`, `QcomAlsHidCore`) with 16 KiB page-safe FastRPC/DMA mapping.
Publishes pure-kernel HID services for Accel, Gyro, Mag, Orientation (`ashd`), ALS (`0xff00/0x04`), Raise-to-Wake, and Proximity (`0xff00/0x08` + `0x0c/0x0109` with `Built-In=true`, `Placement=1`, `NeedsHostState=false` plus `qcom_qsh_proximity_state()`).
Includes `scripts/make-sensor-pack.py` for generating `SSCPACK1` sensor registry packs.
Run host unit tests with `clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined`.
