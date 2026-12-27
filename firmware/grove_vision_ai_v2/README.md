# Grove Vision AI V2 — UART Binary TX Bridge

This folder provides a SDK-agnostic header (`vision_tx_bridge.hpp`) that sends object-detection results from Grove Vision AI V2 (Himax WE2) to XIAO ESP32-S3 over UART using the shared wire protocol in `src/cpp/core/vision_uart_protocol.hpp`.

## Hardware Wiring (921600 bps, 8N1)

| Grove Vision AI V2 | XIAO ESP32-S3 | Note |
| :--- | :--- | :--- |
| UART TX | **D1 (`GPIO_NUM_2`, RX)** | Default `VISION_UART_RX_PIN` |
| UART RX | **D0 (`GPIO_NUM_1`, TX)** | Default `VISION_UART_TX_PIN` |
| GND | **GND** | Common reference |

(Matches `firmware/xiao_esp32s3/main/main.cpp` defaults; override `VISION_UART_TX_PIN` / `VISION_UART_RX_PIN` if wired to different pins.)

## Include Paths

Add both directories to your Himax WE2 / SSCMA SDK build:

- `src/cpp/core` (for `vision_uart_protocol.hpp` — pure C/C++, no Eigen/OpenCV/heap)
- `firmware/grove_vision_ai_v2` (for `vision_tx_bridge.hpp`)

## Minimal SSCMA / Himax WE2 Callback Example

```cpp
#include "vision_tx_bridge.hpp"

static int we2_uart_write(const std::uint8_t* data, std::size_t len, void* user_ctx) {
    // Replace with your SDK UART TX call:
    //   Himax WE2: return hx_drv_uart_write(dev_uart, data, len);
    //   SSCMA:     return static_cast<el_serial*>(user_ctx)->send_bytes(data, len);
    (void)user_ctx;
    (void)data;
    return static_cast<int>(len);
}

static grove_vision::VisionTxBridge g_tx(0.35f);

void on_inference_done(std::uint32_t now_ms, const grove_vision::RawVisionBox* boxes, std::size_t count) {
    (void)g_tx.send_frame(now_ms, boxes, count, we2_uart_write, nullptr);
}
```

Empty frames (`count == 0` or all boxes below `conf_thres`) still transmit a valid 13-byte packet so XIAO ESP32-S3 ages stale tracks cleanly.

## PC Unit Test

```bash
g++ -std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off \
  -I/usr/include/eigen3 -Isrc/cpp/core -Ifirmware/grove_vision_ai_v2 \
  tests/test_vision_tx_bridge.cpp src/cpp/core/vision_uart_parser.cpp \
  -o /tmp/test_vision_tx_bridge && /tmp/test_vision_tx_bridge
```
