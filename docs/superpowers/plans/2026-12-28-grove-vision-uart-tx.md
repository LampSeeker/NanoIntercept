# Grove Vision AI V2 UART TX Integration Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a minimal, SDK-agnostic UART TX bridge (`firmware/grove_vision_ai_v2/vision_tx_bridge.hpp`) that encodes Grove Vision AI V2 inference boxes via `src/cpp/core/vision_uart_protocol.hpp` at 921600 bps and proves end-to-end compatibility with `VisionUartParser` on PC before attaching the Himax WE2 / SSCMA SDK.

**Architecture:** Repository scan confirmed `firmware/` currently has only `firmware/xiao_esp32s3/` (no Himax WE2 / SSCMA SDK present), and `src/cpp/module1_yolo26.hpp` is PC-only (`Eigen::MatrixXd`, `cv::Mat`, `std::vector`, ONNX Runtime). Because `src/cpp/core/vision_uart_protocol.hpp` has zero Eigen/OpenCV/heap dependencies, we reuse it directly through a single pure-header bridge taking a `UartWriteFn` callback (`int (*)(const uint8_t*, size_t)`). All filtering/encoding/top-K clamping is unit-tested on PC against `VisionUartParser`.

**Tech Stack:** C++20 (bridge compatible with C++17+ on ARM Cortex-M55 / Himax WE2), `src/cpp/core/vision_uart_protocol.hpp`, PC host `g++` (WSL).

## Global Constraints

- **Reuse existing wire protocol verbatim:** include `src/cpp/core/vision_uart_protocol.hpp` (magic `0xAA 0x55`, `DetectionWire` 22 B, CRC16-CCITT, max `kVisionMaxDetections = 16`, max `365 B`).
- **No dynamic heap allocation, no exceptions, no RTTI, no Eigen/OpenCV.**
- **Hardware wiring:** Grove Vision AI V2 UART TX → XIAO ESP32-S3 **D1 (`GPIO_NUM_2`, RX)**, Grove RX ← XIAO **D0 (`GPIO_NUM_1`, TX)**, **GND ↔ GND**, `921600` bps 8N1.
- **No unrequested SDK vendoring:** do not clone or vendor the full Himax WE2 / SSCMA SDK into this repo; keep the SDK hook documented as a thin callback adapter.

## Review Focus

1. **More than 16 raw detections:** When the vision model outputs `N > 16` boxes, keep the top 16 by `score` (no out-of-bounds writes, no silent drop of high-confidence target).
2. **Score threshold filtering:** Boxes with `score < conf_thres` are dropped before encoding; if all are dropped, still emit a valid 13-byte empty frame (`num_detections = 0`) so ESP32-S3 ages stale tracks cleanly.
3. **Null callback or partial UART write:** Passing `write_fn == nullptr` returns `0` cleanly; returning fewer bytes than `pkt_len` propagates the failure count cleanly without crashing.
4. **End-to-end TX → RX compatibility:** Encoded bytes from `VisionTxBridge::send_frame()` fed byte-by-byte into `VisionUartParser` reproduce exact `frame_id`, `timestamp_ms`, `cx/cy/w/h/score/class_id`.

## File Structure

| Path | Responsibility |
| :--- | :--- |
| `firmware/grove_vision_ai_v2/vision_tx_bridge.hpp` | `RawVisionBox` POD struct, `UartWriteFn` callback typedef, and `VisionTxBridge` (`conf_thres`, `send_frame(timestamp_ms, boxes, count, write_fn)` using `encode_detection_packet()`). |
| `firmware/grove_vision_ai_v2/README.md` | Wiring table (`D0=GPIO1`, `D1=GPIO2`, `921600` bps), SSCMA / Himax WE2 integration snippet (`send_bytes` / `hx_drv_uart_write`), and build note. |
| `tests/test_vision_tx_bridge.cpp` | PC unit tests verifying score filtering, top-16 clamping, 0-box heartbeat frame, null callback, and full roundtrip into `VisionUartParser`. |

---

### Task 1: `VisionTxBridge` Header & PC End-to-End Tests

**Files:**
- Create: `firmware/grove_vision_ai_v2/vision_tx_bridge.hpp`
- Test: `tests/test_vision_tx_bridge.cpp`

**Interfaces:**
- Consumes: `guidance::core::DetectionWire`, `kVisionMaxDetections`, `kVisionMaxPacketBytes`, `encode_detection_packet()`
- Produces:
  - `struct RawVisionBox { float cx, cy, w, h, score; std::uint16_t class_id; };`
  - `using UartWriteFn = int (*)(const std::uint8_t* data, std::size_t len, void* user_ctx);`
  - `class VisionTxBridge` with `explicit VisionTxBridge(float conf_thres = 0.35f) noexcept`, `std::size_t send_frame(std::uint32_t timestamp_ms, const RawVisionBox* boxes, std::size_t count, UartWriteFn write_fn, void* user_ctx = nullptr) noexcept`, `std::uint32_t frame_id() const noexcept`, `void reset() noexcept`

- [ ] **Step 1: Write failing unit tests in `tests/test_vision_tx_bridge.cpp`**
  - `test_tx_to_rx_roundtrip`: 2 valid boxes + 1 below `conf_thres` → emits 2 boxes, exact match after `VisionUartParser::feed_byte()`.
  - `test_tx_top16_clamp`: 20 boxes with ascending scores → encodes highest 16 boxes, lowest 4 dropped.
  - `test_tx_empty_heartbeat_frame`: 0 valid boxes → encodes 13-byte valid frame with `num_detections == 0`.
  - `test_tx_null_callback_safe`: `write_fn == nullptr` returns `0` without crashing.
- [ ] **Step 2: Run test to verify failure**
  Expected: FAIL (missing `vision_tx_bridge.hpp`).
- [ ] **Step 3: Implement `firmware/grove_vision_ai_v2/vision_tx_bridge.hpp`**
  No heap allocation; keep a fixed stack buffer `DetectionWire out[kVisionMaxDetections]` and `uint8_t tx_buf[kVisionMaxPacketBytes]`. Sort/insert top-16 by score on the fly (simple insertion sort — max 16 elements, zero allocations).
- [ ] **Step 4: Build and run `tests/test_vision_tx_bridge.cpp`**
  Compile with `g++ -std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off`.
  Expected: `PASS vision_tx_bridge all` with 0 warnings.

---

### Task 2: Grove Vision AI V2 Wiring & SSCMA / Himax WE2 Integration Guide

**Files:**
- Create: `firmware/grove_vision_ai_v2/README.md`

- [ ] **Step 1: Document exact wiring (`TX → XIAO D1/GPIO2`, `RX ← XIAO D0/GPIO1`, `GND ↔ GND`, `921600` bps), include paths (`src/cpp/core/vision_uart_protocol.hpp` + `vision_tx_bridge.hpp`), and a minimal C++ callback example for SSCMA / Himax WE2.**
- [ ] **Step 2: Re-verify `tests/test_vision_tx_bridge.cpp` and `tests/test_vision_uart_parser.cpp` pass.**
