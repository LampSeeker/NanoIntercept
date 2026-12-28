# XIAO ESP32-S3 UART1 Pipeline Integration Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Wire `UART_NUM_1` (921600 bps) into `firmware/xiao_esp32s3/main/main.cpp` to stream bytes from Grove Vision AI V2 through `VisionUartParser` into `OCSORTCore → TargetInEKFCore → GuidanceController3DCore`, logging per-frame `a_cmd` and µs latency via `esp_timer_get_time()`.

**Architecture:** Keep the pipeline state (`OCSORTCore`, `TargetInEKFCore`, `GuidanceController3DCore`, `VisionUartParser`, locked track ID, last timestamp) as function-local `static` storage inside `app_main()` (after FreeRTOS FPU enable, avoiding `.init_array` coprocessor exceptions). Extract a pure `PipelineContext::process_frame()` helper that runs tracking, target lock/selection, `dt` clamping, InEKF update, and 3D guidance, timed with `esp_timer_get_time()`. Run a startup loopback test (`encode_detection_packet` → `VisionUartParser` → `process_frame`) so QEMU validates the full end-to-end chain before entering the live `UART_NUM_1` RX loop.

**Tech Stack:** C++20, ESP-IDF v5.5.7 (`esp_driver_uart`, `esp_timer`, `esp_heap_caps`, FreeRTOS), Xtensa GCC 14.4.0 (`-fno-exceptions -fno-rtti -ffp-contract=off`).

## Global Constraints

- **No dynamic heap allocation** in the vision RX/pipeline loop.
- **Stack size:** `CONFIG_ESP_MAIN_TASK_STACK_SIZE=12288` in `firmware/xiao_esp32s3/sdkconfig.defaults`.
- **UART1 parameters:** `UART_NUM_1`, `921600` bps, 8N1, no HW flow control, RX ring buffer `1024` bytes, TX buffer `0` bytes.
- **Pins:** Configurable macros `VISION_UART_TX_PIN` / `VISION_UART_RX_PIN` (default `GPIO_NUM_43` is UART0 TX on XIAO ESP32-S3, so use non-UART0 GPIOs — e.g. `GPIO_NUM_1` (TX) / `GPIO_NUM_2` (RX) or board-specific `#ifndef` defaults, documented clearly for wiring confirmation).
- **Preserve existing QEMU smoke test:** Startup must still print `sum=16`, `sample=1..5`, `XIAO self-test complete`, and `LAB READY` without crashing or dropping below positive stack margin.
- **Zero-crash timing:** Derive `dt` from `frame.timestamp_ms` delta (`(now - prev) * 0.001f`), clamped to `[0.005f, 0.2f]`; default to `0.05f` on the first frame or wrap-around.

## Review Focus

1. **First frame / timestamp wrap-around / zero delta:** `prev_timestamp_ms == 0` or `timestamp_ms <= prev_timestamp_ms` must fall back to `0.05f` (never divide by zero or pass negative `dt` to `InEKF`).
2. **Locked target loss & re-acquisition:** If `locked_track_id` disappears for a frame, clear lock or pick the highest-score active track cleanly without reading stale array slots.
3. **No detections (`frame.count == 0`):** Still calls `OCSORTCore::update({}, ...)` to age tracks cleanly and skips `InEKF::update`, returning finite zero `a_cmd` and logging elapsed µs.
4. **UART1 RX burst / fragmentation:** Reading chunks into a fixed `std::uint8_t rx_buf[128]` and feeding byte-by-byte to `VisionUartParser::feed_byte()` must handle both 1-byte and multi-frame bursts without overflowing stack.
5. **QEMU verification without physical Grove board:** Loopback smoke test exercises `encode_detection_packet` → `VisionUartParser` → `OCSORTCore` → `TargetInEKFCore` → `GuidanceController3DCore` and prints measured `elapsed_us` and `stack_margin_B > 0`.

## File Structure

| Path | Responsibility |
| :--- | :--- |
| `firmware/xiao_esp32s3/sdkconfig.defaults` | Raise `CONFIG_ESP_MAIN_TASK_STACK_SIZE` from `8192` to `12288`. |
| `firmware/xiao_esp32s3/main/CMakeLists.txt` | Add `esp_timer` to `PRIV_REQUIRES` (if not already transitively linked). |
| `firmware/xiao_esp32s3/main/main.cpp` | Add `init_vision_uart()`, `PipelineRuntime` (`process_frame()` with `esp_timer_get_time()`), startup loopback smoke test, and live `UART_NUM_1` RX polling loop (coexisting with `UART_NUM_0` `LAB READY`). |

---

### Task 1: Stack Budget & `esp_timer` Wiring

**Files:**
- Modify: `firmware/xiao_esp32s3/sdkconfig.defaults`
- Modify: `firmware/xiao_esp32s3/main/CMakeLists.txt`

- [ ] **Step 1: Update `sdkconfig.defaults`**
  Change `CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192` → `CONFIG_ESP_MAIN_TASK_STACK_SIZE=12288`.
- [ ] **Step 2: Ensure `esp_timer` is in `PRIV_REQUIRES` in `firmware/xiao_esp32s3/main/CMakeLists.txt`**

---

### Task 2: `UART_NUM_1` Driver + End-to-End Pipeline Loop & Smoke Test

**Files:**
- Modify: `firmware/xiao_esp32s3/main/main.cpp`

**Interfaces:**
- Consumes: `VisionUartParser`, `ParsedDetectionFrame`, `encode_detection_packet`, `OCSORTCore`, `TargetInEKFCore`, `GuidanceController3DCore`
- Produces:
  - `init_vision_uart()` configuring `UART_NUM_1` at `921600` bps (`rx_buf = 1024`)
  - `PipelineRuntime::process_frame(const ParsedDetectionFrame& frame)` returning `elapsed_us` (`int64_t`) and logging `frame_id`, `tracks`, `lock_id`, `a_cmd`, `dt`, `elapsed_us`
  - Startup loopback check feeding an encoded 1-detection packet through `VisionUartParser` → `process_frame()`
  - Live `UART_NUM_1` polling integrated alongside `UART_NUM_0` `board_link()` (non-blocking `uart_read_bytes(..., 0)` poll on both UARTs so neither starves the other, or `pdMS_TO_TICKS(5)` yield)

- [ ] **Step 1: Implement `init_vision_uart()`, `PipelineRuntime`, startup loopback smoke test, and live poll loop in `main.cpp`**
  Keep `OCSORTCore`, `TargetInEKFCore`, `GuidanceController3DCore`, `VisionUartParser`, and `ParsedDetectionFrame` as function-local `static` inside `app_main()` (not global constructors, not task stack).
- [ ] **Step 2: Build and run `bash firmware/xiao_esp32s3/build.sh --test`**
  Expected:
  - Clean build with zero errors.
  - `qemu.log` shows `guidance_core` loopback output with `status=0`, valid `pos`/`a_cmd`, and `elapsed_us`.
  - `stack_margin_B` increases cleanly above previous `1,220 B` baseline (now with 12 KB stack).
  - `ESP32-S3 QEMU smoke test passed`.
- [ ] **Step 3: Review diff and report exact memory + latency numbers**
