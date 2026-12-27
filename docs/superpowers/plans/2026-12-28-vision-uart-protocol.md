# Vision UART Binary Protocol & Parser Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a packed binary UART wire protocol (`vision_uart_protocol.hpp`) and zero-allocation byte-stream parser (`VisionUartParser`) under `src/cpp/core/` so Grove Vision AI V2 (Himax WE2) and XIAO ESP32-S3 exchange detection frames reliably.

**Architecture:** Define a pure-C-compatible `#pragma pack(push, 1)` variable-payload frame (`Magic(2) + Header(9) + N * DetectionWire(22) + CRC16(2)`) so empty frames take only 13 bytes over UART while full frames cap cleanly at `kMaxDetections` (16). Implement CRC16-CCITT (`0x1021`, init `0xFFFF`) and a byte-at-a-time state machine (`VisionUartParser`) that resynchronizes immediately on noise, bad length, or bad CRC without heap allocation, exceptions, or Eigen dependency in the wire header.

**Tech Stack:** C++20 (wire header also plain C/C++11-friendly), ESP-IDF v5.5.7 (Xtensa GCC 14.4.0, `-fno-exceptions -fno-rtti`), PC host `g++` (WSL).

## Global Constraints

- **No dynamic heap allocation** (`new`, `malloc`, `std::vector`, `std::string`) and **no exceptions/RTTI**.
- **Shared wire format:** `#pragma pack(push, 1)` little-endian (native on Himax WE2 Cortex-M55, XIAO ESP32-S3 Xtensa LX7, and x86-64 PC).
- **Packet size cap:** `num_detections <= kMaxDetections` (`16`); larger values are rejected immediately in the header state before reading payload bytes.
- **No Eigen dependency in `vision_uart_protocol.hpp`:** keep it includable directly from Himax WE2 C/C++ firmware.
- **CRC scope:** CRC16-CCITT computed over `Header` + `num_detections * sizeof(DetectionWire)` bytes (everything after the 2-byte magic header and before the 2-byte CRC).

## Wire Layout

```text
Offset  Size  Field           Type        Notes
------  ----  -----           ----        -----
0       1     magic0          uint8_t     0xAA
1       1     magic1          uint8_t     0x55
2       4     frame_id        uint32_t    Little-endian monotonic frame counter
6       4     timestamp_ms    uint32_t    Vision board timestamp in ms
10      1     num_detections  uint8_t     0..kMaxDetections (16)
11      22*N  detections[N]   struct      { float x, y, w, h, score; uint16_t class_id; }
11+22*N 2     crc16           uint16_t    CRC16-CCITT over bytes [2 .. 11+22*N)
```

Total size: `13` bytes (`N = 0`) up to `365` bytes (`N = 16`).

## Review Focus

1. **False magic inside noise or payload:** Receiving `0xAA 0xAA 0x55 ...` must stay in `Sync1` on the second `0xAA` and lock onto the real `0xAA 0x55` header instead of skipping it.
2. **Invalid `num_detections > kMaxDetections`:** Header validation rejects immediately and resets to `Sync0` without reading garbage payload bytes or overflowing the internal buffer.
3. **Zero-detection frame (`num_detections == 0`):** Skips the payload state directly to `Crc0`/`Crc1` and emits a valid frame with `count = 0`.
4. **Truncated stream / mid-frame corruption:** Fragmented 1-byte delivery across calls preserves state; a corrupted byte causes CRC mismatch, increments `crc_errors`, and does not emit a frame.
5. **Back-to-back frames & encoder roundtrip:** Two concatenated valid frames parsed byte-by-byte emit both frames in order with exact `frame_id`, `timestamp_ms`, `class_id`, and `float` fields; encoder rejects `count > kMaxDetections` or undersized output buffer.

## File Structure

| Path | Responsibility |
| :--- | :--- |
| `src/cpp/core/vision_uart_protocol.hpp` | Pure packed wire structs (`DetectionWire`, `DetectionPacketHeader`), constants (`kVisionMagic0 = 0xAA`, `kVisionMagic1 = 0x55`, `kVisionMaxDetections = 16`, `kVisionMaxPacketBytes = 365`), `crc16_ccitt()`, and `encode_detection_packet()`. |
| `src/cpp/core/vision_uart_parser.hpp` / `.cpp` | `ParsedDetectionFrame` (`Detection2DCore` array) and zero-allocation `VisionUartParser` state machine (`feed_byte`, `feed_bytes`, `reset`, `crc_errors`, `length_errors`). |
| `src/cpp/core/CMakeLists.txt` | Add `vision_uart_parser.cpp` to `guidance_core`. |
| `firmware/xiao_esp32s3/main/CMakeLists.txt` | Add `core/vision_uart_parser.cpp` to `SRCS` (verify compile/link; `build.sh` already copies `src/cpp/core/*.{hpp,cpp}`). |
| `tests/test_vision_uart_parser.cpp` | Comprehensive PC unit tests for encoder/decoder and all 5 Review Focus edge cases. |

---

### Task 1: Wire Protocol & `VisionUartParser`

**Files:**
- Create: `src/cpp/core/vision_uart_protocol.hpp`
- Create: `src/cpp/core/vision_uart_parser.hpp`
- Create: `src/cpp/core/vision_uart_parser.cpp`
- Modify: `src/cpp/core/CMakeLists.txt`
- Test: `tests/test_vision_uart_parser.cpp`

**Interfaces:**
- Produces:
  - `guidance::core::kVisionMagic0 = 0xAA`, `kVisionMagic1 = 0x55`, `kVisionMaxDetections = 16`, `kVisionMaxPacketBytes = 365`
  - `struct DetectionWire { float x, y, w, h, score; std::uint16_t class_id; };` (`static_assert(sizeof == 22)`)
  - `struct DetectionPacketHeader { std::uint32_t frame_id; std::uint32_t timestamp_ms; std::uint8_t num_detections; };` (`static_assert(sizeof == 9)`)
  - `std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t len, std::uint16_t init = 0xFFFF) noexcept`
  - `std::size_t encode_detection_packet(std::uint32_t frame_id, std::uint32_t timestamp_ms, const DetectionWire* dets, std::size_t count, std::uint8_t* out_buf, std::size_t out_cap) noexcept` (returns `0` on invalid args/capacity)
  - `struct ParsedDetectionFrame { std::uint32_t frame_id; std::uint32_t timestamp_ms; std::size_t count; std::array<Detection2DCore, kMaxDetections> detections; };`
  - `class VisionUartParser` with `reset() noexcept`, `bool feed_byte(std::uint8_t byte, ParsedDetectionFrame& out) noexcept`, `std::size_t feed_bytes(const std::uint8_t* data, std::size_t len, ParsedDetectionFrame& out) noexcept` (Wait: returns `bool` or count — better: `feed_byte` returns `true` when `out` receives a complete valid frame), `std::uint32_t crc_errors() const noexcept`, `std::uint32_t length_errors() const noexcept`.

- [ ] **Step 1: Write failing unit tests in `tests/test_vision_uart_parser.cpp`**
  Cover:
  - `test_valid_packet_roundtrip` (2 detections, exact fields)
  - `test_zero_detection_packet` (`num_detections == 0`, encoded size == `13`)
  - `test_fragmented_byte_by_byte_stream` (1 byte at a time across chunks, emits only on final CRC byte)
  - `test_noise_and_repeated_magic_resync` (`0x12 0xAA 0xAA 0x55 ...` recovers cleanly)
  - `test_crc_mismatch_rejected` (flip 1 payload bit, increments `crc_errors()`, recovers on next valid packet)
  - `test_invalid_num_detections_rejected` (`num_detections = 17` increments `length_errors()`, recovers on next valid packet)
  - `test_back_to_back_packets` (two concatenated valid frames yield both in order)
  - `test_encoder_bounds_check` (`count > kVisionMaxDetections` and undersized buffer return `0`)
- [ ] **Step 2: Run test to verify it fails**
  Compile with `g++ -std=c++20 -fno-exceptions -fno-rtti` and verify missing header error.
- [ ] **Step 3: Implement `vision_uart_protocol.hpp`, `vision_uart_parser.hpp`, `vision_uart_parser.cpp`, and update `src/cpp/core/CMakeLists.txt`**
  Use `std::memcpy` when unpacking multi-byte header/detection fields from the raw byte buffer (strict-aliasing safe on Xtensa & ARM Cortex-M55).
- [ ] **Step 4: Build and run `tests/test_vision_uart_parser.cpp`**
  Expected: `PASS vision_uart_parser all`.
- [ ] **Step 5: Verify `tests/test_guidance_core.cpp` still passes**
  Expected: `PASS guidance_core all (float)`.

---

### Task 2: ESP32-S3 Firmware Compile Verification

**Files:**
- Modify: `firmware/xiao_esp32s3/main/CMakeLists.txt`

**Interfaces:**
- Consumes: `src/cpp/core/vision_uart_protocol.hpp`, `src/cpp/core/vision_uart_parser.hpp/.cpp`
- Produces: Clean ESP-IDF build including `core/vision_uart_parser.cpp` with QEMU smoke test still passing.

- [ ] **Step 1: Add `"core/vision_uart_parser.cpp"` to `firmware/xiao_esp32s3/main/CMakeLists.txt`**
- [ ] **Step 2: Run `bash firmware/xiao_esp32s3/build.sh --test`**
  Expected: build succeeds cleanly and `ESP32-S3 QEMU smoke test passed` (confirming zero impact on SRAM/stack budget).
