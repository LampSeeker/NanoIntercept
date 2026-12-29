# AeroKit Phase 3: Public API Encapsulation & `detail/` Removal Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove `include/aerokit/detail/` completely by moving `ocsort_core.hpp` and `inekf_core.hpp` into `src/cpp/core/` and encapsulating `AeroKit::Tracking::OCSORTCore` and `AeroKit::Estimation::TargetInEKFCore` behind Zero-Heap Static Pimpl (`alignas(...) std::byte storage_[...]`) opaque storage buffers.

**Architecture:** `include/aerokit/` becomes a pure, self-contained public SDK header tree with zero internal implementation headers. `src/cpp/core/ocsort_core.hpp` and `src/cpp/core/inekf_core.hpp` hold the full `guidance::core::*` definitions for internal consumers (`ocsort_core.cpp`, `inekf_core.cpp`, `test_guidance_core.cpp`, `flight_replay.cpp`, `firmware/xiao_esp32s3/main/main.cpp`). The public wrappers `AeroKit::Tracking::OCSORTCore` and `AeroKit::Estimation::TargetInEKFCore` store fixed-size aligned `std::byte` buffers with placement `new` / `std::launder` / explicit destructor calls in `src/cpp/core/*.cpp`, verified with compile-time `static_assert` size and alignment checks.

**Tech Stack:** C++20 (`std::byte`, `std::launder`, placement `new`, `-fno-exceptions -fno-rtti`), Eigen3, CMake (`DESKTOP`/`EMBEDDED`/`WASM`), `nanobind` Python bindings, ESP-IDF (optional check), Emscripten WASM (optional check).

## Global Constraints

- **Zero-Heap (`0 B`)**: No `std::unique_ptr`, no heap `new`/`malloc`/`free`, no dynamic allocation symbols (`nm -u` = `0`).
- **Compiler Flags**: Preserve `-fno-exceptions -fno-rtti -ffp-contract=off` (GCC/Clang) and `/GR- /EHs-c- /fp:strict` (MSVC) on core libraries.
- **No `detail/` directory**: `include/aerokit/detail/` must not exist after Phase 3.
- **Public API Compatibility**: `bindings.cpp`, `test_aerokit.cpp`, and all existing public method signatures must keep working cleanly.
- **Internal Compatibility**: `test_guidance_core.cpp`, `tools/flight_replay.cpp`, and `firmware/xiao_esp32s3/main/main.cpp` must continue compiling against `src/cpp/core/`.

## File Structure

- Delete: `include/aerokit/detail/ocsort_core.hpp`
- Delete: `include/aerokit/detail/inekf_core.hpp`
- Modify: `src/cpp/core/ocsort_core.hpp` — move full `guidance::core::OCSORTCore` definition here (switching `"../core/types.hpp"` to `<aerokit/core/types.hpp>`).
- Modify: `src/cpp/core/inekf_core.hpp` — move full `guidance::core::TargetInEKFCore` definition here (switching `"../core/types.hpp"` to `<aerokit/core/types.hpp>`).
- Modify: `include/aerokit/tracking/ocsort.hpp` — replace `../detail/ocsort_core.hpp` include and private inheritance with Zero-Heap Static Pimpl (`alignas(kStorageAlign) std::byte storage_[kStorageSize]`).
- Modify: `include/aerokit/estimation/inekf.hpp` — replace `../detail/inekf_core.hpp` include and private inheritance with Zero-Heap Static Pimpl (`alignas(kStorageAlign) std::byte storage_[kStorageSize]`).
- Modify: `src/cpp/core/ocsort_core.cpp` — define `AeroKit::Tracking::OCSORTCore` methods using placement `new`, `std::launder`, explicit destructor, and `static_assert` size/alignment guards.
- Modify: `src/cpp/core/inekf_core.cpp` — define `AeroKit::Estimation::TargetInEKFCore` methods using placement `new`, `std::launder`, explicit destructor, and `static_assert` size/alignment guards.
- Modify: `tests/test_aerokit.cpp` — strengthen compile-time checks verifying `OCSORTCore` / `TargetInEKFCore` are non-copyable, expose no internal fields, and match expected public API under `EIGEN_RUNTIME_NO_MALLOC`.

## Review Focus

1. `std::byte` placement-new lifetime and strict aliasing: always access the impl object via `std::launder(reinterpret_cast<Impl*>(storage_))` and explicitly invoke `impl->~Impl()` in the wrapper destructor.
2. Alignment across Eigen SIMD / `float32` / `float64` / `x86-64` / `Xtensa` / `WASM`: set `kStorageAlign = 16` (or `alignof(std::max_align_t)`) and enforce `static_assert(alignof(Impl) <= kStorageAlign)`.
3. Size across `float32` and `float64` builds: verify `sizeof(Impl) <= kStorageSize` with `static_assert` in both `float32` and `float64` profiles.
4. No accidental header leakage: `git grep "aerokit/detail"` returns 0 hits and `include/aerokit/detail/` does not exist.
5. `bindings.cpp` rebuilds and passes `pytest` + `unittest` + `EIGEN_RUNTIME_NO_MALLOC` with zero changes to `src/python/bindings.cpp` (or minimal if needed).

---

### Task 1: Move `detail/` headers into `src/cpp/core/` and remove `include/aerokit/detail/`

- [x] Move `include/aerokit/detail/ocsort_core.hpp` content into `src/cpp/core/ocsort_core.hpp` (`#include <aerokit/core/types.hpp>`).
- [x] Move `include/aerokit/detail/inekf_core.hpp` content into `src/cpp/core/inekf_core.hpp` (`#include <aerokit/core/types.hpp>`).
- [x] Delete `include/aerokit/detail/` directory.

### Task 2: Replace Public Wrappers with Zero-Heap Static Pimpl

- [x] Rewrite `include/aerokit/tracking/ocsort.hpp` with opaque `alignas(kStorageAlign) std::byte storage_[kStorageSize]`.
- [x] Rewrite `include/aerokit/estimation/inekf.hpp` with opaque `alignas(kStorageAlign) std::byte storage_[kStorageSize]`.
- [x] Implement `AeroKit::Tracking::OCSORTCore` methods in `src/cpp/core/ocsort_core.cpp` with `static_assert` guards and `std::launder`.
- [x] Implement `AeroKit::Estimation::TargetInEKFCore` methods in `src/cpp/core/inekf_core.cpp` with `static_assert` guards and `std::launder`.
- [x] Update `tests/test_aerokit.cpp` to verify opaque storage encapsulation (non-copyable, no internal member access, `reset`/`update`/`predict` runtime under `set_is_malloc_allowed(false)`).

### Task 3: Full Cross-Platform Verification

- [x] Verify `include/aerokit/detail/` is gone and `git grep "aerokit/detail"` returns empty.
- [x] Rebuild & verify Windows MSVC: `cmake --build build/py-win --config Release`, `ctest --test-dir build/py-win -C Release --output-on-failure`, `pip install --no-build-isolation -e .`, `pytest tests/test_python_bindings.py -v`, `python -m unittest discover -s tests -v`.
- [x] Rebuild & verify WSL GCC `EMBEDDED` (`float32` & `float64`, `Release`): `ctest` 4/4 + `nm -u` zero-heap symbol audit (`HEAP_ALLOC_SYMBOLS=0`).
- [x] Verify `tools/build_flight_replay.sh` (native + WASM if Emscripten present) and `firmware/xiao_esp32s3/build.sh` if ESP-IDF present.
