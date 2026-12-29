#pragma once

#include <cstdint>
#include <cstdlib>

#if defined(__wasm__)
// Keep all fixed products (at most 9 + 9 + 9) out of Eigen's generic
// packing path, whose wasm32 overflow handler references operator new.
#define EIGEN_GEMM_TO_COEFFBASED_THRESHOLD 28
#else
// Only these fixed-size kernels use this policy. Eigen's generic GEMM otherwise
// retains a malloc fallback even when its largest packed panel is 9 x 9.
namespace guidance::core::detail {
inline std::size_t checked_panel_bytes(std::size_t bytes) noexcept {
    constexpr std::size_t capacity = 9 * 9 * sizeof(double) + 64;
    if (bytes > capacity) std::abort();
    return bytes;
}
} // namespace guidance::core::detail

#define EIGEN_STACK_ALLOCATION_LIMIT SIZE_MAX
#if defined(_MSC_VER)
#include <malloc.h>
#define EIGEN_ALLOCA(bytes) _alloca(::guidance::core::detail::checked_panel_bytes(bytes))
#else
#define EIGEN_ALLOCA(bytes) __builtin_alloca(::guidance::core::detail::checked_panel_bytes(bytes))
#endif
#endif
