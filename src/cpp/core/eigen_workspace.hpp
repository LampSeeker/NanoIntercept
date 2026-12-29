#pragma once

// Eigen selects coefficient-wise products below rows + columns + depth.
// Keep every fixed product through 9x9 in its fixed-size destination, with
// the same evaluation order and no generic GEMM packing or heap fallback.
#define EIGEN_GEMM_TO_COEFFBASED_THRESHOLD 28
