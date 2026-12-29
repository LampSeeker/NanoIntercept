#pragma once

#include "../detail/inekf_core.hpp"

namespace AeroKit::Estimation {

class TargetInEKFCore final : private ::guidance::core::TargetInEKFCore {
    using Base = ::guidance::core::TargetInEKFCore;

public:
    using Base::TargetInEKFCore;
    using Base::reset;
    using Base::predict;
    using Base::update;
    using Base::pixel_to_world_bearing_and_depth;
};
} // namespace AeroKit::Estimation
