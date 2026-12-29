#pragma once

#include "../detail/ocsort_core.hpp"

namespace AeroKit::Tracking {
using ::guidance::core::Detection2DCore;
using ::guidance::core::TrackOutputCore;

class OCSORTCore final : private ::guidance::core::OCSORTCore {
    using Base = ::guidance::core::OCSORTCore;

public:
    using Base::OCSORTCore;
    using Base::reset;
    using Base::update;
    using Base::active_track_count;
};
} // namespace AeroKit::Tracking
