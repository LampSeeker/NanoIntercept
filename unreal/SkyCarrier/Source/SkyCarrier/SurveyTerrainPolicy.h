#pragma once
#include "SurveyTerrain.h"

namespace formation::terrain
{
inline constexpr Net trainedNet = {
#include "../../Tests/policies/terrain/net.txt"
};
}
