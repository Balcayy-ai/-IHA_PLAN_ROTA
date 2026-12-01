#pragma once

#include <string_view>

namespace uav_planner {

inline constexpr int kVersionMajor = 1;
inline constexpr int kVersionMinor = 0;
inline constexpr int kVersionPatch = 0;

[[nodiscard]] std::string_view engine_version() noexcept;

}  // namespace uav_planner
