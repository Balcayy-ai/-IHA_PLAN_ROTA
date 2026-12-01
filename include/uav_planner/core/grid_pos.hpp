#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <ostream>

namespace uav_planner {

/// Immutable-friendly 2D discrete grid coordinate (x: column, y: row).
struct GridPos {
  int x{0};
  int y{0};

  constexpr bool operator==(const GridPos&) const noexcept = default;
  constexpr auto operator<=>(const GridPos&) const noexcept = default;
};

/// Collision-resistant SplitMix64 hash functor for 2D grid coordinates.
/// Packs (x, y) into a 64-bit integer before mixing, guaranteeing uniform bucket
/// distribution in std::unordered_map and std::unordered_set.
struct GridPosHash {
  [[nodiscard]] std::size_t operator()(const GridPos& pos) const noexcept {
    std::uint64_t key =
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(pos.x)) << 32U) |
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(pos.y));
    // SplitMix64 finalizer
    key += 0x9e3779b97f4a7c15ULL;
    key = (key ^ (key >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    key = (key ^ (key >> 27U)) * 0x94d049bb133111ebULL;
    key = key ^ (key >> 31U);
    return static_cast<std::size_t>(key);
  }
};

inline std::ostream& operator<<(std::ostream& os, const GridPos& pos) {
  return os << '(' << pos.x << ", " << pos.y << ')';
}

}  // namespace uav_planner
