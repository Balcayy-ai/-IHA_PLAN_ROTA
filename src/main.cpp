#include <iostream>

#include "uav_planner/version.hpp"

int main() {
  std::cout << "UAV Path Planner Engine v" << uav_planner::engine_version() << '\n';
  return 0;
}
