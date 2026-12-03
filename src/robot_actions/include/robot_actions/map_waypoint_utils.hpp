#pragma once

#include <string>

namespace robot_actions
{

/// Parse a map-frame waypoint "x,y" or "x,y,yaw" (brackets/parentheses and
/// surrounding whitespace allowed). Every value must be a finite number; empty
/// fields, trailing characters and more than three values are rejected.
bool parse_map_waypoint(const std::string & raw, double & x, double & y, double & yaw);

}  // namespace robot_actions
