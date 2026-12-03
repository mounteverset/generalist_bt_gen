#pragma once

#include <string>
#include <vector>

namespace robot_actions
{

/// Copy of `input` without leading and trailing whitespace.
std::string trim_copy(const std::string & input);

/// Split a serialized waypoint list "a; b; c" (optionally wrapped in one pair of
/// square brackets) into trimmed, non-empty entries.
std::vector<std::string> split_waypoint_entries(const std::string & raw);

}  // namespace robot_actions
