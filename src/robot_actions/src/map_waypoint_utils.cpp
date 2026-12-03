#include "robot_actions/map_waypoint_utils.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace robot_actions
{

namespace
{

std::string trim_copy(const std::string & input)
{
  const auto front = std::find_if_not(
    input.begin(), input.end(), [](unsigned char c) {return std::isspace(c);});
  const auto back = std::find_if_not(
    input.rbegin(), input.rend(), [](unsigned char c) {return std::isspace(c);}).base();
  if (front >= back) {
    return {};
  }
  return std::string(front, back);
}

}  // namespace

bool parse_map_waypoint(const std::string & raw, double & x, double & y, double & yaw)
{
  std::string cleaned = raw;
  cleaned.erase(
    std::remove_if(
      cleaned.begin(), cleaned.end(),
      [](unsigned char c) {return c == '[' || c == ']' || c == '(' || c == ')';}),
    cleaned.end());
  // getline() drops the empty field after a trailing comma, so reject it here.
  const auto trimmed_input = trim_copy(cleaned);
  if (!trimmed_input.empty() && trimmed_input.back() == ',') {
    return false;
  }

  std::stringstream stream(cleaned);
  std::string token;
  std::vector<double> values;
  while (std::getline(stream, token, ',')) {
    const auto trimmed = trim_copy(token);
    if (trimmed.empty()) {
      return false;
    }
    try {
      std::size_t consumed = 0;
      const auto value = std::stod(trimmed, &consumed);
      if (consumed != trimmed.size() || !std::isfinite(value)) {
        return false;
      }
      values.push_back(value);
    } catch (const std::exception &) {
      return false;
    }
  }

  if (values.size() < 2 || values.size() > 3) {
    return false;
  }

  x = values[0];
  y = values[1];
  yaw = values.size() == 3 ? values[2] : 0.0;
  return true;
}

}  // namespace robot_actions
