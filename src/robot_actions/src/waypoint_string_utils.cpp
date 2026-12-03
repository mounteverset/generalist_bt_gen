#include "robot_actions/waypoint_string_utils.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <string>
#include <vector>

namespace robot_actions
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

std::vector<std::string> split_waypoint_entries(const std::string & raw)
{
  std::string cleaned = trim_copy(raw);
  if (cleaned.size() >= 2 && cleaned.front() == '[' && cleaned.back() == ']') {
    cleaned = cleaned.substr(1, cleaned.size() - 2);
  }

  std::vector<std::string> entries;
  std::stringstream stream(cleaned);
  std::string entry;
  while (std::getline(stream, entry, ';')) {
    entry = trim_copy(entry);
    if (!entry.empty()) {
      entries.push_back(entry);
    }
  }
  return entries;
}

}  // namespace robot_actions
