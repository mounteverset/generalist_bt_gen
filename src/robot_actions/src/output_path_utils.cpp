#include "robot_actions/output_path_utils.hpp"

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

namespace robot_actions
{

namespace
{

namespace fs = std::filesystem;

bool resolve_path(const std::string & raw, fs::path & resolved)
{
  if (raw.empty()) {
    return false;
  }
  fs::path path(raw);
  if (raw.front() == '~') {
    const char * home = std::getenv("HOME");
    if (!home) {
      return false;
    }
    path = fs::path(home) / raw.substr(raw.size() > 1 && raw[1] == '/' ? 2 : 1);
  }
  std::error_code error;
  resolved = fs::weakly_canonical(fs::absolute(path, error), error);
  return !error;
}

}  // namespace

bool is_path_within_roots(
  const std::string & path, const std::vector<std::string> & roots, std::string & resolved)
{
  fs::path target;
  if (!resolve_path(path, target)) {
    return false;
  }
  resolved = target.string();
  for (const auto & root_entry : roots) {
    fs::path root;
    if (!resolve_path(root_entry, root)) {
      continue;
    }
    // Compare whole components so "/tmpfoo" is not inside "/tmp".
    auto root_it = root.begin();
    auto target_it = target.begin();
    while (root_it != root.end() && target_it != target.end() && *root_it == *target_it) {
      ++root_it;
      ++target_it;
    }
    if (root_it == root.end() || (std::next(root_it) == root.end() && root_it->empty())) {
      return true;
    }
  }
  return false;
}

bool is_safe_filename_prefix(const std::string & prefix)
{
  return prefix.find('/') == std::string::npos && prefix.find("..") == std::string::npos;
}

bool create_output_directory(const std::string & directory, std::string & error)
{
  std::error_code code;
  fs::create_directories(directory, code);
  if (code) {
    error = code.message();
    return false;
  }
  return true;
}

std::vector<std::string> allowed_output_roots(const rclcpp::Node::SharedPtr & node)
{
  const std::vector<std::string> defaults{"/tmp", "~/.generalist_bt"};
  if (!node) {
    return defaults;
  }
  if (node->has_parameter("allowed_output_roots")) {
    return node->get_parameter("allowed_output_roots").as_string_array();
  }
  return node->declare_parameter<std::vector<std::string>>("allowed_output_roots", defaults);
}

}  // namespace robot_actions
