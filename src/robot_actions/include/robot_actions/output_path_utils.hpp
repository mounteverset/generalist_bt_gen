#pragma once

#include <rclcpp/rclcpp.hpp>

#include <string>
#include <vector>

namespace robot_actions
{

/// True if `path` lies inside one of `roots` after making it absolute and
/// resolving '..' and symlinks of existing components. A leading '~' in a
/// path or root expands to $HOME. `resolved` receives the resolved path.
bool is_path_within_roots(
  const std::string & path, const std::vector<std::string> & roots, std::string & resolved);

/// True if `prefix` is usable as a plain file name prefix (no '/' and no "..").
bool is_safe_filename_prefix(const std::string & prefix);

/// Create `directory` and its parents; on failure return false and set `error`.
bool create_output_directory(const std::string & directory, std::string & error);

/// Directories that payload-controlled output files may be written to; read from
/// (and declared on) the executor node as `allowed_output_roots`.
std::vector<std::string> allowed_output_roots(const rclcpp::Node::SharedPtr & node);

}  // namespace robot_actions
