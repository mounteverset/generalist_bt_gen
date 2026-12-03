#include "robot_actions/output_path_utils.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <unistd.h>

namespace fs = std::filesystem;

class OutputPathUtils : public ::testing::Test
{
protected:
  void SetUp() override
  {
    root_ = fs::temp_directory_path() / ("output_path_utils_" + std::to_string(::getpid()));
    fs::create_directories(root_ / "allowed");
    fs::create_directories(root_ / "outside");
    roots_ = {(root_ / "allowed").string()};
  }

  void TearDown() override
  {
    fs::remove_all(root_);
  }

  fs::path root_;
  std::vector<std::string> roots_;
};

TEST_F(OutputPathUtils, AcceptsPathsInsideAllowedRoots)
{
  std::string resolved;
  EXPECT_TRUE(robot_actions::is_path_within_roots(
      (root_ / "allowed" / "log.txt").string(), roots_, resolved));
  EXPECT_TRUE(robot_actions::is_path_within_roots(
      (root_ / "allowed" / "new" / "dir").string(), roots_, resolved));
  EXPECT_TRUE(robot_actions::is_path_within_roots((root_ / "allowed").string(), roots_, resolved));
}

TEST_F(OutputPathUtils, RejectsPathsOutsideAllowedRoots)
{
  std::string resolved;
  EXPECT_FALSE(robot_actions::is_path_within_roots("/etc/passwd", roots_, resolved));
  EXPECT_FALSE(robot_actions::is_path_within_roots(
      (root_ / "allowed" / ".." / "outside" / "x.txt").string(), roots_, resolved));
  EXPECT_FALSE(robot_actions::is_path_within_roots(
      (root_ / "allowed_sibling" / "x.txt").string(), roots_, resolved));
  EXPECT_FALSE(robot_actions::is_path_within_roots("", roots_, resolved));
}

TEST_F(OutputPathUtils, RejectsSymlinkEscapingAllowedRoot)
{
  fs::create_directory_symlink(root_ / "outside", root_ / "allowed" / "link");
  std::string resolved;
  EXPECT_FALSE(robot_actions::is_path_within_roots(
      (root_ / "allowed" / "link" / "x.txt").string(), roots_, resolved));
}

TEST_F(OutputPathUtils, ExpandsHomeInRoots)
{
  const char * home = std::getenv("HOME");
  ASSERT_NE(home, nullptr);
  std::string resolved;
  EXPECT_TRUE(robot_actions::is_path_within_roots(
      std::string(home) + "/.generalist_bt/logs/t.txt", {"~/.generalist_bt"}, resolved));
  EXPECT_TRUE(robot_actions::is_path_within_roots(
      "~/.generalist_bt/t.txt", {"~/.generalist_bt"}, resolved));
}

TEST(OutputPathUtilsPrefix, RejectsPrefixesWithPathParts)
{
  EXPECT_TRUE(robot_actions::is_safe_filename_prefix("mission_photo"));
  EXPECT_FALSE(robot_actions::is_safe_filename_prefix("../photo"));
  EXPECT_FALSE(robot_actions::is_safe_filename_prefix("sub/photo"));
  EXPECT_FALSE(robot_actions::is_safe_filename_prefix(".."));
}

TEST_F(OutputPathUtils, ReportsDirectoryCreationErrorsInsteadOfThrowing)
{
  const auto file = root_ / "allowed" / "plain_file";
  std::ofstream(file) << "x";
  std::string error;
  EXPECT_FALSE(robot_actions::create_output_directory((file / "photos").string(), error));
  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(robot_actions::create_output_directory(
      (root_ / "allowed" / "photos").string(), error));
}
