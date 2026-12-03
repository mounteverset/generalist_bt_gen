#include "robot_actions/map_waypoint_utils.hpp"

#include <gtest/gtest.h>

#include <string>

TEST(MapWaypointUtils, ParsesValidWaypoints)
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 9.0;

  ASSERT_TRUE(robot_actions::parse_map_waypoint("1.0,2.0", x, y, yaw));
  EXPECT_DOUBLE_EQ(x, 1.0);
  EXPECT_DOUBLE_EQ(y, 2.0);
  EXPECT_DOUBLE_EQ(yaw, 0.0);

  for (const std::string raw : {"1,2,0.5", "[1,2,0.5]", " 1 , 2 , 0.5 "}) {
    ASSERT_TRUE(robot_actions::parse_map_waypoint(raw, x, y, yaw)) << raw;
    EXPECT_DOUBLE_EQ(x, 1.0) << raw;
    EXPECT_DOUBLE_EQ(y, 2.0) << raw;
    EXPECT_DOUBLE_EQ(yaw, 0.5) << raw;
  }
}

TEST(MapWaypointUtils, RejectsMissingOrMalformedWaypoints)
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;

  for (const std::string raw : {"", "   ", "1", "1,,2", "1,2,3,4", "a,b", "1,2x", "nan,1",
      "1,inf", "1,2,"})
  {
    EXPECT_FALSE(robot_actions::parse_map_waypoint(raw, x, y, yaw)) << "'" << raw << "'";
  }
}
