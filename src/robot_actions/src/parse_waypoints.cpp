#include "robot_actions/parse_waypoints.hpp"

#include "robot_actions/waypoint_string_utils.hpp"

#include <deque>
#include <string>

namespace robot_actions
{

ParseWaypoints::ParseWaypoints(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList ParseWaypoints::providedPorts()
{
  return {
    BT::InputPort<std::string>("raw_waypoints", "", "Serialized waypoint list."),
    BT::OutputPort<BT::SharedQueue<std::string>>("waypoint_queue", "Parsed waypoint queue."),
    BT::OutputPort<int>("waypoint_count", "Number of parsed waypoints.")
  };
}

BT::NodeStatus ParseWaypoints::tick()
{
  const auto raw = getInput<std::string>("raw_waypoints").value_or("");
  auto queue = std::make_shared<std::deque<std::string>>();

  for (const auto & token : split_waypoint_entries(raw)) {
    queue->push_back(token);
  }

  setOutput("waypoint_count", static_cast<int>(queue->size()));
  setOutput("waypoint_queue", queue);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace robot_actions
