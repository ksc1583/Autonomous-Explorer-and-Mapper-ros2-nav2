#include <memory>
#include <vector>
#include <set>
#include <cmath>
#include <limits>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

class ExplorerNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  ExplorerNode()
  : Node("explorer")
  {
    RCLCPP_INFO(this->get_logger(), "Explorer Node Started");

    // Subscriber to the map topic
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", 10, std::bind(&ExplorerNode::map_callback, this, _1));

    // Action client for navigation
    nav_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(
      this, "navigate_to_pose");

    // Timer for periodic exploration
    timer_ = this->create_wall_timer(
      std::chrono::seconds(5), std::bind(&ExplorerNode::explore, this));
  }

private:
  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    map_data_ = msg;
    RCLCPP_INFO(this->get_logger(), "Map received");
  }

  void navigate_to(double x, double y)
  {
    if (!nav_to_pose_client_->wait_for_action_server(std::chrono::seconds(1))) {
      RCLCPP_WARN(this->get_logger(), "Action server not available after waiting");
      return;
    }

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = x;
    goal_msg.pose.pose.position.y = y;
    goal_msg.pose.pose.orientation.w = 1.0;

    RCLCPP_INFO(this->get_logger(), "Navigating to goal: x=%.2f, y=%.2f", x, y);

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
      std::bind(&ExplorerNode::goal_response_callback, this, _1);
    send_goal_options.result_callback =
      std::bind(&ExplorerNode::result_callback, this, _1);

    nav_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void goal_response_callback(const GoalHandleNav::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_WARN(this->get_logger(), "Goal was rejected by server");
    } else {
      RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
    }
  }

  void result_callback(const GoalHandleNav::WrappedResult & result)
  {
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Navigation completed successfully");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "Navigation was aborted");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(this->get_logger(), "Navigation was canceled");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Navigation failed with unknown code");
        break;
    }
  }

  std::vector<std::pair<int, int>> find_frontiers(const nav_msgs::msg::OccupancyGrid & map)
  {
    std::vector<std::pair<int, int>> frontiers;
    int height = map.info.height;
    int width = map.info.width;
    const auto & data = map.data;

    // lambda to check if a cell is free (0)
    auto is_free = [&](int idx) {
      return idx >= 0 && idx < static_cast<int>(data.size()) && data[idx] == 0;
    };

    // lambda to check if a cell is unknown (-1)
    auto is_unknown = [&](int idx) {
      return idx >= 0 && idx < static_cast<int>(data.size()) && data[idx] == -1;
    };

    for (int y = 1; y < height - 1; ++y) {
      for (int x = 1; x < width - 1; ++x) {
        int idx = y * width + x;
        if (is_free(idx)) {
          bool has_unknown_neighbor = false;
          // specific 8-neighbor checks can be optimized, but strictly following python logic:
          // python: map_array[r-1:r+2, c-1:c+2].flatten(), then check -1
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0) continue;
              int neighbor_idx = (y + dy) * width + (x + dx);
              if (is_unknown(neighbor_idx)) {
                has_unknown_neighbor = true;
                break;
              }
            }
            if (has_unknown_neighbor) break;
          }

          if (has_unknown_neighbor) {
            frontiers.push_back({y, x});
          }
        }
      }
    }

    RCLCPP_INFO(this->get_logger(), "Found %zu frontiers", frontiers.size());
    return frontiers;
  }

  std::pair<int, int> choose_frontier(const std::vector<std::pair<int, int>> & frontiers)
  {
    std::pair<int, int> chosen_frontier = {-1, -1};
    double min_distance = std::numeric_limits<double>::max();

    // Robot position is simple (0,0) as in the python example
    // In a real scenario, we should get this from tf
    double robot_x = 0.0; 
    double robot_y = 0.0;

    for (const auto & frontier : frontiers) {
      // Create a unique key for the set (cant use pair directly)
      // For simplicity in C++, we will linearize index or just use vector comparison
      // The python code used a set of tuples.
      // Here we will do a simple containment check using find, which is O(N)
      // For better performance with large visited sets, a std::set handling logic is needed.
      // But adhering to the simple logic of the python script:
      
      bool already_visited = false;
      for (const auto & visited : visited_frontiers_) {
        if (visited == frontier) {
          already_visited = true;
          break;
        }
      }
      if (already_visited) continue;

      double dist = std::hypot(robot_x - frontier.second, robot_y - frontier.first);
      if (dist < min_distance) {
        min_distance = dist;
        chosen_frontier = frontier;
      }
    }

    if (chosen_frontier.first != -1) {
      visited_frontiers_.push_back(chosen_frontier);
      RCLCPP_INFO(this->get_logger(), "Chosen frontier: (%d, %d)", chosen_frontier.first, chosen_frontier.second);
    } else {
      RCLCPP_WARN(this->get_logger(), "No valid frontier found or all visited");
    }

    return chosen_frontier;
  }

  void explore()
  {
    if (!map_data_) {
      RCLCPP_WARN(this->get_logger(), "No map data available");
      return;
    }

    auto frontiers = find_frontiers(*map_data_);
    if (frontiers.empty()) {
      RCLCPP_INFO(this->get_logger(), "No frontiers found. Exploration complete!");
      return;
    }

    auto chosen_frontier = choose_frontier(frontiers);
    if (chosen_frontier.first == -1) {
      RCLCPP_WARN(this->get_logger(), "No frontiers to explore");
      return;
    }

    // Convert to world coordinates
    double goal_x = chosen_frontier.second * map_data_->info.resolution + map_data_->info.origin.position.x;
    double goal_y = chosen_frontier.first * map_data_->info.resolution + map_data_->info.origin.position.y;

    navigate_to(goal_x, goal_y);
  }

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  nav_msgs::msg::OccupancyGrid::SharedPtr map_data_;
  std::vector<std::pair<int, int>> visited_frontiers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExplorerNode>());
  rclcpp::shutdown();
  return 0;
}
