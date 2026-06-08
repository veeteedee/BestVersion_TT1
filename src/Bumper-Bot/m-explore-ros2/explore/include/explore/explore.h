/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *********************************************************************/

#ifndef NAV_EXPLORE_H_
#define NAV_EXPLORE_H_

#include <explore/costmap_client.h>
#include <explore/frontier_search.h>

#include <explore_lite_msgs/msg/explore_status.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

using namespace std::placeholders;

#ifdef ELOQUENT
#define ACTION_NAME "NavigateToPose"
#elif DASHING
#define ACTION_NAME "NavigateToPose"
#else
#define ACTION_NAME "navigate_to_pose"
#endif

namespace explore
{

class Explore : public rclcpp::Node
{
public:
  Explore();
  ~Explore();

  void start();
  void stop(bool finished_exploring = false);
  void resume();

  using NavigationGoalHandle =
    rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;

private:
  void makePlan();

  void visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers);

  bool goalOnBlacklist(const geometry_msgs::msg::Point& goal);

  void reachedGoal(
    const NavigationGoalHandle::WrappedResult& result,
    const geometry_msgs::msg::Point& frontier_goal);

  void returnToInitialPose();

  void resumeCallback(const std_msgs::msg::Bool::SharedPtr msg);

  // New: create a shifted goal inside free space instead of using frontier->middle directly
  geometry_msgs::msg::Point makeSafeFrontierGoal(
    const frontier_exploration::Frontier& frontier,
    const geometry_msgs::msg::Pose& robot_pose);

  // New: check whether candidate goal has enough clearance in costmap
  bool isGoalSafe(
    const geometry_msgs::msg::Point& goal,
    double clearance_radius);

private:
  rclcpp::Logger logger_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  Costmap2DClient costmap_client_;
  frontier_exploration::FrontierSearch search_;

  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr
    move_base_client_;

  NavigationGoalHandle::SharedPtr navigation_goal_handle_;

  rclcpp::TimerBase::SharedPtr exploring_timer_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr resume_subscription_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    marker_array_publisher_;

  rclcpp::Publisher<explore_lite_msgs::msg::ExploreStatus>::SharedPtr
    status_pub_;

  std::vector<geometry_msgs::msg::Point> frontier_blacklist_;

  geometry_msgs::msg::Point prev_goal_;
  double prev_distance_;

  rclcpp::Time last_progress_;

  size_t last_markers_count_;

  geometry_msgs::msg::Pose initial_pose_;

  // ============================================================
  // Parameters from params.yaml
  // ============================================================

  double planner_frequency_;
  double potential_scale_;
  double orientation_scale_;
  double gain_scale_;
  double progress_timeout_;

  bool visualize_;
  bool return_to_init_;
  std::string robot_base_frame_;

  bool resuming_ = false;

  // ============================================================
  // Goal lock / anti-preemption
  // ============================================================

  bool navigation_active_{false};
  bool lock_goal_until_result_{true};

  geometry_msgs::msg::Point active_goal_;

  rclcpp::Time active_goal_sent_time_;
  rclcpp::Time active_last_progress_time_;

  double active_prev_distance_{std::numeric_limits<double>::infinity()};

  double active_goal_timeout_{120.0};
  double min_progress_distance_{0.05};
  double goal_cooldown_after_success_{1.0};

  bool cooldown_active_{false};
  rclcpp::Time cooldown_until_;

  // ============================================================
  // Safe frontier goal parameters
  // ============================================================

  // Move goal from frontier boundary back toward robot by this distance
  double safe_goal_offset_{0.40};

  // Required clearance around selected goal
  double safe_goal_clearance_{0.30};
};

}  // namespace explore

#endif  // NAV_EXPLORE_H_