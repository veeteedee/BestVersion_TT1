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

#include <explore/explore.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

inline static bool same_point(
  const geometry_msgs::msg::Point& one,
  const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = std::sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

namespace explore
{

static geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

Explore::Explore()
: Node("explore_node"),
  logger_(this->get_logger()),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_),
  costmap_client_(*this, &tf_buffer_),
  prev_distance_(0),
  last_markers_count_(0)
{
  double timeout;
  double min_frontier_size;

  this->declare_parameter<float>("planner_frequency", 1.0);
  this->declare_parameter<float>("progress_timeout", 30.0);
  this->declare_parameter<bool>("visualize", false);
  this->declare_parameter<float>("potential_scale", 1e-3);
  this->declare_parameter<float>("orientation_scale", 0.0);
  this->declare_parameter<float>("gain_scale", 1.0);
  this->declare_parameter<float>("min_frontier_size", 0.5);
  this->declare_parameter<bool>("return_to_init", false);

  // Anti-preemption parameters
  this->declare_parameter<bool>("lock_goal_until_result", true);
  this->declare_parameter<float>("active_goal_timeout", 120.0);
  this->declare_parameter<float>("min_progress_distance", 0.05);
  this->declare_parameter<float>("goal_cooldown_after_success", 1.0);

  // Safe frontier goal parameters
  this->declare_parameter<double>("safe_goal_offset", 0.40);
  this->declare_parameter<double>("safe_goal_clearance", 0.30);

  this->get_parameter("planner_frequency", planner_frequency_);
  this->get_parameter("progress_timeout", timeout);
  this->get_parameter("visualize", visualize_);
  this->get_parameter("potential_scale", potential_scale_);
  this->get_parameter("orientation_scale", orientation_scale_);
  this->get_parameter("gain_scale", gain_scale_);
  this->get_parameter("min_frontier_size", min_frontier_size);
  this->get_parameter("return_to_init", return_to_init_);
  this->get_parameter("robot_base_frame", robot_base_frame_);

  double active_goal_timeout;
  double min_progress_distance;
  double goal_cooldown_after_success;

  this->get_parameter("lock_goal_until_result", lock_goal_until_result_);
  this->get_parameter("active_goal_timeout", active_goal_timeout);
  this->get_parameter("min_progress_distance", min_progress_distance);
  this->get_parameter(
    "goal_cooldown_after_success",
    goal_cooldown_after_success);

  this->get_parameter("safe_goal_offset", safe_goal_offset_);
  this->get_parameter("safe_goal_clearance", safe_goal_clearance_);

  progress_timeout_ = timeout;
  active_goal_timeout_ = active_goal_timeout;
  min_progress_distance_ = min_progress_distance;
  goal_cooldown_after_success_ = goal_cooldown_after_success;

  move_base_client_ =
    rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this,
      ACTION_NAME);

  search_ = frontier_exploration::FrontierSearch(
    costmap_client_.getCostmap(),
    potential_scale_,
    gain_scale_,
    min_frontier_size,
    logger_);

  if (visualize_) {
    marker_array_publisher_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "explore/frontiers",
        10);
  }

  rclcpp::QoS status_qos(10);
  status_qos.transient_local();
  status_pub_ =
    this->create_publisher<explore_lite_msgs::msg::ExploreStatus>(
      "explore/status",
      status_qos);

  resume_subscription_ =
    this->create_subscription<std_msgs::msg::Bool>(
      "explore/resume",
      10,
      std::bind(&Explore::resumeCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "Waiting to connect to move_base nav2 server");
  move_base_client_->wait_for_action_server();
  RCLCPP_INFO(logger_, "Connected to move_base nav2 server");

  if (return_to_init_) {
    RCLCPP_INFO(logger_, "Getting initial pose of the robot");

    geometry_msgs::msg::TransformStamped transformStamped;
    std::string map_frame = costmap_client_.getGlobalFrameID();

    try {
      transformStamped =
        tf_buffer_.lookupTransform(
          map_frame,
          robot_base_frame_,
          tf2::TimePointZero);

      initial_pose_.position.x = transformStamped.transform.translation.x;
      initial_pose_.position.y = transformStamped.transform.translation.y;
      initial_pose_.orientation = transformStamped.transform.rotation;
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(
        logger_,
        "Couldn't find transform from %s to %s: %s",
        map_frame.c_str(),
        robot_base_frame_.c_str(),
        ex.what());

      return_to_init_ = false;
    }
  }

  const auto timer_period_ms =
    static_cast<uint16_t>(1000.0 / planner_frequency_);

  exploring_timer_ =
    this->create_wall_timer(
      std::chrono::milliseconds(timer_period_ms),
      [this]() {
        makePlan();
      });

  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status =
    explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);

  makePlan();
}

Explore::~Explore()
{
  stop();
}

void Explore::resumeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    resume();
  } else {
    stop();
  }
}

void Explore::visualizeFrontiers(
  const std::vector<frontier_exploration::Frontier>& frontiers)
{
  const auto blue = std_msgs::msg::ColorRGBA().set__b(1.0).set__a(0.5);
  const auto red = std_msgs::msg::ColorRGBA().set__r(1.0).set__a(0.5);
  const auto green = std_msgs::msg::ColorRGBA().set__g(1.0).set__a(0.5);

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());

  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  m.frame_locked = true;

  double min_cost = frontiers.empty() ? 0.0 : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;

  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = static_cast<int>(id);
    m.pose.position.x = 0.0;
    m.pose.position.y = 0.0;
    m.pose.position.z = 0.0;
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;

    if (goalOnBlacklist(frontier.centroid)) {
      m.color = red;
    } else {
      m.color = blue;
    }

    markers.push_back(m);
    ++id;

    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = static_cast<int>(id);
    m.pose.position = frontier.centroid;

    double scale = 0.3;
    if (std::abs(frontier.cost) > 1e-6) {
      scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    }

    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;

    markers.push_back(m);
    ++id;
  }

  size_t current_markers_count = markers.size();

  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = static_cast<int>(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

geometry_msgs::msg::Point Explore::makeSafeFrontierGoal(
  const frontier_exploration::Frontier& frontier,
  const geometry_msgs::msg::Pose& robot_pose)
{
  geometry_msgs::msg::Point target = frontier.middle;

  const double dx = robot_pose.position.x - frontier.middle.x;
  const double dy = robot_pose.position.y - frontier.middle.y;
  const double norm = std::sqrt(dx * dx + dy * dy);

  if (norm > 1e-3) {
    target.x += safe_goal_offset_ * dx / norm;
    target.y += safe_goal_offset_ * dy / norm;
  }

  return target;
}

bool Explore::isGoalSafe(
  const geometry_msgs::msg::Point& goal,
  double clearance_radius)
{
  auto* costmap = costmap_client_.getCostmap();

  unsigned int mx, my;
  if (!costmap->worldToMap(goal.x, goal.y, mx, my)) {
    RCLCPP_WARN(
      logger_,
      "Candidate goal is outside costmap: x=%.2f y=%.2f",
      goal.x,
      goal.y);
    return false;
  }

  const unsigned char center_cost = costmap->getCost(mx, my);

  // The goal center itself must not be unknown or occupied.
  if (center_cost == nav2_costmap_2d::NO_INFORMATION ||
      center_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
      center_cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    RCLCPP_WARN(
      logger_,
      "Candidate goal center is not traversable: x=%.2f y=%.2f cost=%u",
      goal.x,
      goal.y,
      static_cast<unsigned int>(center_cost));
    return false;
  }

  const double resolution = costmap->getResolution();
  const int radius_cells =
    static_cast<int>(std::ceil(clearance_radius / resolution));

  for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      const int nx = static_cast<int>(mx) + dx;
      const int ny = static_cast<int>(my) + dy;

      if (nx < 0 || ny < 0 ||
          nx >= static_cast<int>(costmap->getSizeInCellsX()) ||
          ny >= static_cast<int>(costmap->getSizeInCellsY())) {
        continue;
      }

      const unsigned char cost =
        costmap->getCost(
          static_cast<unsigned int>(nx),
          static_cast<unsigned int>(ny));

      // Important:
      // Do NOT reject NO_INFORMATION in the neighborhood.
      // Frontier goals are naturally close to unknown space.
      // Only reject real obstacle / definitely unsafe cells.
      if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
          cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return false;
      }
    }
  }

  return true;
}

void Explore::makePlan()
{
  const auto now = this->now();

  if (cooldown_active_) {
    if ((cooldown_until_ - now).seconds() > 0.0) {
      RCLCPP_DEBUG(logger_, "Cooldown active. Skip frontier planning.");
      return;
    }

    cooldown_active_ = false;
  }

  auto pose = costmap_client_.getRobotPose();

  if (lock_goal_until_result_ && navigation_active_) {
    const double dx = pose.position.x - active_goal_.x;
    const double dy = pose.position.y - active_goal_.y;
    const double distance_to_active_goal = std::sqrt(dx * dx + dy * dy);

    if (active_prev_distance_ - distance_to_active_goal >
        min_progress_distance_) {
      active_prev_distance_ = distance_to_active_goal;
      active_last_progress_time_ = now;

      RCLCPP_DEBUG(
        logger_,
        "Progressing to active goal. distance=%.3f",
        distance_to_active_goal);
    }

    if ((now - active_last_progress_time_) >
        rclcpp::Duration::from_seconds(active_goal_timeout_)) {
      RCLCPP_WARN(
        logger_,
        "Active goal timeout. Cancel and blacklist goal x=%.2f y=%.2f",
        active_goal_.x,
        active_goal_.y);

      frontier_blacklist_.push_back(active_goal_);

      navigation_active_ = false;
      active_prev_distance_ = std::numeric_limits<double>::infinity();

      move_base_client_->async_cancel_all_goals();
    }

    return;
  }

  auto frontiers = search_.searchFrom(pose.position);

  RCLCPP_DEBUG(logger_, "found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    RCLCPP_DEBUG(logger_, "frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");

    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status =
      explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);

    stop(true);
    return;
  }

  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  auto frontier = frontiers.end();
  geometry_msgs::msg::Point target_position;

  for (auto it = frontiers.begin(); it != frontiers.end(); ++it) {
    if (goalOnBlacklist(it->middle)) {
      continue;
    }

    geometry_msgs::msg::Point candidate_goal =
      makeSafeFrontierGoal(*it, pose);

    if (!isGoalSafe(candidate_goal, safe_goal_clearance_)) {
      RCLCPP_WARN(
        logger_,
        "Unsafe shifted frontier goal. Skip this candidate: frontier x=%.2f y=%.2f, candidate x=%.2f y=%.2f",
        it->middle.x,
        it->middle.y,
        candidate_goal.x,
        candidate_goal.y);

      // Do not blacklist immediately.
      // The candidate may be unsafe only because the offset is not good.
      // Just try the next frontier.
      continue;
    }

    frontier = it;
    target_position = candidate_goal;
    break;
  }

  if (frontier == frontiers.end()) {
    RCLCPP_WARN(logger_, "No safe frontier goal found, stopping.");

    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status =
      explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);

    stop(true);
    return;
  }

  bool same_goal = same_point(prev_goal_, target_position);
  prev_goal_ = target_position;

  if (!same_goal || prev_distance_ > frontier->min_distance) {
    last_progress_ = now;
    prev_distance_ = frontier->min_distance;
  }

  if ((now - last_progress_ >
       rclcpp::Duration::from_seconds(progress_timeout_)) &&
      !resuming_) {
    frontier_blacklist_.push_back(target_position);

    RCLCPP_WARN(
      logger_,
      "Frontier planning timeout. Add goal to blacklist x=%.2f y=%.2f",
      target_position.x,
      target_position.y);

    return;
  }

  if (resuming_) {
    resuming_ = false;
  }

  if (same_goal) {
    RCLCPP_DEBUG(logger_, "Same frontier goal. Do not resend.");
    return;
  }

  RCLCPP_INFO(
    logger_,
    "Sending new safe frontier goal to Nav2: target x=%.2f y=%.2f, frontier x=%.2f y=%.2f",
    target_position.x,
    target_position.y,
    frontier->middle.x,
    frontier->middle.y);

  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = target_position;

  const double yaw_to_frontier =
    std::atan2(
      frontier->middle.y - target_position.y,
      frontier->middle.x - target_position.x);

  goal.pose.pose.orientation = yawToQuaternion(yaw_to_frontier);
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = now;

  auto send_goal_options =
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();

  send_goal_options.goal_response_callback =
    [this, target_position](NavigationGoalHandle::SharedPtr goal_handle) {
      if (!goal_handle) {
        RCLCPP_WARN(
          logger_,
          "Nav2 rejected frontier goal x=%.2f y=%.2f",
          target_position.x,
          target_position.y);

        frontier_blacklist_.push_back(target_position);
        navigation_active_ = false;
        active_prev_distance_ = std::numeric_limits<double>::infinity();
        return;
      }

      RCLCPP_INFO(
        logger_,
        "Nav2 accepted frontier goal x=%.2f y=%.2f",
        target_position.x,
        target_position.y);

      navigation_active_ = true;
      active_goal_ = target_position;
      active_goal_sent_time_ = this->now();
      active_last_progress_time_ = this->now();
      active_prev_distance_ = std::numeric_limits<double>::infinity();

      auto status_msg = explore_lite_msgs::msg::ExploreStatus();
      status_msg.status =
        explore_lite_msgs::msg::ExploreStatus::EXPLORATION_IN_PROGRESS;
      status_pub_->publish(status_msg);
    };

  send_goal_options.result_callback =
    [this, target_position](
      const NavigationGoalHandle::WrappedResult& result) {
      reachedGoal(result, target_position);
    };

  move_base_client_->async_send_goal(goal, send_goal_options);
}

void Explore::returnToInitialPose()
{
  RCLCPP_INFO(logger_, "Returning to initial pose.");

  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status =
    explore_lite_msgs::msg::ExploreStatus::RETURNING_TO_ORIGIN;
  status_pub_->publish(status_msg);

  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = initial_pose_.position;
  goal.pose.pose.orientation = initial_pose_.orientation;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();

  send_goal_options.result_callback =
    [this](const NavigationGoalHandle::WrappedResult& result) {
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        auto status_msg = explore_lite_msgs::msg::ExploreStatus();
        status_msg.status =
          explore_lite_msgs::msg::ExploreStatus::RETURNED_TO_ORIGIN;
        status_pub_->publish(status_msg);

        RCLCPP_INFO(logger_, "Successfully returned to initial pose.");
      }
    };

  move_base_client_->async_send_goal(goal, send_goal_options);
}

bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point& goal)
{
  constexpr static size_t tolerance = 5;
  nav2_costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();

  for (auto& frontier_goal : frontier_blacklist_) {
    double x_diff = std::fabs(goal.x - frontier_goal.x);
    double y_diff = std::fabs(goal.y - frontier_goal.y);

    if (x_diff < tolerance * costmap2d->getResolution() &&
        y_diff < tolerance * costmap2d->getResolution()) {
      return true;
    }
  }

  return false;
}

void Explore::reachedGoal(
  const NavigationGoalHandle::WrappedResult& result,
  const geometry_msgs::msg::Point& frontier_goal)
{
  navigation_active_ = false;
  active_prev_distance_ = std::numeric_limits<double>::infinity();

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
    {
      RCLCPP_INFO(
        logger_,
        "Goal reached successfully x=%.2f y=%.2f",
        frontier_goal.x,
        frontier_goal.y);

      if (goal_cooldown_after_success_ > 0.0) {
        cooldown_active_ = true;
        cooldown_until_ =
          this->now() +
          rclcpp::Duration::from_seconds(goal_cooldown_after_success_);

        RCLCPP_INFO(
          logger_,
          "Cooldown after goal success: %.2f seconds",
          goal_cooldown_after_success_);
      }

      break;
    }

    case rclcpp_action::ResultCode::ABORTED:
    {
      RCLCPP_WARN(
        logger_,
        "Goal aborted. Blacklisting goal x=%.2f y=%.2f",
        frontier_goal.x,
        frontier_goal.y);

      frontier_blacklist_.push_back(frontier_goal);
      break;
    }

    case rclcpp_action::ResultCode::CANCELED:
    {
      RCLCPP_WARN(
        logger_,
        "Goal canceled. Do not immediately send a new goal.");
      break;
    }

    default:
    {
      RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
      break;
    }
  }
}

void Explore::start()
{
  RCLCPP_INFO(logger_, "Exploration started.");

  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status =
    explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);
}

void Explore::stop(bool finished_exploring)
{
  RCLCPP_INFO(logger_, "Exploration stopped.");

  navigation_active_ = false;
  cooldown_active_ = false;
  active_prev_distance_ = std::numeric_limits<double>::infinity();

  if (!finished_exploring) {
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status =
      explore_lite_msgs::msg::ExploreStatus::EXPLORATION_PAUSED;
    status_pub_->publish(status_msg);
  }

  if (move_base_client_) {
    move_base_client_->async_cancel_all_goals();
  }

  if (exploring_timer_) {
    exploring_timer_->cancel();
  }

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}

void Explore::resume()
{
  resuming_ = true;
  navigation_active_ = false;
  cooldown_active_ = false;
  active_prev_distance_ = std::numeric_limits<double>::infinity();

  RCLCPP_INFO(logger_, "Exploration resuming.");

  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status =
    explore_lite_msgs::msg::ExploreStatus::EXPLORATION_IN_PROGRESS;
  status_pub_->publish(status_msg);

  if (exploring_timer_) {
    exploring_timer_->reset();
  }
}

}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<explore::Explore>());

  rclcpp::shutdown();
  return 0;
}