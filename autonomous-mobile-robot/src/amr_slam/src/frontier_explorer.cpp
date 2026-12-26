#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using Grid = nav_msgs::msg::OccupancyGrid;
using Pose = geometry_msgs::msg::PoseStamped;
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using namespace std::chrono_literals;

constexpr double kPi = 3.141592653589793;
constexpr std::array<int, 8> kDx{1, -1, 0, 0, 1, 1, -1, -1};
constexpr std::array<int, 8> kDy{0, 0, 1, -1, 1, -1, 1, -1};

struct GridView
{
  explicit GridView(const Grid & map)
  : map(map), width(static_cast<int>(map.info.width)),
    height(static_cast<int>(map.info.height)), resolution(map.info.resolution) {}

  bool contains(int x, int y) const {return x >= 0 && y >= 0 && x < width && y < height;}
  int cell(int x, int y) const {return y * width + x;}
  int value(int x, int y) const {return contains(x, y) ? map.data[cell(x, y)] : -1;}

  const Grid & map;
  const int width;
  const int height;
  const double resolution;
};

std::vector<int> obstacleDistance(const GridView & grid, int cap)
{
  const int size = grid.width * grid.height;
  std::vector<int> distances(size, cap);
  std::queue<int> queue;
  for (int i = 0; i < size; ++i) {
    if (grid.map.data[i] >= 50) {
      distances[i] = 0;
      queue.push(i);
    }
  }
  while (!queue.empty()) {
    const int index = queue.front();
    queue.pop();
    const int next_distance = distances[index] + 1;
    for (size_t side = 0; side < kDx.size(); ++side) {
      const int x = index % grid.width + kDx[side];
      const int y = index / grid.width + kDy[side];
      if (grid.contains(x, y) && distances[grid.cell(x, y)] > next_distance) {
        distances[grid.cell(x, y)] = next_distance;
        queue.push(grid.cell(x, y));
      }
    }
  }
  return distances;
}

bool observedClearance(const GridView & grid, int x, int y, int radius)
{
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      if (dx * dx + dy * dy <= radius * radius && grid.value(x + dx, y + dy) != 0) {
        return false;
      }
    }
  }
  return true;
}

struct Candidate
{
  double x;
  double y;
  double yaw;
  double score;
  bool failed{false};
};
}  // namespace

class FrontierExplorer : public rclcpp::Node
{
public:
  FrontierExplorer()
  : Node("frontier_explorer"), tf_(get_clock()), listener_(tf_)
  {
    clearance_ = declare_parameter("clearance", 0.34);
    goal_timeout_ = declare_parameter("goal_timeout", 85.0);
    map_sub_ = create_subscription<Grid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](Grid::ConstSharedPtr map) {map_ = std::move(map);});
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "/amr/exploration_state", rclcpp::QoS(1).reliable().transient_local());
    target_pub_ = create_publisher<Pose>("/amr/mission_goal", 5);
    nav_ = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
    timer_ = create_wall_timer(900ms, [this]() {tick();});
    publishState("waiting_for_map");
  }

private:
  std::optional<Candidate> findGoal(double robot_x, double robot_y) const
  {
    const GridView grid(*map_);
    const auto & origin = map_->info.origin.position;
    if (grid.resolution <= 0.0 || grid.width <= 0 || grid.height <= 0 ||
      map_->data.size() != static_cast<size_t>(grid.width) * grid.height)
    {
      return std::nullopt;
    }
    const int rx = static_cast<int>(std::floor((robot_x - origin.x) / grid.resolution));
    const int ry = static_cast<int>(std::floor((robot_y - origin.y) / grid.resolution));
    if (!grid.contains(rx, ry)) {
      return std::nullopt;
    }

    const int margin = static_cast<int>(std::ceil(clearance_ / grid.resolution));
    const int goal_margin = static_cast<int>(std::ceil(0.47 / grid.resolution));
    const int stride = std::max(1, static_cast<int>(std::round(0.23 / grid.resolution)));
    const int rays = 24;
    const int ray_limit = static_cast<int>(std::ceil(1.65 / grid.resolution));
    const auto obstacles = obstacleDistance(grid, std::max(margin, goal_margin) + 2);
    std::vector<int> travel(map_->data.size(), -1);
    std::vector<int> approach(map_->data.size(), -1);
    std::queue<int> queue;
    const int start = grid.cell(rx, ry);
    travel[start] = 0;
    approach[start] = start;
    queue.push(start);
    std::optional<Candidate> best;

    while (!queue.empty()) {
      const int index = queue.front();
      queue.pop();
      const int x = index % grid.width;
      const int y = index / grid.width;
      const int steps = travel[index];
      for (size_t side = 0; side < 4; ++side) {
        const int nx = x + kDx[side];
        const int ny = y + kDy[side];
        if (grid.value(nx, ny) != 0) {
          continue;
        }
        const int next = grid.cell(nx, ny);
        if (travel[next] < 0 && (obstacles[next] >= margin || steps < margin / 2)) {
          travel[next] = steps + 1;
          approach[next] = index;
          queue.push(next);
        }
      }

      if (x % stride != 0 || y % stride != 0 || obstacles[index] < goal_margin ||
        std::hypot(x - rx, y - ry) * grid.resolution < 0.56 ||
        !observedClearance(grid, x, y, goal_margin))
      {
        continue;
      }

      const double gx = origin.x + (x + .5) * grid.resolution;
      const double gy = origin.y + (y + .5) * grid.resolution;
      const bool visited = std::any_of(attempted_.begin(), attempted_.end(),
          [gx, gy](const Candidate & goal) {
            return std::hypot(goal.x - gx, goal.y - gy) < (goal.failed ? 1.35 : 0.58);
          });
      if (visited) {
        continue;
      }

      double gain = 0.0;
      for (int ray = 0; ray < rays; ++ray) {
        const double angle = ray * 2.0 * kPi / rays;
        const double dx = std::cos(angle);
        const double dy = std::sin(angle);
        int unknown = 0;
        for (int step = 1; step <= ray_limit; ++step) {
          const int sample = grid.value(
            x + static_cast<int>(std::round(dx * step)),
            y + static_cast<int>(std::round(dy * step)));
          if (sample >= 50 || (sample == 0 && unknown > 0)) {
            break;
          }
          if (sample < 0) {
            ++unknown;
          }
        }
        if (unknown * grid.resolution >= 0.33) {
          gain += unknown * grid.resolution;
        }
      }
      if (gain < 2.6) {
        continue;
      }
      const double score = gain / (2.1 + steps * grid.resolution * 0.36);
      if (!best || score > best->score) {
        int approach_cell = index;
        const int lookback = static_cast<int>(std::round(.55 / grid.resolution));
        for (int step = 0; step < lookback && approach_cell != start; ++step) {
          approach_cell = approach[approach_cell];
        }
        best = Candidate{gx, gy, std::atan2(y - approach_cell / grid.width,
                                          x - approach_cell % grid.width), score};
      }
    }
    return best;
  }

  void tick()
  {
    if (finished_) {
      return;
    }
    if (pending_) {
      if (handle_ && !canceling_ && (now() - sent_at_).seconds() > goal_timeout_) {
        canceling_ = true;
        nav_->async_cancel_goal(handle_);
      }
      return;
    }
    if (!map_ || !nav_->action_server_is_ready()) {
      return;
    }

    geometry_msgs::msg::TransformStamped pose;
    try {
      pose = tf_.lookupTransform(map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    if ((now() - pose.header.stamp).seconds() > 2.0) {
      return;
    }
    if (settle_until_.nanoseconds() != 0 && now() < settle_until_) {
      return;
    }
    const auto & p = pose.transform.translation;
    const auto target = findGoal(p.x, p.y);
    if (!target) {
      if (++empty_searches_ >= 4) {
        finished_ = true;
        publishState("complete");
        RCLCPP_INFO(get_logger(), "No further reachable LiDAR frontiers (%zu goals attempted)",
                    attempted_.size());
      }
      return;
    }
    empty_searches_ = 0;
    send(*target);
  }

  void send(const Candidate & target)
  {
    Navigate::Goal request;
    request.pose.header.frame_id = map_->header.frame_id;
    request.pose.header.stamp = now();
    request.pose.pose.position.x = target.x;
    request.pose.pose.position.y = target.y;
    request.pose.pose.orientation.z = std::sin(target.yaw / 2.0);
    request.pose.pose.orientation.w = std::cos(target.yaw / 2.0);
    attempted_.push_back(target);
    pending_ = true;
    canceling_ = false;
    sent_at_ = now();
    target_pub_->publish(request.pose);
    publishState("navigating");

    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        handle_ = handle;
        if (!handle_) {
          attempted_.pop_back();
          pending_ = false;
          settle_until_ = now() + rclcpp::Duration::from_seconds(1.0);
          RCLCPP_WARN(get_logger(), "Nav2 rejected the exploration goal");
        }
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        attempted_.back().failed = result.code != rclcpp_action::ResultCode::SUCCEEDED;
        pending_ = false;
        handle_.reset();
        settle_until_ = now() + rclcpp::Duration::from_seconds(2.0);
        RCLCPP_INFO(get_logger(), "Frontier result %d", static_cast<int>(result.code));
      };
    RCLCPP_INFO(get_logger(), "Exploring %.2f, %.2f (score %.2f)",
                target.x, target.y, target.score);
    nav_->async_send_goal(request, options);
  }

  void publishState(const std::string & state)
  {
    std_msgs::msg::String message;
    message.data = state;
    state_pub_->publish(message);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  Grid::ConstSharedPtr map_;
  rclcpp::Subscription<Grid>::SharedPtr map_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<Pose>::SharedPtr target_pub_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  GoalHandle::SharedPtr handle_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<Candidate> attempted_;
  rclcpp::Time sent_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time settle_until_{0, 0, RCL_ROS_TIME};
  double clearance_{};
  double goal_timeout_{};
  int empty_searches_{0};
  bool pending_{false};
  bool canceling_{false};
  bool finished_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FrontierExplorer>());
  rclcpp::shutdown();
  return 0;
}
