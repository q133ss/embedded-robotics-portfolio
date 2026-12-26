#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <sdf/Root.hh>

#include <conveyor_interfaces/msg/conveyor_state.hpp>
#include <conveyor_interfaces/msg/part_event.hpp>
#include <conveyor_interfaces/msg/part_track.hpp>
#include <conveyor_interfaces/msg/sort_command.hpp>
#include <conveyor_interfaces/srv/spawn_part.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace smart_conveyor
{
using conveyor_interfaces::msg::ConveyorState;
using conveyor_interfaces::msg::PartEvent;
using conveyor_interfaces::msg::PartTrack;
using conveyor_interfaces::msg::SortCommand;
using conveyor_interfaces::srv::SpawnPart;
using std_srvs::srv::SetBool;
using gz::sim::EntityComponentManager;
using gz::sim::UpdateInfo;
using WallClock = std::chrono::steady_clock;

namespace
{
constexpr double kPartMass = 0.10;
constexpr double kMinSpeed = 0.10;
constexpr double kAngleTolerance = 0.025;
constexpr double kPartHalfSize = 0.054;
const std::map<std::string, std::string> kPaint = {
  {"red", "0.95 0.025 0.035 1"}, {"green", "0.035 0.84 0.10 1"},
  {"blue", "0.025 0.12 0.99 1"}, {"unknown", "0.98 0.70 0.025 1"},
};

struct Bin
{
  gz::math::Pose3d pose;
  gz::math::Vector3d interior;

  bool Contains(const gz::math::Vector3d & point) const
  {
    const auto local = pose.Rot().RotateVectorReverse(point - pose.Pos());
    return std::abs(local.X()) < interior.X() / 2 - kPartHalfSize &&
           std::abs(local.Y()) < interior.Y() / 2 - kPartHalfSize &&
           local.Z() > 0.14 && local.Z() < interior.Z();
  }
};

struct PartRequest
{
  std::string id;
  std::string color;
};

struct ActivePart
{
  std::string id;
  gz::sim::Entity entity;
  gz::sim::Link link;
  std::string target;
  std::string candidate_bin;
  double in_bin_since = 0.0;
  double waiting = 0.0;
  std::optional<double> departure;
};

struct CollectedPart
{
  gz::sim::Entity entity;
  double remove_after;
};
}  // namespace

class ConveyorSystem final : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
public:
  void Configure(const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    EntityComponentManager & ecm, gz::sim::EventManager & event_manager) override
  {
    world_ = entity;
    creator_ = std::make_unique<gz::sim::SdfEntityCreator>(ecm, event_manager);
    auto params = sdf->Clone();
    start_running_ = params->Get<bool>("start_running");
    initial_speed_ = params->Get<double>("initial_speed");
    max_speed_ = params->Get<double>("max_speed");
    spawn_interval_ = params->Get<double>("spawn_interval");
    startup_delay_ = params->Get<double>("startup_delay");
    max_parts_ = params->Get<unsigned int>("max_parts");
    collection_delay_ = params->Get<double>("collection_delay");
    transfer_timeout_ = params->Get<double>("transfer_timeout");
    belt_top_ = params->Get<double>("belt_top");
    belt_edge_ = params->Get<double>("belt_edge");
    brake_x_ = params->Get<double>("brake_x");
    std::istringstream input(params->Get<std::string>("sequence", "").first);
    for (std::string color; input >> color; ) {
      sequence_.push_back(color);
    }
    for (auto bin = params->FindElement("bin"); bin; bin = bin->GetNextElement("bin")) {
      bins_.emplace(bin->Get<std::string>("name"),
        Bin{bin->Get<gz::math::Pose3d>("pose"), bin->Get<gz::math::Vector3d>("interior")});
    }

    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_);
    node_ = std::make_shared<rclcpp::Node>("conveyor_plant", options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    state_pub_ = node_->create_publisher<ConveyorState>(
      "/conveyor/state", rclcpp::QoS(1).transient_local());
    event_pub_ = node_->create_publisher<PartEvent>("/conveyor/parts", 128);
    track_pub_ = node_->create_publisher<PartTrack>("/conveyor/track", 20);
    speed_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/conveyor/set_speed", 10,
      [this](const std_msgs::msg::Float64 & msg) {
        if (!std::isfinite(msg.data) || msg.data < 0 || msg.data > max_speed_ ||
          (msg.data > 0 && msg.data < kMinSpeed))
        {
          RCLCPP_WARN(node_->get_logger(),
            "Rejected speed %.3f m/s. Use zero or %.2f..%.2f m/s.", msg.data, kMinSpeed, max_speed_);
          return;
        }
        requested_speed_ = msg.data;
        if (requested_speed_ == 0) {
          running_ = false;
        }
      });
    command_sub_ = node_->create_subscription<SortCommand>(
      "/sorter/command", 20, [this](const SortCommand & msg) {
        if (active_ && active_->id == msg.object_id && active_->target.empty() &&
          bins_.count(msg.target_bin) == 1)
        {
          active_->target = msg.target_bin;
        }
      });
    run_service_ = node_->create_service<SetBool>(
      "/conveyor/set_running", [this](const SetBool::Request::SharedPtr req,
        SetBool::Response::SharedPtr res) {
        res->success = !req->data || (requested_speed_ > 0 && !configuration_error_);
        if (res->success) {
          running_ = req->data;
          if (running_) {
            fault_ = false;
          }
          res->message = running_ ? "Conveyor enabled" : "Conveyor stopped";
        } else {
          res->message = "A positive speed and healthy scene are required";
        }
      });
    spawn_service_ = node_->create_service<SpawnPart>(
      "/conveyor/spawn_part", [this](const SpawnPart::Request::SharedPtr req,
        SpawnPart::Response::SharedPtr res) {
        if (!kPaint.count(req->color)) {
          res->message = "Use red, green, blue or unknown";
        } else if (pending_.size() == 32) {
          res->message = "Feeder queue is full";
        } else {
          res->success = true;
          res->object_id = NextId();
          res->message = "Part queued";
          pending_.push_back({res->object_id, req->color});
        }
      });
    ResetRun(0.0);
    if (bins_.size() != kPaint.size()) {
      configuration_error_ = true;
      RCLCPP_ERROR(node_->get_logger(), "Scene must configure four bins");
    }
  }

  void Reset(const UpdateInfo & info, EntityComponentManager &) override
  {
    if (active_) {
      creator_->RequestRemoveEntity(active_->entity);
    }
    for (const auto & part : collected_) {
      creator_->RequestRemoveEntity(part.entity);
    }
    joint_ = gz::sim::Joint(gz::sim::kNullEntity);
    ResetRun(Seconds(info));
  }

  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (!node_) {
      return;
    }
    executor_->spin_some(std::chrono::milliseconds(2));
    const auto now = Seconds(info);
    if (joint_.Entity() == gz::sim::kNullEntity && !configuration_error_) {
      const auto diverter = gz::sim::World(world_).ModelByName(ecm, "diverter");
      joint_ = gz::sim::Joint(gz::sim::Model(diverter).JointByName(ecm, "chute_joint"));
      if (joint_.Entity() == gz::sim::kNullEntity) {
        configuration_error_ = true;
        RCLCPP_ERROR(node_->get_logger(), "Scene is missing diverter/chute_joint");
      } else {
        joint_.EnablePositionCheck(ecm);
        joint_.EnableVelocityCheck(ecm);
      }
    }
    if (!info.paused && !configuration_error_) {
      const double dt = std::chrono::duration<double>(info.dt).count();
      const bool moving = running_ && !fault_;
      const double speed_goal = moving ? requested_speed_ : 0.0;
      belt_speed_ += std::clamp(speed_goal - belt_speed_, -6.0 * dt, 3.0 * dt);
      UpdateChute(ecm, moving);
      Collect(now);
      if (active_) {
        UpdatePart(info, ecm, moving, dt);
      }
      if (!active_ && moving && now >= next_spawn_) {
        Feed(info, ecm);
      }
    }
    PublishState(info);
  }

private:
  static double Seconds(const UpdateInfo & info)
  {
    return std::chrono::duration<double>(info.simTime).count();
  }

  static builtin_interfaces::msg::Time Stamp(const UpdateInfo & info)
  {
    return rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count(), RCL_ROS_TIME);
  }

  void ResetRun(double now)
  {
    run_id_ = "part_" + std::to_string(
      std::chrono::system_clock::now().time_since_epoch().count());
    serial_ = 0;
    auto_parts_ = 0;
    requested_speed_ = initial_speed_;
    running_ = start_running_;
    fault_ = false;
    belt_speed_ = 0.0;
    next_spawn_ = now + startup_delay_;
    next_track_ = now;
    active_.reset();
    hold_angle_.reset();
    pending_.clear();
    collected_.clear();
    last_mode_.clear();
  }

  std::string NextId()
  {
    return run_id_ + "_" + std::to_string(++serial_);
  }

  void PublishState(const UpdateInfo & info)
  {
    const std::string mode = (configuration_error_ || fault_) ? ConveyorState::ERROR :
      info.paused ? ConveyorState::PAUSED :
      running_ ? ConveyorState::RUNNING : ConveyorState::STOPPED;
    const auto now = WallClock::now();
    if (mode == last_mode_ && now < next_state_) {
      return;
    }
    ConveyorState msg;
    msg.header.stamp = Stamp(info);
    msg.header.frame_id = "world";
    msg.run_id = run_id_;
    msg.mode = mode;
    msg.speed = info.paused ? 0.0 : belt_speed_;
    msg.requested_speed = requested_speed_;
    msg.chute_angle = angle_;
    msg.chute_ready = chute_ready_;
    state_pub_->publish(msg);
    last_mode_ = mode;
    next_state_ = now + std::chrono::milliseconds(140);
  }

  void UpdateChute(EntityComponentManager & ecm, bool moving)
  {
    const auto position = joint_.Position(ecm);
    const auto velocity = joint_.Velocity(ecm);
    if (!position || position->empty() || !velocity || velocity->empty()) {
      chute_ready_ = false;
      return;
    }
    angle_ = position->front();
    const std::string target = active_ ? active_->target : "";
    const double goal = target.empty() ? 0.0 : bins_.at(target).pose.Rot().Yaw();
    chute_ready_ = std::abs(goal - angle_) < kAngleTolerance &&
      std::abs(velocity->front()) < 0.18;
    if (moving) {
      hold_angle_.reset();
    } else if (!hold_angle_) {
      hold_angle_ = angle_;
    }
    const double error = hold_angle_.value_or(goal) - angle_;
    const double torque = std::clamp(23.0 * error - 4.7 * velocity->front(), -11.0, 11.0);
    joint_.SetForce(ecm, {torque});
  }

  void Collect(double now)
  {
    while (!collected_.empty() && now >= collected_.front().remove_after) {
      creator_->RequestRemoveEntity(collected_.front().entity);
      collected_.pop_front();
    }
  }

  void Feed(const UpdateInfo & info, EntityComponentManager & ecm)
  {
    if (!chute_ready_ || event_pub_->get_subscription_count() == 0 ||
      command_sub_->get_publisher_count() == 0)
    {
      return;
    }
    if (!pending_.empty()) {
      const auto request = pending_.front();
      pending_.pop_front();
      Spawn(info, ecm, request);
    } else if (!sequence_.empty() && (max_parts_ == 0 || auto_parts_ < max_parts_)) {
      const auto color = sequence_.at(auto_parts_ % sequence_.size());
      ++auto_parts_;
      Spawn(info, ecm, {NextId(), color});
    }
  }

  void Spawn(const UpdateInfo & info, EntityComponentManager & ecm, const PartRequest & request)
  {
    const std::string paint = kPaint.at(request.color);
    std::ostringstream model;
    model << "<sdf version='1.10'><model name='" << request.id << "'>"
          << "<pose>-2.92 0 " << belt_top_ + 0.087 << " 0 0 0</pose>"
          << R"(<link name='piece'><inertial><mass>0.10</mass><inertia>
            <ixx>0.0001944</ixx><iyy>0.0001944</iyy><izz>0.0001944</izz>
          </inertia></inertial><collision name='shape'>
            <geometry><box><size>0.108 0.108 0.108</size></box></geometry>
            <surface><friction><ode><mu>0.12</mu><mu2>0.12</mu2></ode></friction></surface>
          </collision><visual name='paint'>
            <geometry><box><size>0.108 0.108 0.108</size></box></geometry><material><ambient>)"
          << paint << "</ambient><diffuse>" << paint << "</diffuse></material>"
          << "</visual></link></model></sdf>";
    sdf::Root root;
    const auto errors = root.LoadSdfString(model.str());
    if (!errors.empty() || !root.Model()) {
      running_ = false;
      fault_ = true;
      RCLCPP_ERROR(node_->get_logger(), "Could not create part %s", request.id.c_str());
      Emit(info, request.id, PartEvent::LOST, "", "spawn_failed");
      return;
    }
    const auto entity = creator_->CreateEntities(root.Model());
    creator_->SetParent(entity, world_);
    gz::sim::Link link(gz::sim::Model(entity).LinkByName(ecm, "piece"));
    link.EnableVelocityChecks(ecm);
    active_.emplace(ActivePart{request.id, entity, link, {}, {}, 0.0, 0.0, std::nullopt});
    next_spawn_ = Seconds(info) + spawn_interval_;
    next_track_ = Seconds(info);
    Emit(info, request.id, PartEvent::SPAWNED, "", "admitted");
  }

  void UpdatePart(const UpdateInfo & info, EntityComponentManager & ecm, bool moving, double dt)
  {
    auto & part = *active_;
    const auto pose = part.link.WorldPose(ecm);
    const auto velocity = part.link.WorldLinearVelocity(ecm);
    if (!pose || !velocity) {
      return;
    }
    const auto now = Seconds(info);
    const auto & point = pose->Pos();
    const bool above_belt = point.X() < belt_edge_ && std::abs(point.Y()) < 0.29 &&
      point.Z() >= belt_top_ + 0.022 && point.Z() < belt_top_ + 0.104;
    const bool hold = point.X() >= brake_x_ && (part.target.empty() || !chute_ready_);
    if (above_belt) {
      const double goal = hold ? 0.0 : belt_speed_;
      const double acceleration = std::clamp((goal - velocity->X()) * 19.0, -8.0, 8.0);
      part.link.AddWorldForce(ecm, {kPartMass * acceleration, 0, 0});
      if (moving && hold) {
        part.waiting += dt;
      }
    }
    if (now >= next_track_) {
      PartTrack track;
      track.header.stamp = Stamp(info);
      track.header.frame_id = "world";
      track.object_id = part.id;
      track.x = point.X();
      track.velocity_x = velocity->X();
      track_pub_->publish(track);
      next_track_ = now + 0.035;
    }
    if (!part.departure && (point.X() >= belt_edge_ || point.Z() < belt_top_ - 0.04)) {
      part.departure = now;
    }
    if (part.departure && velocity->Length() < 0.30) {
      for (const auto & [name, bin] : bins_) {
        if (bin.Contains(point)) {
          if (part.candidate_bin != name) {
            part.candidate_bin = name;
            part.in_bin_since = now;
          } else if (now - part.in_bin_since >= 0.12) {
            Finish(info, name, name == part.target ? "settled" : "wrong_bin");
          }
          return;
        }
      }
    }
    part.candidate_bin.clear();
    if (point.Z() < 0.12 || part.waiting > transfer_timeout_ ||
      (part.departure && now - *part.departure > transfer_timeout_))
    {
      Finish(info, "", part.waiting > transfer_timeout_ ? "chute_not_ready" : "missed_bins");
    }
  }

  void Finish(const UpdateInfo & info, const std::string & bin, const std::string & detail)
  {
    const auto & part = *active_;
    Emit(info, part.id, bin.empty() ? PartEvent::LOST : PartEvent::LANDED, bin, detail);
    if (detail != "settled") {
      fault_ = true;
      running_ = false;
      RCLCPP_ERROR(node_->get_logger(), "%s: %s (requested %s, actual %s, chute %.3f rad)",
        part.id.c_str(), detail.c_str(), part.target.c_str(), bin.c_str(), angle_);
    }
    collected_.push_back({part.entity, Seconds(info) + collection_delay_});
    active_.reset();
  }

  void Emit(const UpdateInfo & info, const std::string & id, std::uint8_t kind,
    const std::string & bin, const std::string & detail)
  {
    PartEvent event;
    event.header.stamp = Stamp(info);
    event.header.frame_id = "world";
    event.object_id = id;
    event.kind = kind;
    event.bin = bin;
    event.detail = detail;
    event_pub_->publish(event);
  }

  gz::sim::Entity world_{gz::sim::kNullEntity};
  gz::sim::Joint joint_{gz::sim::kNullEntity};
  std::unique_ptr<gz::sim::SdfEntityCreator> creator_;
  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<ConveyorState>::SharedPtr state_pub_;
  rclcpp::Publisher<PartEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<PartTrack>::SharedPtr track_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_sub_;
  rclcpp::Subscription<SortCommand>::SharedPtr command_sub_;
  rclcpp::Service<SetBool>::SharedPtr run_service_;
  rclcpp::Service<SpawnPart>::SharedPtr spawn_service_;

  std::map<std::string, Bin> bins_;
  std::vector<std::string> sequence_;
  std::deque<PartRequest> pending_;
  std::deque<CollectedPart> collected_;
  std::optional<ActivePart> active_;
  std::optional<double> hold_angle_;
  std::string run_id_;
  std::uint64_t serial_{0};
  std::uint64_t auto_parts_{0};
  unsigned int max_parts_{0};
  bool start_running_{false};
  bool running_{false};
  bool fault_{false};
  bool configuration_error_{false};
  bool chute_ready_{false};
  double initial_speed_{0.0};
  double requested_speed_{0.0};
  double max_speed_{0.0};
  double belt_speed_{0.0};
  double angle_{0.0};
  double spawn_interval_{0.0};
  double startup_delay_{0.0};
  double next_spawn_{0.0};
  double next_track_{0.0};
  double collection_delay_{0.0};
  double transfer_timeout_{0.0};
  double belt_top_{0.0};
  double belt_edge_{0.0};
  double brake_x_{0.0};
  std::string last_mode_;
  WallClock::time_point next_state_;
};
}  // namespace smart_conveyor

GZ_ADD_PLUGIN(smart_conveyor::ConveyorSystem, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
