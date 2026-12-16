#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_msgs/srv/delete_entity.hpp>
#include <gazebo_ros/node.hpp>

namespace gazebo
{
// The service reuses the name/success/message schema only. The parcel stays
// in the world when grasped and is released into Gazebo dynamics.
using NamedOperation = gazebo_msgs::srv::DeleteEntity;

class PalletGrasp : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    robot_model_ = sdf->Get<std::string>("robot_model", "panda").first;
    tool_link_ = sdf->Get<std::string>("tool_link", "panda_hand").first;
    parcel_link_ = sdf->Get<std::string>("parcel_link", "body").first;
    max_distance_ = sdf->Get<double>("max_distance", 0.18).first;
    kinematic_hold_ = sdf->Get<bool>("kinematic_hold", false).first;
    node_ = gazebo_ros::Node::Get(sdf);
    if (!node_ || !std::isfinite(max_distance_) || max_distance_ <= 0.0) {
      gzerr << "Pallet grasp requires gazebo_ros and a positive max_distance.\n";
      return;
    }
    update_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo &) {
        SyncHeldPose();
        ProcessOperation();
      });
    attach_service_ = node_->create_service<NamedOperation>(
      "/palletizing/attach",
      [this](NamedOperation::Request::SharedPtr req, NamedOperation::Response::SharedPtr res) {
        *res = QueueOperation(true, req->name);
      });
    detach_service_ = node_->create_service<NamedOperation>(
      "/palletizing/detach",
      [this](NamedOperation::Request::SharedPtr req, NamedOperation::Response::SharedPtr res) {
        *res = QueueOperation(false, req->name);
      });
    RCLCPP_INFO(
      node_->get_logger(), "Parcel grasp tool %s::%s, maximum distance %.3f m, mode %s",
      robot_model_.c_str(), tool_link_.c_str(), max_distance_,
      kinematic_hold_ ? "kinematic" : "fixed joint");
  }

private:
  struct Operation
  {
    bool attach;
    std::string name;
    std::promise<NamedOperation::Response> complete;
  };

  struct KinematicParcel
  {
    physics::LinkPtr palm;
    physics::LinkPtr body;
    ignition::math::Vector3d offset;
    ignition::math::Quaterniond rotation;
    bool original_gravity;
    bool original_kinematic;
  };

  static NamedOperation::Response Reply(bool ok, const std::string & message)
  {
    NamedOperation::Response reply;
    reply.success = ok;
    reply.status_message = message;
    return reply;
  }

  NamedOperation::Response QueueOperation(bool attach, const std::string & name)
  {
    if (name.empty()) {
      return Reply(false, "A parcel model name is required");
    }
    auto request = std::make_shared<Operation>();
    request->attach = attach;
    request->name = name;
    auto result = request->complete.get_future();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (operation_) {
        return Reply(false, "A grasp command is already pending");
      }
      operation_ = request;
    }
    if (result.wait_for(std::chrono::seconds(3)) == std::future_status::timeout) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (operation_ == request) {
        operation_.reset();
        return Reply(false, "Gazebo update timed out. Is the world paused?");
      }
    }
    return result.get();
  }

  void ProcessOperation()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!operation_) {
      return;
    }
    NamedOperation::Response result;
    try {
      result = operation_->attach ? Attach(operation_->name) : Detach(operation_->name);
    } catch (const std::exception & e) {
      result = Reply(false, e.what());
    }
    operation_->complete.set_value(result);
    operation_.reset();
  }

  NamedOperation::Response Attach(const std::string & name)
  {
    if (!held_name_.empty()) {
      return Reply(false, "Tool already holds " + held_name_);
    }
    const auto robot = world_->ModelByName(robot_model_);
    const auto parcel = world_->ModelByName(name);
    if (!robot || !parcel || parcel == robot || parcel->IsStatic()) {
      return Reply(false, "Tool robot or dynamic parcel is unavailable");
    }
    const auto palm = robot->GetLink(tool_link_);
    const auto body = parcel->GetLink(parcel_link_);
    if (!palm || !body) {
      return Reply(false, "Tool link or parcel body link is unavailable");
    }
    const auto palm_pose = palm->WorldPose();
    const auto body_pose = body->WorldPose();
    const auto distance = palm_pose.Pos().Distance(body_pose.Pos());
    if (distance > max_distance_) {
      return Reply(false, "Tool is too far from the parcel (" + std::to_string(distance) + " m)");
    }
    if (kinematic_hold_) {
      KinematicParcel hold{
        palm, body, palm_pose.Rot().RotateVectorReverse(body_pose.Pos() - palm_pose.Pos()),
        palm_pose.Rot().Inverse() * body_pose.Rot(), body->GetGravityMode(), body->GetKinematic()
      };
      body->SetLinearVel(ignition::math::Vector3d::Zero);
      body->SetAngularVel(ignition::math::Vector3d::Zero);
      // The demo's ideal suction tool transfers no contact forces while held.
      body->SetCollideMode("none");
      body->SetGravityMode(false);
      body->SetKinematic(true);
      kinematic_parcel_ = hold;
    } else {
      auto joint = world_->Physics()->CreateJoint("fixed", robot);
      if (!joint) {
        return Reply(false, "Gazebo physics could not create a fixed grasp joint");
      }
      joint->SetName("pallet_grasp_joint");
      joint->Attach(palm, body);
      joint->Load(palm, body, ignition::math::Pose3d::Zero);
      joint->Init();
      joint_ = joint;
    }
    held_name_ = name;
    return Reply(true, "Grasped " + name);
  }

  NamedOperation::Response Detach(const std::string & name)
  {
    if (held_name_ != name) {
      return Reply(false, "Tool is not holding " + name);
    }
    if (kinematic_parcel_) {
      const auto & hold = *kinematic_parcel_;
      hold.body->SetKinematic(hold.original_kinematic);
      hold.body->SetGravityMode(hold.original_gravity);
      // Parcel collision shapes are spawned with the default all-contact mode.
      hold.body->SetCollideMode("all");
      hold.body->SetEnabled(true);
      kinematic_parcel_.reset();
    } else {
      joint_->Detach();
      joint_.reset();
    }
    held_name_.clear();
    return Reply(true, "Released " + name);
  }

  void SyncHeldPose()
  {
    if (!kinematic_parcel_) {
      return;
    }
    const auto & hold = *kinematic_parcel_;
    const auto palm_pose = hold.palm->WorldPose();
    const ignition::math::Pose3d pose(
      palm_pose.Pos() + palm_pose.Rot().RotateVector(hold.offset),
      palm_pose.Rot() * hold.rotation);
    hold.body->SetWorldPose(pose);
  }

  physics::WorldPtr world_;
  physics::JointPtr joint_;
  std::optional<KinematicParcel> kinematic_parcel_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Service<NamedOperation>::SharedPtr attach_service_;
  rclcpp::Service<NamedOperation>::SharedPtr detach_service_;
  std::string robot_model_;
  std::string tool_link_;
  std::string parcel_link_;
  std::string held_name_;
  double max_distance_ = 0.18;
  bool kinematic_hold_ = false;
  std::mutex mutex_;
  std::shared_ptr<Operation> operation_;
  event::ConnectionPtr update_;
};

GZ_REGISTER_WORLD_PLUGIN(PalletGrasp)
}  // namespace gazebo
