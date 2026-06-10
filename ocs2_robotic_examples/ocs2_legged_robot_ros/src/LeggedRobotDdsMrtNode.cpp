#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <custom_msgs/msg/to_sim_msg.hpp>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_legged_robot/LeggedRobotInterface.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "bitbot_kernel/kernel/kernel_dds_pub_base.h"
#include "bitbot_kernel/kernel/kernel_dds_pub_tpl.hpp"
#include "bitbot_kernel/kernel/kernel_dds_sub_base.h"
#include "bitbot_kernel/kernel/kernel_dds_sub_tpl.hpp"
#include "robotdds/RobotData.h"
#include "robotdds/RobotDataPubSubTypes.h"
#include "robotdds/RobotRecvData.h"
#include "robotdds/RobotRecvDataPubSubTypes.h"

using namespace std::chrono_literals;

namespace {

class DdsTransport;
DdsTransport* gDdsTransport = nullptr;

}  // namespace

namespace msgproc {

class Ocs2RobotDataProcessor
    : public bitbot::ProcDataAdaptor<Ocs2RobotDataProcessor, RobotData> {
 public:
  ResCodeEnumType Proc(RobotData&& data, const void*);
};

}  // namespace msgproc

namespace {

constexpr size_t kJointCount = 12;

// DDS/MuJoCo order: FL, FR, RL, RR. OCS2 order: LF, LH, RF, RH.
constexpr std::array<size_t, kJointCount> kDdsToOcs2JointIndex = {
    0, 1, 2, 6, 7, 8, 3, 4, 5, 9, 10, 11};

// The active MuJoCo sr02 model uses the opposite HFE axis direction from the
// SR01 OCS2 URDF. This sign is applied in both state and command directions.
constexpr std::array<double, kJointCount> kMujocoToOcs2JointSign = {
    1.0, -1.0, 1.0, 1.0, -1.0, 1.0,
    1.0, -1.0, 1.0, 1.0, -1.0, 1.0};

constexpr std::array<const char*, kJointCount> kMujocoJointNames = {
    "FL_hip_joint",   "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint",   "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint",   "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint",   "RR_thigh_joint", "RR_calf_joint"};

class DdsTransport {
 public:
  DdsTransport() {
    gDdsTransport = this;

    bitbot::BackSubscriberInitParam subscriberParams;
    subscriberParams.participantName = "Participant_Ocs2Mrt";
    subscriberParams.topicName = "RobotDataTopic";
    subscriberParams.typeName = "RobotData";
    eprosima::fastdds::dds::DataReaderQos readerQos =
        eprosima::fastdds::dds::DATAREADER_QOS_DEFAULT;
    readerQos.reliability().kind =
        eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
    readerQos.history().kind =
        eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
    readerQos.history().depth = 1;
    subscriberParams.subQos.rq = &readerQos;

    auto readerWorker = std::make_shared<
        bitbot::ReadWorkerTpl<RobotData, msgproc::Ocs2RobotDataProcessor>>(64);
    auto listener = std::make_shared<bitbot::BackSubListener>(readerWorker);
    subscriber_ = std::make_shared<bitbot::BackSubscriber>(
        15, new RobotDataPubSubType, readerWorker, listener);
    subscriber_->InitParam(&subscriberParams);
    subscriber_->Startup();

    bitbot::BackPublisherInitParam publisherParams;
    publisherParams.participantName = "Participant_Ocs2Mrt";
    publisherParams.topicName = "RobotControlCommandTopic";
    publisherParams.typeName = "RobotControlCommand";
    eprosima::fastdds::dds::DataWriterQos writerQos =
        eprosima::fastdds::dds::DATAWRITER_QOS_DEFAULT;
    writerQos.reliability().kind =
        eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
    writerQos.history().kind =
        eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
    writerQos.history().depth = 1;
    publisherParams.pubQos.wq = &writerQos;

    std::shared_ptr<bitbot::IWriteWorker> writerWorker =
        std::make_shared<bitbot::WriteWorkerTpl<RobotControlCommand>>(64);
    publisher_ = std::make_shared<bitbot::BackPublisher>(
        25, new RobotControlCommandPubSubType, writerWorker, nullptr);
    publisher_->InitParam(&publisherParams);
    publisher_->Startup();
  }

  ~DdsTransport() {
    gDdsTransport = nullptr;
    if (subscriber_) {
      subscriber_->Stop();
    }
    if (publisher_) {
      publisher_->Stop();
    }
  }

  void receive(RobotData&& data) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    latestData_ = std::move(data);
    latestReceiveTime_ = std::chrono::steady_clock::now();
    hasData_ = true;
  }

  bool getLatest(RobotData& data, std::chrono::milliseconds& age) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (!hasData_) {
      return false;
    }
    data = latestData_;
    age = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - latestReceiveTime_);
    return true;
  }

  void publish(RobotControlCommand&& command) {
    std::lock_guard<std::mutex> lock(publishMutex_);
    if (publisher_) {
      publisher_->PushData(std::move(command));
    }
  }

 private:
  mutable std::mutex dataMutex_;
  RobotData latestData_;
  std::chrono::steady_clock::time_point latestReceiveTime_;
  bool hasData_ = false;
  std::mutex publishMutex_;
  std::shared_ptr<bitbot::BackSubscriber> subscriber_;
  std::shared_ptr<bitbot::BackPublisher> publisher_;
};

uint64_t timestampMicros() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

Eigen::Vector3d quaternionToEulerZyx(const Eigen::Quaterniond& quaternion) {
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  const double pitch =
      std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
  return {yaw, pitch, roll};
}

template <typename T>
T getOrDeclareParameter(const rclcpp::Node::SharedPtr& node,
                        const std::string& name, const T& defaultValue) {
  if (!node->has_parameter(name)) {
    return node->declare_parameter<T>(name, defaultValue);
  }
  return node->get_parameter(name).get_value<T>();
}

}  // namespace

namespace msgproc {

ResCodeEnumType Ocs2RobotDataProcessor::Proc(RobotData&& data, const void*) {
  if (gDdsTransport != nullptr) {
    gDdsTransport->receive(std::move(data));
  }
  return RC_Ok;
}

}  // namespace msgproc

namespace {

class LeggedRobotDdsMrtNode {
  struct InitialJointError {
    size_t ddsIndex = 0;
    double current = 0.0;
    double target = 0.0;
    double magnitude = 0.0;
  };

 public:
  LeggedRobotDdsMrtNode(const rclcpp::Node::SharedPtr& node,
                        ocs2::legged_robot::LeggedRobotInterface& interface,
                        ocs2::MRT_ROS_Interface& mrt)
      : node_(node),
        interface_(interface),
        mrt_(mrt),
        modelInfo_(interface.getCentroidalModelInfo()),
        initialState_(interface.getInitialState()),
        lastInput_(ocs2::vector_t::Zero(modelInfo_.inputDim)),
        rbdConversions_(interface.getPinocchioInterface(), modelInfo_),
        measuredRbdState_(
            ocs2::vector_t::Zero(2 * modelInfo_.generalizedCoordinatesNum)) {
    kp_ = getOrDeclareParameter(node_, "dds_pd.kp", 25.0);
    kd_ = getOrDeclareParameter(node_, "dds_pd.kd", 1.0);
    torqueLimit_ = getOrDeclareParameter(node_, "dds_pd.torque_limit", 60.0);
    resetKp_ = getOrDeclareParameter(node_, "reset_pd.kp", 1000.0);
    resetKd_ = getOrDeclareParameter(node_, "reset_pd.kd", 3.0);
    resetTorqueLimit_ =
        getOrDeclareParameter(node_, "reset_pd.torque_limit", 120.0);
    staleTimeoutMs_ = getOrDeclareParameter(node_, "dds_state_timeout_ms", 100);
    resetSettleMs_ = getOrDeclareParameter(node_, "reset_settle_ms", 200);
    resetHoldMs_ = getOrDeclareParameter(node_, "reset_hold_ms", 0);
    enableJointTolerance_ =
        getOrDeclareParameter(node_, "enable_joint_tolerance", 0.20);
    baseStateTimeoutMs_ =
        getOrDeclareParameter(node_, "base_state_timeout_ms", 100);
    maxBaseTilt_ = getOrDeclareParameter(node_, "safety.max_base_tilt", 0.65);
    minBaseHeight_ =
        getOrDeclareParameter(node_, "safety.min_base_height", 0.20);
    maxBaseHeight_ =
        getOrDeclareParameter(node_, "safety.max_base_height", 0.90);
    maxJointPositionStep_ =
        getOrDeclareParameter(node_, "safety.max_joint_position_step", 0.35);
    maxJointVelocity_ =
        getOrDeclareParameter(node_, "safety.max_joint_velocity", 3.0);
    allowMpcCommands_ =
        getOrDeclareParameter(node_, "allow_mpc_commands", false);
    const bool enableCommandsRequested =
        getOrDeclareParameter(node_, "enable_commands", false);
    enableAfterResetRequested_.store(enableCommandsRequested &&
                                     allowMpcCommands_);
    commandsEnabled_.store(false);
    resetOnStart_ = getOrDeclareParameter(node_, "reset_on_start", true);
    if (enableCommandsRequested && !allowMpcCommands_) {
      RCLCPP_ERROR(node_->get_logger(),
                   "enable_commands was requested but allow_mpc_commands is "
                   "false; direct MPC output remains blocked.");
    }

    resetPublisher_ =
        node_->create_publisher<custom_msgs::msg::ToSimMsg>("simulation", 1);
    baseStateSubscription_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "mujoco_base_state", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(baseStateMutex_);
          latestBaseState_ = *message;
          latestBaseStateTime_ = std::chrono::steady_clock::now();
          hasBaseState_ = true;
        });
    resetService_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/reset",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          commandsEnabled_.store(false);
          enableAfterResetRequested_.store(false);
          publishStopCommand();
          resetRequested_.store(true);
          response->success = true;
          response->message =
              "MPC commands disabled; MuJoCo and OCS2 reset queued";
        });
    statusService_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/status",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          RobotData robotData;
          std::chrono::milliseconds ddsAge{0};
          const bool hasDdsData = dds_.getLatest(robotData, ddsAge);
          const InitialJointError jointError =
              hasDdsData ? maxInitialJointError(robotData) : InitialJointError{};

          bool hasBaseState = false;
          std::chrono::milliseconds baseAge{0};
          {
            std::lock_guard<std::mutex> lock(baseStateMutex_);
            hasBaseState = hasBaseState_;
            if (hasBaseState) {
              baseAge = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - latestBaseStateTime_);
            }
          }

          std::ostringstream message;
          message << std::boolalpha
                  << "enabled=" << commandsEnabled_.load()
                  << ", enable_pending=" << enableAfterResetRequested_.load()
                  << ", reset_hold=" << resetHoldActive_.load()
                  << ", policy_ready=" << mrt_.initialPolicyReceived()
                  << ", dds_state=" << hasDdsData
                  << ", dds_age_ms=" << ddsAge.count()
                  << ", max_joint_error=" << jointError.magnitude
                  << ", max_joint=" << kMujocoJointNames[jointError.ddsIndex]
                  << ", base_state=" << hasBaseState
                  << ", base_age_ms=" << baseAge.count()
                  << ", base_safe=" << isMpcStateSafe();
          response->success = true;
          response->message = message.str();
        });
    enableService_ = node_->create_service<std_srvs::srv::SetBool>(
        "~/enable",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
          commandsEnabled_.store(false);
          publishStopCommand();
          if (request->data) {
            if (!allowMpcCommands_) {
              enableAfterResetRequested_.store(false);
              resetRequested_.store(true);
              response->success = false;
              response->message =
                  "Direct MPC output is blocked: this DDS integration has no "
                  "full base-state estimator or WBC. Reset queued; initial "
                  "pose hold will remain active.";
              RCLCPP_ERROR(node_->get_logger(), "%s",
                           response->message.c_str());
              return;
            }
            enableAfterResetRequested_.store(true);
            resetRequested_.store(true);
          } else {
            enableAfterResetRequested_.store(false);
            resetHoldActive_.store(false);
          }
          response->success = true;
          response->message =
              request->data
                  ? "Reset queued; MPC commands will enable after pose checks"
                  : "DDS motor commands disabled";
          RCLCPP_WARN(node_->get_logger(), "%s", response->message.c_str());
        });

    observation_.state = initialState_;
    observation_.input = lastInput_;
    observation_.mode = ocs2::legged_robot::ModeNumber::STANCE;
    observation_.time = 0.0;
    startTime_ = std::chrono::steady_clock::now();
  }

  void run() {
    if (!waitForRobotData()) {
      return;
    }

    if (resetOnStart_) {
      handleReset();
    }

    const auto initialTarget = makeInitialTarget();
    mrt_.resetMpcNode(initialTarget);

    rclcpp::WallRate rate(interface_.mpcSettings().mrtDesiredFrequency_);
    while (rclcpp::ok()) {
      mrt_.spinMRT();

      if (resetRequested_.exchange(false)) {
        handleReset();
        mrt_.resetMpcNode(makeInitialTarget());
      }

      RobotData robotData;
      std::chrono::milliseconds dataAge{0};
      if (!dds_.getLatest(robotData, dataAge)) {
        rate.sleep();
        continue;
      }
      if (dataAge.count() > staleTimeoutMs_) {
        if (commandsEnabled_.exchange(false)) {
          publishStopCommand();
          RCLCPP_ERROR(node_->get_logger(),
                       "DDS command output latched off because RobotDataTopic "
                       "became stale. Re-enable it manually after recovery.");
        }
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000,
            "RobotDataTopic is stale (%ld ms); command output is suspended.",
            dataAge.count());
        rate.sleep();
        continue;
      }

      updateObservation(robotData);
      mrt_.setCurrentObservation(observation_);

      if (commandsEnabled_.load() && !isMpcStateSafe()) {
        commandsEnabled_.store(false);
        enableAfterResetRequested_.store(false);
        publishStopCommand();
        resetRequested_.store(true);
        RCLCPP_ERROR(node_->get_logger(),
                     "MPC output stopped by base-state safety limits; reset "
                     "queued.");
        rate.sleep();
        continue;
      }

      if (mrt_.updatePolicy()) {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "Received a new OCS2 policy.");
      }

      if (mrt_.initialPolicyReceived()) {
        ocs2::vector_t optimizedState;
        ocs2::vector_t optimizedInput;
        size_t plannedMode = observation_.mode;
        mrt_.evaluatePolicy(observation_.time, observation_.state,
                            optimizedState, optimizedInput, plannedMode);
        lastInput_ = optimizedInput;
        observation_.input = optimizedInput;
        observation_.mode = plannedMode;

        if (commandsEnabled_.load()) {
          publishJointPdCommand(optimizedState, optimizedInput);
        }
      }

      updateResetHoldAndEnable(robotData);
      rate.sleep();
    }

    if (commandsEnabled_.exchange(false)) {
      publishStopCommand();
    }
  }

 private:
  bool waitForRobotData() {
    RCLCPP_INFO(node_->get_logger(), "Waiting for DDS RobotDataTopic...");
    rclcpp::WallRate rate(100.0);
    RobotData data;
    std::chrono::milliseconds age{0};
    while (rclcpp::ok() && !dds_.getLatest(data, age)) {
      mrt_.spinMRT();
      rate.sleep();
    }
    if (!rclcpp::ok()) {
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "DDS RobotDataTopic received.");
    return true;
  }

  ocs2::TargetTrajectories makeInitialTarget() const {
    const ocs2::vector_t zeroInput = ocs2::vector_t::Zero(modelInfo_.inputDim);
    return ocs2::TargetTrajectories({0.0}, {initialState_}, {zeroInput});
  }

  void updateObservation(const RobotData& robotData) {
    observation_.time =
        std::chrono::duration<ocs2::scalar_t>(std::chrono::steady_clock::now() -
                                             startTime_)
            .count();

    nav_msgs::msg::Odometry baseState;
    {
      std::lock_guard<std::mutex> lock(baseStateMutex_);
      if (!hasBaseState_) {
        observation_.state = initialState_;
        return;
      }
      baseState = latestBaseState_;
    }

    const auto& orientation = baseState.pose.pose.orientation;
    Eigen::Quaterniond quaternion(orientation.w, orientation.x, orientation.y,
                                  orientation.z);
    quaternion.normalize();
    const Eigen::Vector3d eulerZyx = quaternionToEulerZyx(quaternion);
    const Eigen::Vector3d localAngularVelocity(
        baseState.twist.twist.angular.x, baseState.twist.twist.angular.y,
        baseState.twist.twist.angular.z);

    measuredRbdState_.head<3>() = eulerZyx;
    measuredRbdState_.segment<3>(3) << baseState.pose.pose.position.x,
        baseState.pose.pose.position.y, baseState.pose.pose.position.z;
    measuredRbdState_.segment<3>(modelInfo_.generalizedCoordinatesNum) =
        quaternion * localAngularVelocity;
    measuredRbdState_.segment<3>(modelInfo_.generalizedCoordinatesNum + 3)
        << baseState.twist.twist.linear.x, baseState.twist.twist.linear.y,
        baseState.twist.twist.linear.z;

    const auto& motors = robotData.motors();
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      const size_t ocs2Index = kDdsToOcs2JointIndex[ddsIndex];
      measuredRbdState_(6 + ocs2Index) =
          kMujocoToOcs2JointSign[ddsIndex] *
          motors[ddsIndex].CurrentPosition();
      measuredRbdState_(modelInfo_.generalizedCoordinatesNum + 6 + ocs2Index) =
          kMujocoToOcs2JointSign[ddsIndex] *
          motors[ddsIndex].CurrentVelocity();
    }
    observation_.state =
        rbdConversions_.computeCentroidalStateFromRbdModel(measuredRbdState_);
  }

  void publishJointPdCommand(const ocs2::vector_t& optimizedState,
                             const ocs2::vector_t& optimizedInput) {
    if (optimizedState.size() != static_cast<Eigen::Index>(modelInfo_.stateDim) ||
        optimizedInput.size() != static_cast<Eigen::Index>(modelInfo_.inputDim)) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                            "OCS2 policy dimensions do not match the model.");
      return;
    }

    const auto desiredJointAngles =
        ocs2::centroidal_model::getJointAngles(optimizedState, modelInfo_);
    const auto desiredJointVelocities =
        ocs2::centroidal_model::getJointVelocities(optimizedInput, modelInfo_);
    const auto measuredJointAngles =
        measuredRbdState_.segment(6, modelInfo_.actuatedDofNum);
    const ocs2::vector_t desiredJointAccelerations =
        ocs2::vector_t::Zero(modelInfo_.actuatedDofNum);
    const ocs2::vector_t rbdTorque =
        rbdConversions_.computeRbdTorqueFromCentroidalModel(
            optimizedState, optimizedInput, desiredJointAccelerations);
    const auto desiredJointTorques =
        rbdTorque.tail(modelInfo_.actuatedDofNum);

    if (!desiredJointAngles.allFinite() || !desiredJointVelocities.allFinite() ||
        !desiredJointTorques.allFinite()) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                            "OCS2 policy contains non-finite motor commands.");
      return;
    }

    std::array<MotorCommand, kJointCount> motors;
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      const size_t ocs2Index = kDdsToOcs2JointIndex[ddsIndex];
      const double desiredPosition =
          std::clamp(desiredJointAngles(ocs2Index),
                     measuredJointAngles(ocs2Index) - maxJointPositionStep_,
                     measuredJointAngles(ocs2Index) + maxJointPositionStep_);
      const double desiredVelocity =
          std::clamp(desiredJointVelocities(ocs2Index), -maxJointVelocity_,
                     maxJointVelocity_);
      const double desiredTorque =
          std::clamp(desiredJointTorques(ocs2Index), -torqueLimit_,
                     torqueLimit_);
      auto& motor = motors[ddsIndex];
      motor.enable(true);
      motor.mode(0);
      motor.ModelId(static_cast<uint32_t>(ddsIndex));
      motor.TargetPosition(static_cast<float>(
          kMujocoToOcs2JointSign[ddsIndex] * desiredPosition));
      motor.TargetVelocity(static_cast<float>(
          kMujocoToOcs2JointSign[ddsIndex] * desiredVelocity));
      motor.TargetCurrent(0.0F);
      motor.TargetTorque(static_cast<float>(
          kMujocoToOcs2JointSign[ddsIndex] * desiredTorque));
      motor.Kp(static_cast<float>(kp_));
      motor.Kd(static_cast<float>(kd_));
      motor.CurrentLimit(static_cast<float>(torqueLimit_));
      motor.action(0);
    }

    RobotControlCommand command;
    command.motors(std::move(motors));
    command.timestamp(timestampMicros());
    command.emergency_stop(false);
    command.power_on(true);
    dds_.publish(std::move(command));
  }

  void publishInitialHoldCommand() {
    const auto initialJointAngles =
        ocs2::centroidal_model::getJointAngles(initialState_, modelInfo_);

    std::array<MotorCommand, kJointCount> motors;
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      const size_t ocs2Index = kDdsToOcs2JointIndex[ddsIndex];
      auto& motor = motors[ddsIndex];
      motor.enable(true);
      motor.mode(0);
      motor.ModelId(static_cast<uint32_t>(ddsIndex));
      motor.TargetPosition(static_cast<float>(
          kMujocoToOcs2JointSign[ddsIndex] * initialJointAngles(ocs2Index)));
      motor.TargetVelocity(0.0F);
      motor.TargetCurrent(0.0F);
      motor.TargetTorque(0.0F);
      motor.Kp(static_cast<float>(resetKp_));
      motor.Kd(static_cast<float>(resetKd_));
      motor.CurrentLimit(static_cast<float>(resetTorqueLimit_));
      motor.action(0);
    }

    RobotControlCommand command;
    command.motors(std::move(motors));
    command.timestamp(timestampMicros());
    command.emergency_stop(false);
    command.power_on(true);
    dds_.publish(std::move(command));
  }

  InitialJointError maxInitialJointError(const RobotData& robotData) const {
    const auto initialJointAngles =
        ocs2::centroidal_model::getJointAngles(initialState_, modelInfo_);
    const auto& motors = robotData.motors();
    InitialJointError maxError;
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      const size_t ocs2Index = kDdsToOcs2JointIndex[ddsIndex];
      const double ocs2Position =
          kMujocoToOcs2JointSign[ddsIndex] *
          motors[ddsIndex].CurrentPosition();
      const double magnitude =
          std::abs(ocs2Position - initialJointAngles(ocs2Index));
      if (magnitude > maxError.magnitude) {
        maxError = {ddsIndex, ocs2Position, initialJointAngles(ocs2Index),
                    magnitude};
      }
    }
    return maxError;
  }

  bool isMpcStateSafe() const {
    nav_msgs::msg::Odometry baseState;
    std::chrono::steady_clock::time_point receiveTime;
    {
      std::lock_guard<std::mutex> lock(baseStateMutex_);
      if (!hasBaseState_) {
        return false;
      }
      baseState = latestBaseState_;
      receiveTime = latestBaseStateTime_;
    }

    const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - receiveTime);
    if (age.count() > baseStateTimeoutMs_) {
      return false;
    }

    const auto& orientation = baseState.pose.pose.orientation;
    Eigen::Quaterniond quaternion(orientation.w, orientation.x, orientation.y,
                                  orientation.z);
    if (!quaternion.coeffs().allFinite() || quaternion.norm() < 1e-6) {
      return false;
    }
    quaternion.normalize();
    const Eigen::Vector3d eulerZyx = quaternionToEulerZyx(quaternion);
    const double height = baseState.pose.pose.position.z;
    return eulerZyx.allFinite() && std::isfinite(height) &&
           std::abs(eulerZyx.y()) <= maxBaseTilt_ &&
           std::abs(eulerZyx.z()) <= maxBaseTilt_ &&
           height >= minBaseHeight_ && height <= maxBaseHeight_;
  }

  void updateResetHoldAndEnable(const RobotData& robotData) {
    if (!resetHoldActive_.load()) {
      return;
    }

    publishInitialHoldCommand();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - resetTime_);
    const InitialJointError maxError = maxInitialJointError(robotData);

    if (enableAfterResetRequested_.load()) {
      if (elapsed.count() >= resetSettleMs_ &&
          maxError.magnitude <= enableJointTolerance_ &&
          mrt_.initialPolicyReceived() && isMpcStateSafe()) {
        enableAfterResetRequested_.store(false);
        resetHoldActive_.store(false);
        commandsEnabled_.store(true);
        RCLCPP_WARN(node_->get_logger(),
                    "Reset pose verified (max joint error %.3f rad); MPC DDS "
                    "commands enabled.",
                    maxError.magnitude);
      } else {
        RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 1000,
            "Waiting to enable after reset: max joint error %.3f rad at %s "
            "(current %.3f, target %.3f), policy=%s, base=%s.",
            maxError.magnitude, kMujocoJointNames[maxError.ddsIndex],
            maxError.current, maxError.target,
            mrt_.initialPolicyReceived() ? "ready" : "waiting",
            isMpcStateSafe() ? "safe" : "waiting/unsafe");
      }
      return;
    }

    if (resetHoldMs_ > 0 && elapsed.count() >= resetHoldMs_) {
      resetHoldActive_.store(false);
      publishStopCommand();
      RCLCPP_WARN(node_->get_logger(),
                  "Reset hold finished; MPC commands remain disabled.");
    }
  }

  void publishStopCommand() {
    std::array<MotorCommand, kJointCount> motors;
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      auto& motor = motors[ddsIndex];
      motor.enable(true);
      motor.mode(0);
      motor.ModelId(static_cast<uint32_t>(ddsIndex));
      motor.TargetPosition(0.0F);
      motor.TargetVelocity(0.0F);
      motor.TargetCurrent(0.0F);
      motor.TargetTorque(0.0F);
      motor.Kp(0.0F);
      motor.Kd(0.0F);
      motor.CurrentLimit(static_cast<float>(torqueLimit_));
      motor.action(0);
    }

    RobotControlCommand command;
    command.motors(std::move(motors));
    command.timestamp(timestampMicros());
    command.emergency_stop(true);
    command.power_on(false);
    dds_.publish(std::move(command));
  }

  void handleReset() {
    publishStopCommand();

    custom_msgs::msg::ToSimMsg message;
    message.start_simulation = true;
    message.actuators_name.reserve(kJointCount);
    message.initial_joint_positions.reserve(kJointCount);

    const auto initialJointAngles =
        ocs2::centroidal_model::getJointAngles(initialState_, modelInfo_);
    for (size_t ddsIndex = 0; ddsIndex < kJointCount; ++ddsIndex) {
      message.actuators_name.emplace_back(kMujocoJointNames[ddsIndex]);
      message.initial_joint_positions.push_back(
          kMujocoToOcs2JointSign[ddsIndex] *
          initialJointAngles(kDdsToOcs2JointIndex[ddsIndex]));
    }

    const auto discoveryDeadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (rclcpp::ok() && resetPublisher_->get_subscription_count() == 0 &&
           std::chrono::steady_clock::now() < discoveryDeadline) {
      std::this_thread::sleep_for(20ms);
    }
    if (resetPublisher_->get_subscription_count() == 0) {
      RCLCPP_ERROR(node_->get_logger(),
                   "No ROS2 subscriber on simulation reset topic; reset may "
                   "not reach MuJoCo.");
    }
    for (int repeat = 0; repeat < 3; ++repeat) {
      resetPublisher_->publish(message);
      std::this_thread::sleep_for(20ms);
    }

    observation_.state = initialState_;
    observation_.input.setZero(modelInfo_.inputDim);
    observation_.mode = ocs2::legged_robot::ModeNumber::STANCE;
    observation_.time = 0.0;
    lastInput_.setZero(modelInfo_.inputDim);
    startTime_ = std::chrono::steady_clock::now();
    resetTime_ = startTime_;
    resetHoldActive_.store(true);
    publishInitialHoldCommand();
    RCLCPP_WARN(
        node_->get_logger(),
        "Reset published three times; holding the converted initial joint pose.");
  }

  rclcpp::Node::SharedPtr node_;
  ocs2::legged_robot::LeggedRobotInterface& interface_;
  ocs2::MRT_ROS_Interface& mrt_;
  const ocs2::CentroidalModelInfo& modelInfo_;
  const ocs2::vector_t initialState_;
  ocs2::vector_t lastInput_;
  ocs2::SystemObservation observation_;
  ocs2::CentroidalModelRbdConversions rbdConversions_;
  ocs2::vector_t measuredRbdState_;
  DdsTransport dds_;

  rclcpp::Publisher<custom_msgs::msg::ToSimMsg>::SharedPtr resetPublisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      baseStateSubscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetService_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr statusService_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enableService_;
  mutable std::mutex baseStateMutex_;
  nav_msgs::msg::Odometry latestBaseState_;
  std::chrono::steady_clock::time_point latestBaseStateTime_;
  bool hasBaseState_ = false;
  std::atomic_bool resetRequested_{false};
  std::atomic_bool commandsEnabled_{false};
  std::atomic_bool enableAfterResetRequested_{false};
  std::chrono::steady_clock::time_point startTime_;
  std::chrono::steady_clock::time_point resetTime_;

  double kp_ = 25.0;
  double kd_ = 1.0;
  double torqueLimit_ = 60.0;
  double resetKp_ = 1000.0;
  double resetKd_ = 3.0;
  double resetTorqueLimit_ = 120.0;
  double enableJointTolerance_ = 0.20;
  double maxBaseTilt_ = 0.65;
  double minBaseHeight_ = 0.20;
  double maxBaseHeight_ = 0.90;
  double maxJointPositionStep_ = 0.35;
  double maxJointVelocity_ = 3.0;
  int staleTimeoutMs_ = 100;
  int baseStateTimeoutMs_ = 100;
  int resetSettleMs_ = 200;
  int resetHoldMs_ = 0;
  bool resetOnStart_ = true;
  bool allowMpcCommands_ = false;
  std::atomic_bool resetHoldActive_{false};
};

}  // namespace

int main(int argc, char** argv) {
  const std::string robotName = "legged_robot";
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared(
      robotName + "_dds_mrt",
      rclcpp::NodeOptions()
          .allow_undeclared_parameters(true)
          .automatically_declare_parameters_from_overrides(true));

  const std::string taskFile = node->get_parameter("taskFile").as_string();
  const std::string urdfFile = node->get_parameter("urdfFile").as_string();
  const std::string referenceFile =
      node->get_parameter("referenceFile").as_string();

  ocs2::legged_robot::LeggedRobotInterface interface(taskFile, urdfFile,
                                                     referenceFile);
  ocs2::MRT_ROS_Interface mrt(robotName);
  mrt.launchNodes(node);

  RCLCPP_WARN(
      node->get_logger(),
      "DDS MRT bridge uses MuJoCo base state and OCS2 inverse-dynamics torque "
      "feedforward. Direct MPC command output remains blocked by default; "
      "enable it only after reset and state checks pass.");

  LeggedRobotDdsMrtNode bridge(node, interface, mrt);
  bridge.run();

  rclcpp::shutdown();
  return 0;
}
