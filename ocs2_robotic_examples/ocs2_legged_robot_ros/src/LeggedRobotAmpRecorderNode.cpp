#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_legged_robot/LeggedRobotInterface.h>
#include <ocs2_msgs/msg/mpc_observation.hpp>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using ocs2::scalar_t;
using ocs2::vector_t;

constexpr size_t kRootPositionSize = 3;
constexpr size_t kRootRotationSize = 4;
constexpr size_t kJointPositionSize = 12;
constexpr size_t kToePositionSize = 12;
constexpr size_t kRootLinearVelocitySize = 3;
constexpr size_t kRootAngularVelocitySize = 3;
constexpr size_t kJointVelocitySize = 12;
constexpr size_t kToeVelocitySize = 12;
constexpr size_t kAmpFrameSize =
    kRootPositionSize + kRootRotationSize + kJointPositionSize +
    kToePositionSize + kRootLinearVelocitySize + kRootAngularVelocitySize +
    kJointVelocitySize + kToeVelocitySize;
constexpr std::array<size_t, 4> kLegOrder{0, 2, 1, 3};

class AmpRecorderNode final : public rclcpp::Node {
 public:
  AmpRecorderNode()
      : Node("legged_robot_amp_recorder",
             rclcpp::NodeOptions()
                 .allow_undeclared_parameters(true)
                 .automatically_declare_parameters_from_overrides(true)) {
    const auto taskFile = get_parameter("taskFile").as_string();
    const auto urdfFile = get_parameter("urdfFile").as_string();
    const auto referenceFile = get_parameter("referenceFile").as_string();
    outputFile_ = declareOrGet<std::string>(
        "output_file", "datasets/x30_motion/x30_motion.txt");
    frameDuration_ = declareOrGet<double>("frame_duration", 1.0 / 24.0);
    autosaveInterval_ = declareOrGet<double>("autosave_interval", 2.0);
    recording_ = declareOrGet<bool>("auto_start", true);

    interface_ = std::make_unique<ocs2::legged_robot::LeggedRobotInterface>(
        taskFile, urdfFile, referenceFile);
    const auto& info = interface_->getCentroidalModelInfo();
    if (info.actuatedDofNum != kJointPositionSize ||
        interface_->modelSettings().contactNames3DoF.size() * 3 !=
            kToePositionSize) {
      throw std::runtime_error(
          "AMP recorder requires a 12-DoF quadruped with four 3-DoF feet.");
    }
    mapping_ =
        std::make_unique<ocs2::CentroidalModelPinocchioMapping>(info);
    mapping_->setPinocchioInterface(interface_->getPinocchioInterface());
    conversions_ = std::make_unique<ocs2::CentroidalModelRbdConversions>(
        interface_->getPinocchioInterface(), info);
    endEffectorKinematics_ =
        std::make_unique<ocs2::PinocchioEndEffectorKinematics>(
            interface_->getPinocchioInterface(), *mapping_,
            interface_->modelSettings().contactNames3DoF);
    endEffectorKinematics_->setPinocchioInterface(
        interface_->getPinocchioInterface());

    observationSubscription_ =
        create_subscription<ocs2_msgs::msg::MpcObservation>(
            "legged_robot_mpc_observation", rclcpp::SensorDataQoS(),
            [this](const ocs2_msgs::msg::MpcObservation::ConstSharedPtr msg) {
              record(ocs2::ros_msg_conversions::readObservationMsg(*msg));
            });
    startService_ = create_service<std_srvs::srv::Trigger>(
        "~/start",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(mutex_);
          frames_.clear();
          lastSampleTime_ = -1.0;
          recording_ = true;
          response->success = true;
          response->message = "AMP recording started";
        });
    stopService_ = create_service<std_srvs::srv::Trigger>(
        "~/stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(mutex_);
          recording_ = false;
          response->success = writeFileLocked();
          response->message =
              response->success ? "AMP dataset written to " + outputFile_
                                : "Failed to write AMP dataset";
        });
    if (autosaveInterval_ > 0.0) {
      autosaveTimer_ = create_wall_timer(
          std::chrono::duration<double>(autosaveInterval_), [this]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (recording_ && !frames_.empty()) {
              writeFileLocked();
            }
          });
    }

    RCLCPP_INFO(get_logger(),
                "AMP recorder ready: output=%s, frame_duration=%.9f, "
                "autosave_interval=%.3f, auto_start=%s",
                outputFile_.c_str(), frameDuration_,
                autosaveInterval_,
                recording_ ? "true" : "false");
    RCLCPP_INFO(
        get_logger(),
        "AMP frame: 61 values = root_pos[0:3], root_quat_xyzw[3:7], "
        "joint_pos[7:19], toe_pos_base[19:31], root_linear_vel[31:34], "
        "root_angular_vel[34:37], joint_vel[37:49], toe_vel_base[49:61].");
    RCLCPP_INFO(get_logger(), "Joint and toe output order: LF, LH, RF, RH.");
  }

  ~AmpRecorderNode() override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frames_.empty()) {
      writeFileLocked();
    }
  }

 private:
  template <typename T>
  T declareOrGet(const std::string& name, const T& defaultValue) {
    if (has_parameter(name)) {
      return get_parameter(name).get_value<T>();
    }
    return declare_parameter<T>(name, defaultValue);
  }

  void record(const ocs2::SystemObservation& observation) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recording_ ||
        (lastSampleTime_ >= 0.0 &&
         observation.time - lastSampleTime_ + 1e-9 < frameDuration_)) {
      return;
    }

    const auto& info = interface_->getCentroidalModelInfo();
    if (observation.state.size() != static_cast<Eigen::Index>(info.stateDim) ||
        observation.input.size() != static_cast<Eigen::Index>(info.inputDim)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Ignoring observation with unexpected dimensions.");
      return;
    }

    auto& pinocchioInterface = interface_->getPinocchioInterface();
    const vector_t q = mapping_->getPinocchioJointPosition(observation.state);
    ocs2::updateCentroidalDynamics(pinocchioInterface, info, q);
    const vector_t v =
        mapping_->getPinocchioJointVelocity(observation.state, observation.input);
    pinocchio::forwardKinematics(pinocchioInterface.getModel(),
                                pinocchioInterface.getData(), q, v);
    pinocchio::updateFramePlacements(pinocchioInterface.getModel(),
                                     pinocchioInterface.getData());

    const auto feetPositions =
        endEffectorKinematics_->getPosition(observation.state);
    const auto feetVelocities =
        endEffectorKinematics_->getVelocity(observation.state,
                                            observation.input);
    const vector_t rbdState = conversions_->computeRbdStateFromCentroidalModel(
        observation.state, observation.input);

    const Eigen::Vector3d eulerZyx = rbdState.head<3>();
    const Eigen::Quaterniond quaternion =
        Eigen::AngleAxisd(eulerZyx.x(), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(eulerZyx.y(), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(eulerZyx.z(), Eigen::Vector3d::UnitX());
    const Eigen::Matrix3d worldToBase =
        quaternion.toRotationMatrix().transpose();
    const Eigen::Vector3d rootPosition = rbdState.segment<3>(3);
    const Eigen::Index nq = info.generalizedCoordinatesNum;
    const Eigen::Vector3d rootAngularVelocity = rbdState.segment<3>(nq);
    const Eigen::Vector3d rootLinearVelocity = rbdState.segment<3>(nq + 3);

    std::vector<double> frame;
    frame.reserve(kAmpFrameSize);
    append(frame, rootPosition);
    frame.insert(frame.end(), {quaternion.x(), quaternion.y(), quaternion.z(),
                               quaternion.w()});
    const auto jointPositions = rbdState.segment(6, info.actuatedDofNum);
    for (const size_t legIndex : kLegOrder) {
      append(frame, jointPositions.segment<3>(3 * legIndex));
    }
    for (const size_t legIndex : kLegOrder) {
      append(frame,
             worldToBase * (feetPositions[legIndex] - rootPosition));
    }
    append(frame, rootLinearVelocity);
    append(frame, rootAngularVelocity);
    const auto jointVelocities = rbdState.tail(info.actuatedDofNum);
    for (const size_t legIndex : kLegOrder) {
      append(frame, jointVelocities.segment<3>(3 * legIndex));
    }
    for (const size_t legIndex : kLegOrder) {
      const Eigen::Vector3d relativePosition =
          feetPositions[legIndex] - rootPosition;
      const Eigen::Vector3d relativeVelocity =
          feetVelocities[legIndex] - rootLinearVelocity -
          rootAngularVelocity.cross(relativePosition);
      append(frame, worldToBase * relativeVelocity);
    }

    if (frame.size() != kAmpFrameSize) {
      RCLCPP_ERROR(get_logger(), "AMP frame has %zu values instead of %zu.",
                   frame.size(), kAmpFrameSize);
      return;
    }
    frames_.push_back(std::move(frame));
    lastSampleTime_ = observation.time;
  }

  template <typename Derived>
  static void append(std::vector<double>& target,
                     const Eigen::MatrixBase<Derived>& values) {
    for (Eigen::Index i = 0; i < values.size(); ++i) {
      target.push_back(values(i));
    }
  }

  bool writeFileLocked() {
    if (frames_.empty()) {
      RCLCPP_WARN(get_logger(), "No AMP frames were recorded.");
      return false;
    }
    const std::filesystem::path path(outputFile_);
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream output(path);
    if (!output) {
      RCLCPP_ERROR(get_logger(), "Cannot open AMP output file: %s",
                   outputFile_.c_str());
      return false;
    }

    output << "{\n"
           << "\"LoopMode\": \"Wrap\",\n"
           << "\"FrameDuration\": " << std::setprecision(17) << frameDuration_
           << ",\n"
           << "\"EnableCycleOffsetPosition\": true,\n"
           << "\"EnableCycleOffsetRotation\": true,\n"
           << "\"MotionWeight\": 1,\n\n"
           << "\"Frames\":\n[\n";
    output << std::fixed << std::setprecision(5);
    for (size_t row = 0; row < frames_.size(); ++row) {
      output << "  [";
      for (size_t column = 0; column < frames_[row].size(); ++column) {
        if (column > 0) {
          output << ", ";
        }
        output << frames_[row][column];
      }
      output << "]" << (row + 1 == frames_.size() ? "\n" : ",\n");
    }
    output << "]\n}\n";
    RCLCPP_INFO(get_logger(), "Wrote %zu AMP frames to %s", frames_.size(),
                outputFile_.c_str());
    return true;
  }

  std::unique_ptr<ocs2::legged_robot::LeggedRobotInterface> interface_;
  std::unique_ptr<ocs2::CentroidalModelPinocchioMapping> mapping_;
  std::unique_ptr<ocs2::CentroidalModelRbdConversions> conversions_;
  std::unique_ptr<ocs2::PinocchioEndEffectorKinematics>
      endEffectorKinematics_;
  rclcpp::Subscription<ocs2_msgs::msg::MpcObservation>::SharedPtr
      observationSubscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr startService_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stopService_;
  rclcpp::TimerBase::SharedPtr autosaveTimer_;
  std::mutex mutex_;
  std::vector<std::vector<double>> frames_;
  std::string outputFile_;
  double frameDuration_ = 1.0 / 24.0;
  double autosaveInterval_ = 2.0;
  double lastSampleTime_ = -1.0;
  bool recording_ = true;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AmpRecorderNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
