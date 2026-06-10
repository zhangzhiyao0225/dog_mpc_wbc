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

using ocs2::vector_t;

constexpr size_t kLegCount = 4;
constexpr size_t kJointCount = 12;
constexpr std::array<const char*, kLegCount> kLegNames{"FL", "FR", "RL", "RR"};
constexpr std::array<const char*, 3> kJointNames{"hip", "thigh", "calf"};

struct Frame {
  Eigen::Vector3d rootPositionWorld;
  Eigen::Quaterniond rootQuaternion;
  Eigen::Vector3d rootLinearVelocityBase;
  Eigen::Vector3d rootAngularVelocityBase;
  std::array<Eigen::Vector3d, kLegCount> footPositionBase;
  std::array<Eigen::Vector3d, kLegCount> footVelocityBase;
  std::array<double, kJointCount> jointPosition{};
  std::array<double, kJointCount> jointVelocity{};
};

class YamlRecorderNode final : public rclcpp::Node {
 public:
  YamlRecorderNode()
      : Node("legged_robot_yaml_recorder",
             rclcpp::NodeOptions()
                 .allow_undeclared_parameters(true)
                 .automatically_declare_parameters_from_overrides(true)) {
    const auto taskFile = get_parameter("taskFile").as_string();
    const auto urdfFile = get_parameter("urdfFile").as_string();
    const auto referenceFile = get_parameter("referenceFile").as_string();
    outputFile_ = declareOrGet<std::string>(
        "output_file", "datasets/x30_motion/x30_motion.yaml");
    frameDuration_ = declareOrGet<double>("frame_duration", 0.005);
    autosaveInterval_ = declareOrGet<double>("autosave_interval", 2.0);
    weight_ = declareOrGet<double>("weight", 1.0);
    recording_ = declareOrGet<bool>("auto_start", true);

    interface_ = std::make_unique<ocs2::legged_robot::LeggedRobotInterface>(
        taskFile, urdfFile, referenceFile);
    const auto& info = interface_->getCentroidalModelInfo();
    if (info.actuatedDofNum != kJointCount ||
        interface_->modelSettings().contactNames3DoF.size() != kLegCount) {
      throw std::runtime_error(
          "YAML recorder requires a 12-DoF quadruped with four feet.");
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
          response->message = "YAML recording started";
        });
    stopService_ = create_service<std_srvs::srv::Trigger>(
        "~/stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(mutex_);
          recording_ = false;
          response->success = writeFileLocked();
          response->message =
              response->success ? "YAML dataset written to " + outputFile_
                                : "Failed to write YAML dataset";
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
                "YAML recorder ready: output=%s, dt=%.9f (%.1f Hz), "
                "auto_start=%s",
                outputFile_.c_str(), frameDuration_, 1.0 / frameDuration_,
                recording_ ? "true" : "false");
  }

  ~YamlRecorderNode() override {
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
    const Eigen::Vector3d rootAngularVelocityWorld = rbdState.segment<3>(nq);
    const Eigen::Vector3d rootLinearVelocityWorld =
        rbdState.segment<3>(nq + 3);

    Frame frame;
    frame.rootPositionWorld = rootPosition;
    frame.rootQuaternion = quaternion;
    frame.rootLinearVelocityBase = worldToBase * rootLinearVelocityWorld;
    frame.rootAngularVelocityBase = worldToBase * rootAngularVelocityWorld;
    const auto jointPositions = rbdState.segment(6, info.actuatedDofNum);
    const auto jointVelocities = rbdState.tail(info.actuatedDofNum);
    for (size_t i = 0; i < kJointCount; ++i) {
      frame.jointPosition[i] = jointPositions(i);
      frame.jointVelocity[i] = jointVelocities(i);
    }
    for (size_t i = 0; i < kLegCount; ++i) {
      const Eigen::Vector3d relativePosition = feetPositions[i] - rootPosition;
      const Eigen::Vector3d relativeVelocity =
          feetVelocities[i] - rootLinearVelocityWorld -
          rootAngularVelocityWorld.cross(relativePosition);
      frame.footPositionBase[i] = worldToBase * relativePosition;
      frame.footVelocityBase[i] = worldToBase * relativeVelocity;
    }
    frames_.push_back(std::move(frame));
    lastSampleTime_ = observation.time;
  }

  template <typename Getter>
  void writeVectorSeries(std::ostream& output, const std::string& name,
                         Getter getter) const {
    output << name << ":\n";
    for (const auto& frame : frames_) {
      const Eigen::Vector3d value = getter(frame);
      output << "  - [" << value.x() << ", " << value.y() << ", "
             << value.z() << "]\n";
    }
  }

  template <typename Getter>
  void writeScalarSeries(std::ostream& output, const std::string& name,
                         Getter getter) const {
    output << name << ":\n";
    for (const auto& frame : frames_) {
      output << "  - " << getter(frame) << "\n";
    }
  }

  bool writeFileLocked() {
    if (frames_.empty()) {
      RCLCPP_WARN(get_logger(), "No YAML frames were recorded.");
      return false;
    }
    const std::filesystem::path path(outputFile_);
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream output(path);
    if (!output) {
      RCLCPP_ERROR(get_logger(), "Cannot open YAML output file: %s",
                   outputFile_.c_str());
      return false;
    }
    output << std::setprecision(17);
    output << "dt: " << frameDuration_ << "\n"
           << "weight: " << weight_ << "\n"
           << "length: " << frames_.size() << "\n";
    writeVectorSeries(output, "root_position_world",
                      [](const Frame& f) { return f.rootPositionWorld; });
    output << "root_quaternion_wxyz:\n";
    for (const auto& frame : frames_) {
      output << "  - [" << frame.rootQuaternion.w() << ", "
             << frame.rootQuaternion.x() << ", " << frame.rootQuaternion.y()
             << ", " << frame.rootQuaternion.z() << "]\n";
    }
    writeVectorSeries(output, "root_linear_velocity_base",
                      [](const Frame& f) { return f.rootLinearVelocityBase; });
    writeVectorSeries(output, "root_angular_velocity_base",
                      [](const Frame& f) { return f.rootAngularVelocityBase; });
    for (size_t leg = 0; leg < kLegCount; ++leg) {
      writeVectorSeries(output, std::string(kLegNames[leg]) + "_foot_position_base",
                        [leg](const Frame& f) {
                          return f.footPositionBase[leg];
                        });
    }
    for (size_t leg = 0; leg < kLegCount; ++leg) {
      writeVectorSeries(output, std::string(kLegNames[leg]) + "_foot_velocity_base",
                        [leg](const Frame& f) {
                          return f.footVelocityBase[leg];
                        });
    }
    for (size_t joint = 0; joint < kJointCount; ++joint) {
      const size_t leg = joint / 3;
      const size_t type = joint % 3;
      writeScalarSeries(
          output, std::string(kLegNames[leg]) + "_" + kJointNames[type] +
                      "_joint_q",
          [joint](const Frame& f) { return f.jointPosition[joint]; });
    }
    for (size_t joint = 0; joint < kJointCount; ++joint) {
      const size_t leg = joint / 3;
      const size_t type = joint % 3;
      writeScalarSeries(
          output, std::string(kLegNames[leg]) + "_" + kJointNames[type] +
                      "_joint_dq",
          [joint](const Frame& f) { return f.jointVelocity[joint]; });
    }
    RCLCPP_INFO(get_logger(), "Wrote %zu YAML frames to %s", frames_.size(),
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
  std::vector<Frame> frames_;
  std::string outputFile_;
  double frameDuration_ = 0.005;
  double autosaveInterval_ = 2.0;
  double weight_ = 1.0;
  double lastSampleTime_ = -1.0;
  bool recording_ = true;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<YamlRecorderNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
