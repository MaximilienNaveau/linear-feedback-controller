#include <algorithm>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "linear_feedback_controller/linear_feedback_controller_ros.hpp"
#include "linear_feedback_controller_msgs/eigen_conversions.hpp"
#include "rclcpp/rclcpp.hpp"
#include "utils/lf_controller.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::LoanedCommandInterface;
using linear_feedback_controller::LinearFeedbackControllerRos;
using linear_feedback_controller_msgs::Eigen::Control;
using linear_feedback_controller_msgs::Eigen::Sensor;
using tests::utils::ExpectedLFControlFrom;
using tests::utils::MakeValidRandomControlFor;
using tests::utils::MakeValidRandomSensorFor;

namespace {

constexpr char kUrdf[] = R"(
<robot name="two_joints">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="100" velocity="100" lower="-3" upper="3"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="100" velocity="100" lower="-3" upper="3"/>
  </joint>
</robot>
)";

/// Exposes what the tests read.
struct Lfc : LinearFeedbackControllerRos {
  using LinearFeedbackControllerRos::control_subscriber_;
  using LinearFeedbackControllerRos::control_subscription_callback;
  using LinearFeedbackControllerRos::lfc_;
  using LinearFeedbackControllerRos::output_joint_effort_;
  using LinearFeedbackControllerRos::sensor_publisher_;
};

// Exported reference interfaces: values (humble) or shared pointers (jazzy).
[[maybe_unused]] CommandInterface& Ref(CommandInterface& c) { return c; }
[[maybe_unused]] CommandInterface& Ref(
    const std::shared_ptr<CommandInterface>& c) {
  return *c;
}

/// One configured and activated LFC, its exported references and the command
/// interfaces it writes.
struct Instance {
  std::deque<double> efforts;
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
  std::vector<CommandInterface::SharedPtr> commands;
#else  // humble version
  std::deque<CommandInterface> commands;
#endif
  std::shared_ptr<Lfc> lfc = std::make_shared<Lfc>();
  decltype(std::declval<Lfc&>().export_reference_interfaces()) references;

  Instance(const std::string& name, bool free_flyer, bool chained_control) {
    const std::vector<std::string> joints = {"joint1", "joint2"};
    auto options = rclcpp::NodeOptions().parameter_overrides({
        {"moving_joint_names", joints},
        {"joint1.p", 10.0},
        {"joint1.d", 1.0},
        {"joint2.p", 20.0},
        {"joint2.d", 2.0},
        {"chainable_controller.command_interfaces",
         std::vector<std::string>{"joint1/effort", "joint2/effort"}},
        {"robot_has_free_flyer", free_flyer},
        {"remove_gravity_compensation_effort", false},
        {"pd_to_lf_transition_duration", 0.0},
        {"joint_velocity_filter_coefficient", 1.0},
        {"chained_control", chained_control},
    });
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = name;
    params.node_options = options;
    EXPECT_EQ(lfc->init(params), controller_interface::return_type::OK);
#else  // humble version
    EXPECT_EQ(lfc->init(name, "", options),
              controller_interface::return_type::OK);
#endif
    references = lfc->export_reference_interfaces();

    std::vector<LoanedCommandInterface> loaned;
    for (const auto& joint : joints) {
      efforts.push_back(0.0);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
      hardware_interface::InterfaceInfo info;
      info.name = "effort";
      info.data_type = "double";
      commands.push_back(std::make_shared<CommandInterface>(
          hardware_interface::InterfaceDescription(joint, info)));
      loaned.emplace_back(commands.back(), nullptr);
#else  // humble version
      commands.emplace_back(joint, "effort", &efforts.back());
      loaned.emplace_back(commands.back());
#endif
    }
    lfc->assign_interfaces(std::move(loaned), {});
    EXPECT_EQ(lfc->on_activate(rclcpp_lifecycle::State()),
              controller_interface::CallbackReturn::SUCCESS);
  }

  std::vector<std::string> ReferenceNames() {
    std::vector<std::string> names;
    for (auto& r : references) names.push_back(Ref(r).get_interface_name());
    return names;
  }

  /// Write @p values into the references, in order.
  void Write(const std::vector<double>& values) {
    EXPECT_EQ(values.size(), references.size());
    for (size_t i = 0; i < std::min(values.size(), references.size()); ++i) {
      (void)Ref(references[i]).set_value(values[i]);
    }
  }

  Eigen::VectorXd Update(double seconds) {
    EXPECT_EQ(lfc->update_and_write_commands(
                  rclcpp::Time(static_cast<int64_t>(seconds * 1e9)),
                  rclcpp::Duration::from_seconds(0.001)),
              controller_interface::return_type::OK);
    return lfc->output_joint_effort_;
  }
};

void Append(std::vector<double>& out,
            const Eigen::Ref<const Eigen::VectorXd>& v) {
  out.insert(out.end(), v.data(), v.data() + v.size());
}

/// The state in LFC's state reference layout.
std::vector<double> StateValues(const Sensor& s, bool free_flyer) {
  std::vector<double> out;
  if (free_flyer) Append(out, s.base_pose);
  Append(out, s.joint_state.position);
  if (free_flyer) Append(out, s.base_twist);
  Append(out, s.joint_state.velocity);
  Append(out, s.joint_state.effort);
  return out;
}

/// The control in LFC's chained control reference layout.
std::vector<double> ControlValues(const Control& c, bool free_flyer,
                                  double stamp) {
  std::vector<double> out;
  Append(out, c.feedforward);
  const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
      gain = c.feedback_gain;
  out.insert(out.end(), gain.data(), gain.data() + gain.size());
  const auto x0 = StateValues(c.initial_state, free_flyer);
  out.insert(out.end(), x0.begin(), x0.end());
  out.push_back(stamp);
  return out;
}

std::vector<double> Concat(std::vector<double> a,
                           const std::vector<double>& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

class LinearFeedbackControllerRosTest : public ::testing::TestWithParam<bool> {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
    // on_init fetches robot_description from robot_state_publisher.
    robot_state_publisher_ =
        std::make_shared<rclcpp::Node>("robot_state_publisher");
    robot_state_publisher_->declare_parameter("robot_description",
                                              std::string(kUrdf));
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(robot_state_publisher_);
    spinner_ = std::thread([] { executor_->spin(); });
  }

  static void TearDownTestSuite() {
    executor_->cancel();
    spinner_.join();
    executor_.reset();
    robot_state_publisher_.reset();
    rclcpp::shutdown();
  }

  bool FreeFlyer() const { return GetParam(); }
  std::string Name(const std::string& base) const {
    return base + (FreeFlyer() ? "_ff" : "_fixed");
  }

  static inline rclcpp::Node::SharedPtr robot_state_publisher_;
  static inline rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  static inline std::thread spinner_;
};

TEST_P(LinearFeedbackControllerRosTest, TopicControlReadsStateReferences) {
  Instance topic(Name("topic"), FreeFlyer(), false);
  const auto& model = *topic.lfc->lfc_.get_robot_model();
  const Sensor sensor = MakeValidRandomSensorFor(model);
  const Control control = MakeValidRandomControlFor(model);
  topic.Write(StateValues(sensor, FreeFlyer()));

  // Start-up PD around the first measured state: effort - d * velocity.
  const Eigen::Vector2d d(1.0, 2.0);
  EXPECT_TRUE(topic.Update(2.0).isApprox(
      sensor.joint_state.effort - d.cwiseProduct(sensor.joint_state.velocity),
      1e-12));

  linear_feedback_controller_msgs::msg::Control msg;
  linear_feedback_controller_msgs::controlEigenToMsg(control, msg);
  topic.lfc->control_subscription_callback(msg);
  // The first cycle with a control still runs the PD, the next ones the LF.
  topic.Update(2.001);
  EXPECT_TRUE(topic.Update(2.002).isApprox(
      ExpectedLFControlFrom(model, sensor, control), 1e-9));
}

TEST_P(LinearFeedbackControllerRosTest,
       ChainedControlExportsControlReferences) {
  Instance topic(Name("names_topic"), FreeFlyer(), false);
  Instance chained(Name("names_chained"), FreeFlyer(), true);

  const auto state = topic.ReferenceNames();
  const size_t nv = FreeFlyer() ? 8 : 2;
  EXPECT_EQ(state.size(), FreeFlyer() ? 7u + 2 + 6 + 2 + 2 : 6u);

  std::vector<std::string> expected = state;
  expected.push_back("control/feedforward/joint1");
  expected.push_back("control/feedforward/joint2");
  for (size_t row = 0; row < 2; ++row) {
    for (size_t col = 0; col < 2 * nv; ++col) {
      expected.push_back("control/feedback_gain/" + std::to_string(row) + "/" +
                         std::to_string(col));
    }
  }
  for (const auto& name : state) {
    expected.push_back("control/initial_state/" + name);
  }
  expected.push_back("control/stamp");
  EXPECT_EQ(chained.ReferenceNames(), expected);

  EXPECT_NE(topic.lfc->sensor_publisher_, nullptr);
  EXPECT_NE(topic.lfc->control_subscriber_, nullptr);
  EXPECT_EQ(chained.lfc->sensor_publisher_, nullptr);
  EXPECT_EQ(chained.lfc->control_subscriber_, nullptr);
}

TEST_P(LinearFeedbackControllerRosTest, ChainedControlMatchesTopicControl) {
  Instance topic(Name("match_topic"), FreeFlyer(), false);
  Instance chained(Name("match_chained"), FreeFlyer(), true);
  const auto& model = *chained.lfc->lfc_.get_robot_model();
  const Sensor sensor = MakeValidRandomSensorFor(model);
  const Control control = MakeValidRandomControlFor(model);

  linear_feedback_controller_msgs::msg::Control msg;
  linear_feedback_controller_msgs::controlEigenToMsg(control, msg);
  topic.lfc->control_subscription_callback(msg);
  topic.Write(StateValues(sensor, FreeFlyer()));
  chained.Write(Concat(StateValues(sensor, FreeFlyer()),
                       ControlValues(control, FreeFlyer(), 1.0)));

  // The first cycle with a control still runs the PD, the next ones the LF.
  for (const double t : {2.0, 2.001}) {
    const Eigen::VectorXd from_topic = topic.Update(t);
    const Eigen::VectorXd from_references = chained.Update(t);
    EXPECT_TRUE(from_references.isApprox(from_topic, 1e-12))
        << from_references.transpose() << " vs " << from_topic.transpose();
  }
  EXPECT_TRUE(chained.lfc->output_joint_effort_.isApprox(
      ExpectedLFControlFrom(model, sensor, control), 1e-9));
}

TEST_P(LinearFeedbackControllerRosTest, ChainedControlWaitsForStamp) {
  Instance topic(Name("wait_topic"), FreeFlyer(), false);
  Instance chained(Name("wait_chained"), FreeFlyer(), true);
  const auto& model = *chained.lfc->lfc_.get_robot_model();
  const Sensor sensor = MakeValidRandomSensorFor(model);
  const Control control = MakeValidRandomControlFor(model);

  topic.Write(StateValues(sensor, FreeFlyer()));
  chained.Write(
      Concat(StateValues(sensor, FreeFlyer()),
             ControlValues(control, FreeFlyer(),
                           std::numeric_limits<double>::quiet_NaN())));

  for (const double t : {2.0, 2.001}) {
    const Eigen::VectorXd pd = topic.Update(t);
    EXPECT_EQ(chained.Update(t), pd);
  }
  EXPECT_FALSE(chained.Update(2.002).isApprox(
      ExpectedLFControlFrom(model, sensor, control), 1e-9));
  EXPECT_EQ(chained.Update(2.003), topic.Update(2.003));
}

INSTANTIATE_TEST_SUITE_P(TwoJoints, LinearFeedbackControllerRosTest,
                         ::testing::Values(false, true), [](const auto& info) {
                           return info.param ? "FreeFlyer" : "FixedBase";
                         });

}  // namespace
