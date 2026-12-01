// The ported calibration controllers against simulated joints, through real ros2_control
// interfaces; and calibration::WristTransmissionMath against pr2_mechanism_model's
// WristTransmission.
//
// The simulated hardware latches the actuator position at every change of the switch signal
// (calibration_rising_edge on low -> high, calibration_falling_edge on high -> low, whatever the
// direction of motion), as the WG0X firmware does, and applies no zero offset while calibrating
// (the controllers command 0 until they are done).
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tinyxml.h>

#include "pr2_calibration_controllers/joint_calibration_controller.h"
#include "pr2_calibration_controllers/ros2_port.h"
#include "pr2_calibration_controllers/wrist_calibration_controller.h"
#include "pr2_hardware_interface/hardware_interface.h"
#include "pr2_mechanism_model/robot.h"
#include "pr2_mechanism_model/wrist_transmission.h"

namespace
{
// The IAI left wrist (pr2_ros2_control's generated URDF) and a simple test joint.
const char * kUrdf = R"(<?xml version="1.0"?>
<robot name="test">
  <link name="base"/><link name="flex_link"/><link name="roll_link"/><link name="test_link"/>
  <joint name="l_wrist_flex_joint" type="revolute">
    <parent link="base"/><child link="flex_link"/><axis xyz="0 1 0"/>
    <limit lower="-2.18" upper="0.0" effort="10" velocity="5.13"/>
    <calibration falling="-0.539096849885"/>
  </joint>
  <joint name="l_wrist_roll_joint" type="continuous">
    <parent link="flex_link"/><child link="roll_link"/><axis xyz="1 0 0"/>
    <limit effort="10" velocity="6"/>
    <calibration rising="-1.493019036847"/>
  </joint>
  <joint name="test_joint" type="revolute">
    <parent link="base"/><child link="test_link"/><axis xyz="0 0 1"/>
    <limit lower="-1.0" upper="1.0" effort="10" velocity="2"/>
    <calibration rising="0.2"/>
  </joint>
  <transmission name="l_wrist_trans" type="pr2_mechanism_model/WristTransmission">
    <rightActuator mechanicalReduction="60.1714285714" name="l_wrist_r_motor"/>
    <leftActuator mechanicalReduction="60.1714285714" name="l_wrist_l_motor"/>
    <flexJoint mechanicalReduction="-1.0" name="l_wrist_flex_joint"/>
    <rollJoint mechanicalReduction="1.0" name="l_wrist_roll_joint" offset="1.4835298641951802"/>
  </transmission>
  <transmission name="test_trans" type="pr2_mechanism_model/SimpleTransmission">
    <actuator name="test_motor"/>
    <joint name="test_joint"/>
    <mechanicalReduction>10</mechanicalReduction>
  </transmission>
</robot>)";

const double kFlexEdge = -0.539096849885;
const double kRollEdge = -1.493019036847;
const double kRollOffset = 1.4835298641951802;
const double kDt = 0.001;

double wrapToPi(double a) { return std::remainder(a, 2 * M_PI); }
double wrapTo2Pi(double a)
{
  double r = std::fmod(a, 2 * M_PI);
  return r < 0 ? r + 2 * M_PI : r;
}

/// Command and state interfaces for one controller, made from its interface configuration.
struct Rig
{
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> cmd;
  std::map<std::string, hardware_interface::StateInterface::SharedPtr> state;

  void set(const std::string & name, double v) { ASSERT_TRUE(state.at(name)->set_value(v)) << name; }
  double command(const std::string & name) const
  {
    return cmd.at(name)->get_optional<double>().value_or(std::nan(""));
  }

  template <class C>
  std::shared_ptr<C> load(const std::vector<rclcpp::Parameter> & params)
  {
    auto c = std::make_shared<C>();
    controller_interface::ControllerInterfaceParams p;
    p.controller_name = "cal_test";
    p.robot_description = kUrdf;
    p.update_rate = 1000;
    p.controller_manager_update_rate = 1000;
    p.node_options = rclcpp::NodeOptions().parameter_overrides(params);
    if (c->init(p) != controller_interface::return_type::OK) return nullptr;
    if (c->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) return nullptr;
    std::vector<hardware_interface::LoanedCommandInterface> cmds;
    std::vector<hardware_interface::LoanedStateInterface> states;
    auto split = [](const std::string & n) {
      auto slash = n.find('/');
      return std::make_pair(n.substr(0, slash), n.substr(slash + 1));
    };
    for (const auto & n : c->command_interface_configuration().names) {
      auto [prefix, name] = split(n);
      hardware_interface::InterfaceInfo info;
      info.name = name;
      info.initial_value = "0";
      cmd[n] = std::make_shared<hardware_interface::CommandInterface>(hardware_interface::InterfaceDescription(prefix, info));
      cmds.emplace_back(cmd[n], nullptr);
    }
    for (const auto & n : c->state_interface_configuration().names) {
      auto [prefix, name] = split(n);
      hardware_interface::InterfaceInfo info;
      info.name = name;
      info.initial_value = "0";
      state[n] = std::make_shared<hardware_interface::StateInterface>(hardware_interface::InterfaceDescription(prefix, info));
      states.emplace_back(state[n], nullptr);
    }
    c->assign_interfaces(std::move(cmds), std::move(states));
    return c;
  }
};

template <class C>
bool activate(const std::shared_ptr<C> & c)
{
  return c->get_node()->activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

template <class C>
void unload(const std::shared_ptr<C> & c)
{
  c->get_node()->deactivate();
  c->release_interfaces();
}

class TestWristController : public controller::WristCalibrationController
{
public:
  int state() const { return state_; }
  static constexpr int kMovingRoll = MOVING_ROLL;
  static constexpr int kCalibrated = CALIBRATED;
};

class TestJointController : public controller::JointCalibrationController
{
public:
  int state() const { return state_; }
  static constexpr int kCalibrated = CALIBRATED;
  static constexpr int kMovingToHigh = MOVING_TO_HIGH;
  static constexpr int kWaiting = WAITING;
};

/**
 * The wrist, in the joint positions pr2_ros2_control reports once it is calibrated correctly
 * (p = forward(raw - true zero offsets) + the URDF edges). There the flex switch reads high
 * below its falling edge, and the roll flag spans [edge, edge + width) (both + the joint offset).
 */
struct WristSim
{
  controller::calibration::WristTransmissionMath tm;
  double zo_true[2] = {1234.5, -987.25};  // RIGHT_MOTOR, LEFT_MOTOR
  double p[2] = {0.0, 0.0}, v[2] = {0.0, 0.0};  // flex, roll
  double roll_flag_width = M_PI / 2;
  std::vector<std::pair<double, double>> roll_gaps;  // low parts inside the flag, rad after its rising edge
  double inertia = 0.02, damping = 0.2;
  double external_roll_torque = 0.0;
  bool glitch_after_roll_falling_edge = false;  // one cycle of "high" just after the falling edge
  bool glitch_pending_ = false;
  bool reading_l = false, reading_r = false;
  double rising_r = 0.0, falling_l = 0.0, rising_l = 0.0, falling_r = 0.0;

  void raw(const double q[2], double as[2]) const
  {
    double js[2] = {q[0] - kFlexEdge, q[1] - kRollEdge};
    tm.propagatePositionBackwards(js, as);
    as[0] += zo_true[0];
    as[1] += zo_true[1];
  }
  bool flexReading(const double q[2]) const { return q[0] < kFlexEdge + tm.joint_offset[0]; }
  bool rollReading(const double q[2]) const
  {
    const double a = wrapTo2Pi(q[1] - kRollEdge - tm.joint_offset[1]);
    for (const auto & gap : roll_gaps) {
      if (a >= gap.first && a < gap.second) return false;
    }
    return a < roll_flag_width;
  }
  // Where between q0 and q1 a reading changes (bisection on the straight path).
  template <class F>
  void latch(const double q0[2], const double q1[2], F reading, int actuator, double & out) const
  {
    double lo = 0.0, hi = 1.0;
    const bool r0 = reading(q0);
    for (int k = 0; k < 60; ++k) {
      double mid = 0.5 * (lo + hi);
      double q[2] = {q0[0] + mid * (q1[0] - q0[0]), q0[1] + mid * (q1[1] - q0[1])};
      (reading(q) == r0 ? lo : hi) = mid;
    }
    double q[2] = {q0[0] + hi * (q1[0] - q0[0]), q0[1] + hi * (q1[1] - q0[1])};
    double as[2];
    raw(q, as);
    out = as[actuator];
  }

  void init()
  {
    reading_l = flexReading(p);
    reading_r = rollReading(p);
  }

  void write(Rig & rig)
  {
    double as[2];
    raw(p, as);
    const double zo_l = rig.command("l_wrist_l_motor/zero_offset");
    const double zo_r = rig.command("l_wrist_r_motor/zero_offset");
    rig.set("l_wrist_flex_joint/velocity", v[0]);
    rig.set("l_wrist_roll_joint/velocity", v[1]);
    rig.set("l_wrist_l_motor/actuator_position", as[1] - zo_l);
    rig.set("l_wrist_r_motor/actuator_position", as[0] - zo_r);
    rig.set("l_wrist_l_motor/calibration_reading", reading_l ? 1.0 : 0.0);
    rig.set("l_wrist_r_motor/calibration_reading", reading_r ? 1.0 : 0.0);
    rig.set("l_wrist_l_motor/calibration_falling_edge", falling_l);
    rig.set("l_wrist_r_motor/calibration_rising_edge", rising_r);
  }

  void step(const Rig & rig)
  {
    const double effort[2] = {rig.command("l_wrist_flex_joint/effort"), rig.command("l_wrist_roll_joint/effort")};
    double q0[2] = {p[0], p[1]};
    for (int j = 0; j < 2; ++j) {
      double torque = effort[j] - damping * v[j] + (j == 1 ? external_roll_torque : 0.0);
      v[j] += kDt * torque / inertia;
      p[j] += kDt * v[j];
    }
    const bool new_l = flexReading(p);
    if (new_l != reading_l) {
      latch(q0, p, [this](const double * q) { return flexReading(q); }, 1, new_l ? rising_l : falling_l);
    }
    reading_l = new_l;
    const bool new_r = rollReading(p);
    if (glitch_pending_) {
      // The switch flickers back high for one cycle: the firmware latches that as a rising edge.
      glitch_pending_ = false;
      double as[2];
      raw(p, as);
      rising_r = as[0];
      reading_r = true;
      return;
    }
    if (new_r != reading_r) {
      latch(q0, p, [this](const double * q) { return rollReading(q); }, 0, new_r ? rising_r : falling_r);
      if (!new_r && glitch_after_roll_falling_edge) {
        glitch_after_roll_falling_edge = false;
        glitch_pending_ = true;
      }
    }
    reading_r = new_r;
  }

  /// The positions pr2_ros2_control would report with the controller's zero offsets.
  void reported(const Rig & rig, double out[2]) const
  {
    double as[2];
    raw(p, as);
    as[0] -= rig.command("l_wrist_r_motor/zero_offset");
    as[1] -= rig.command("l_wrist_l_motor/zero_offset");
    tm.propagatePosition(as, out);
    out[0] += kFlexEdge;
    out[1] += kRollEdge;
  }
};

std::vector<rclcpp::Parameter> wristParams()
{
  // pr2_calibration_controllers.yaml (IAI): cal_l_wrist
  return {rclcpp::Parameter("flex_joint", "l_wrist_flex_joint"), rclcpp::Parameter("roll_joint", "l_wrist_roll_joint"),
          rclcpp::Parameter("actuator_l", "l_wrist_l_motor"),    rclcpp::Parameter("actuator_r", "l_wrist_r_motor"),
          rclcpp::Parameter("transmission", "l_wrist_trans"),    rclcpp::Parameter("flex_velocity", 1.2),
          rclcpp::Parameter("roll_velocity", 1.2),               rclcpp::Parameter("pid.p", 3.0),
          rclcpp::Parameter("pid.i", 0.2),                        rclcpp::Parameter("pid.i_clamp", 2.0)};
}

class WristCalibration : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }

  /// Runs the calibration from flex/roll positions p0; returns the reported - true positions
  /// (roll wrapped) once calibrated.
  void run(WristSim & sim, double flex0, double roll0, double err[2],
           std::function<void(WristSim &, int state, double t)> during = nullptr)
  {
    Rig rig;
    auto c = rig.load<TestWristController>(wristParams());
    ASSERT_TRUE(c);
    std::string error;
    ASSERT_TRUE(sim.tm.parse(kUrdf, "l_wrist_trans", error)) << error;
    sim.p[0] = flex0;
    sim.p[1] = roll0;
    sim.init();
    sim.write(rig);
    ASSERT_TRUE(activate(c));
    rclcpp::Time t(1764240000, 0);
    int k = 0;
    for (; k < 120000 && c->state() != TestWristController::kCalibrated; ++k) {
      sim.write(rig);
      ASSERT_EQ(c->update(t, rclcpp::Duration::from_seconds(kDt)), controller_interface::return_type::OK);
      if (during) during(sim, c->state(), k * kDt);
      sim.step(rig);
      t += rclcpp::Duration::from_seconds(kDt);
    }
    ASSERT_EQ(c->state(), TestWristController::kCalibrated) << "not calibrated after " << k * kDt << " s";
    EXPECT_EQ(rig.command("l_wrist_flex_joint/calibrated"), 1.0);
    EXPECT_EQ(rig.command("l_wrist_roll_joint/calibrated"), 1.0);
    double rep[2];
    sim.reported(rig, rep);
    err[0] = rep[0] - sim.p[0];
    err[1] = wrapToPi(rep[1] - sim.p[1]);
    unload(c);
  }
};
}  // namespace

TEST(WristTransmissionMath, MatchesPr2MechanismModel)
{
  controller::calibration::WristTransmissionMath tm;
  std::string error;
  ASSERT_TRUE(tm.parse(kUrdf, "l_wrist_trans", error)) << error;
  EXPECT_DOUBLE_EQ(tm.actuator_reduction[0], 60.1714285714);
  EXPECT_DOUBLE_EQ(tm.joint_reduction[0], -1.0);
  EXPECT_DOUBLE_EQ(tm.joint_reduction[1], 1.0);
  EXPECT_DOUBLE_EQ(tm.joint_offset[0], 0.0);
  EXPECT_DOUBLE_EQ(tm.joint_offset[1], kRollOffset);

  TiXmlDocument doc;
  doc.Parse(kUrdf);
  TiXmlElement * elt = doc.RootElement()->FirstChildElement("transmission");
  ASSERT_STREQ(elt->Attribute("name"), "l_wrist_trans");
  // The robot overload, as on the robot. (The robot-less initXml(elt) reuses the flex joint's
  // offset attribute for the roll joint, so it reads the roll offset as 0; only tests use it.)
  pr2_hardware_interface::HardwareInterface hw;
  pr2_hardware_interface::Actuator act_r("l_wrist_r_motor"), act_l("l_wrist_l_motor");
  ASSERT_TRUE(hw.addActuator(&act_r));
  ASSERT_TRUE(hw.addActuator(&act_l));
  pr2_mechanism_model::Robot robot(&hw);
  ASSERT_TRUE(robot.robot_model_.initString(kUrdf));
  pr2_mechanism_model::WristTransmission wt;
  ASSERT_TRUE(wt.initXml(elt, &robot));
  EXPECT_DOUBLE_EQ(wt.joint_offset_[1], kRollOffset);

  pr2_hardware_interface::Actuator a0, a1;
  pr2_mechanism_model::JointState j0, j1;
  urdf::JointConstSharedPtr joint(new urdf::Joint());
  j0.joint_ = joint;
  j1.joint_ = joint;
  std::vector<pr2_hardware_interface::Actuator *> as = {&a0, &a1};
  std::vector<pr2_mechanism_model::JointState *> js = {&j0, &j1};
  for (double x : {-321.0, -1.5, 0.0, 2.25, 77.0}) {
    for (double y : {-55.5, 0.0, 3.0, 400.0}) {
      a0.state_.position_ = x;
      a1.state_.position_ = y;
      wt.propagatePosition(as, js);
      double in[2] = {x, y}, out[2];
      tm.propagatePosition(in, out);
      EXPECT_DOUBLE_EQ(out[0], j0.position_);
      EXPECT_DOUBLE_EQ(out[1], j1.position_);

      j0.position_ = x / 100;
      j1.position_ = y / 100;
      wt.propagatePositionBackwards(js, as);
      double jin[2] = {x / 100, y / 100}, aout[2];
      tm.propagatePositionBackwards(jin, aout);
      EXPECT_DOUBLE_EQ(aout[0], a0.state_.position_);
      EXPECT_DOUBLE_EQ(aout[1], a1.state_.position_);
    }
  }
}

TEST(WristTransmissionMath, ParseErrors)
{
  controller::calibration::WristTransmissionMath tm;
  std::string error;
  EXPECT_FALSE(tm.parse(kUrdf, "r_wrist_trans", error));
  EXPECT_FALSE(tm.parse("<robot", "l_wrist_trans", error));
  EXPECT_TRUE(controller::calibration::hasActuator(kUrdf, "l_wrist_r_motor"));
  EXPECT_TRUE(controller::calibration::hasActuator(kUrdf, "test_motor"));
  EXPECT_FALSE(controller::calibration::hasActuator(kUrdf, "l_wrist_flex_joint"));
  EXPECT_TRUE(controller::calibration::hasTransmission(kUrdf, "test_trans"));
  EXPECT_FALSE(controller::calibration::hasTransmission(kUrdf, "test_joint"));
}

TEST_F(WristCalibration, CleanRollOutsideTheFlag)
{
  WristSim sim;
  double err[2];
  run(sim, -0.3, kRollEdge + kRollOffset + 2.5, err);
  EXPECT_NEAR(err[0], 0.0, 1e-6);
  EXPECT_NEAR(err[1], 0.0, 1e-6);
}

TEST_F(WristCalibration, CleanRollInsideTheFlag)
{
  // MOVING_ROLL_TO_LOW: out through the falling edge, once around to the rising edge.
  WristSim sim;
  double err[2];
  run(sim, -1.0, kRollEdge + kRollOffset + 0.5, err);
  EXPECT_NEAR(err[0], 0.0, 1e-6);
  EXPECT_NEAR(err[1], 0.0, 1e-6);
}

TEST_F(WristCalibration, FlickerAtTheFallingEdge)
{
  // D47 suspect (a): one cycle of "high" just after leaving the flag. ROS 1 took it as the rising
  // edge, and the roll was off by the flag's width.
  WristSim sim;
  sim.glitch_after_roll_falling_edge = true;
  double err[2];
  run(sim, -1.0, kRollEdge + kRollOffset + 0.5, err);
  EXPECT_FALSE(sim.glitch_after_roll_falling_edge) << "no flicker happened";
  EXPECT_NEAR(err[0], 0.0, 1e-6);
  EXPECT_NEAR(err[1], 0.0, 1e-6);
}

TEST_F(WristCalibration, PushedBackIntoTheFlag)
{
  // D47 suspect (b): the roll starts just past the flag, and something turns it back across the
  // falling edge during MOVING_ROLL. ROS 1 took that edge as the rising edge.
  WristSim sim;
  double err[2];
  bool searching = false, entered = false;  // pushed until it is back in the flag for the first time
  run(sim, -0.3, kRollEdge + kRollOffset + sim.roll_flag_width + 0.05, err,
      [&](WristSim & s, int state, double) {
        searching = searching || state == TestWristController::kMovingRoll;
        entered = entered || (searching && s.reading_r);
        s.external_roll_torque = searching && !entered ? -8.0 : 0.0;
      });
  EXPECT_TRUE(entered) << "the roll was not pushed back into the flag";
  EXPECT_NEAR(err[0], 0.0, 1e-6);
  EXPECT_NEAR(err[1], 0.0, 1e-6);
}

TEST_F(WristCalibration, PushedBackAfterEnoughTravel)
{
  // Far enough with the switch low, then pushed all the way back across the falling edge: the
  // motion before the reversal must not count.
  WristSim sim;
  double err[2];
  const double flag_end = kRollEdge + kRollOffset + sim.roll_flag_width;
  bool pushing = false, pushed = false;
  run(sim, -0.3, flag_end + 0.05, err, [&](WristSim & s, int state, double) {
    if (!pushed && state == TestWristController::kMovingRoll && s.p[1] > flag_end + 2.0) pushing = pushed = true;
    if (pushing && s.reading_r) pushing = false;
    s.external_roll_torque = pushing ? -8.0 : 0.0;
  });
  EXPECT_TRUE(pushed);
  EXPECT_NEAR(err[0], 0.0, 1e-6);
  EXPECT_NEAR(err[1], 0.0, 1e-6);
}

// The flags measured on the robot on 2026-12-01 (D47), in degrees after the rising edge. The
// simulated wrist is the left one; only the flag is the right wrist's.
class MeasuredFlag : public WristCalibration
{
protected:
  static double rad(double deg) { return deg * M_PI / 180; }
  static WristSim rightFlag(bool blip)
  {
    WristSim sim;
    sim.roll_flag_width = rad(178.7);
    sim.roll_gaps = {{rad(58.5), rad(80.4)}, {rad(110.2), rad(118.1)}, {rad(131.7), rad(142.7)}};
    if (blip) {  // "on" at 102.7 to 103.6, seen in some of the turns
      sim.roll_gaps.push_back({rad(87.1), rad(102.7)});
      sim.roll_gaps.push_back({rad(103.6), rad(105.4)});
    } else {
      sim.roll_gaps.push_back({rad(87.1), rad(105.4)});
    }
    return sim;
  }
  /// Calibrates from starts all around the turn; returns how many were wrong.
  int sweep(std::function<WristSim()> make)
  {
    int wrong = 0;
    for (int deg = 0; deg < 360; deg += 5) {
      WristSim sim = make();
      double err[2] = {1.0, 1.0};
      run(sim, -0.3, kRollEdge + kRollOffset + rad(deg + 0.25), err);
      EXPECT_NEAR(err[0], 0.0, 1e-6) << "start " << deg;
      EXPECT_NEAR(err[1], 0.0, 1e-6) << "start " << deg << " deg after the edge: off by " << err[1] * 180 / M_PI << " deg";
      wrong += std::abs(err[1]) > 1e-6;
    }
    return wrong;
  }
};

TEST_F(MeasuredFlag, RightWristAllStarts) { EXPECT_EQ(sweep([] { return rightFlag(false); }), 0); }

TEST_F(MeasuredFlag, RightWristWithBlipAllStarts) { EXPECT_EQ(sweep([] { return rightFlag(true); }), 0); }

TEST_F(MeasuredFlag, RightWristWithFlickerAllStarts)
{
  EXPECT_EQ(sweep([] {
    WristSim sim = rightFlag(true);
    sim.glitch_after_roll_falling_edge = true;
    return sim;
  }), 0);
}

TEST_F(MeasuredFlag, LeftWristAllStarts)
{
  EXPECT_EQ(sweep([] {
    WristSim sim;
    sim.roll_flag_width = rad(178.9);
    return sim;
  }), 0);
}

// ---- JointCalibrationController on a simple transmission (test_joint, reduction 10) ----

namespace
{
struct JointSim
{
  // The flag reads high on (edge, edge + flag_width).
  double zo_true = 42.0, reduction = 10.0, edge = 0.2, flag_width = 10.0;
  double p = 0.0, v = 0.0, inertia = 0.02, damping = 0.2, external = 0.0;
  bool reading = false;
  double rising = 0.0;
  double raw(double q) const { return (q - edge) * reduction + zo_true; }
  bool flag(double q) const { return q > edge && q < edge + flag_width; }
  void write(Rig & rig)
  {
    rig.set("test_joint/position", (raw(p) - rig.command("test_motor/zero_offset")) / reduction + edge);
    rig.set("test_joint/velocity", v);
    rig.set("test_motor/calibration_reading", reading ? 1.0 : 0.0);
    rig.set("test_motor/calibration_rising_edge", rising);
  }
  void step(const Rig & rig)
  {
    const double p0 = p;
    v += kDt * (rig.command("test_joint/effort") - damping * v + external) / inertia;
    p += kDt * v;
    const bool r = flag(p);
    if (r && !reading) rising = raw(p0 < p ? edge : edge + flag_width);  // the boundary it crossed
    reading = r;
  }
};

std::vector<rclcpp::Parameter> jointParams()
{
  return {rclcpp::Parameter("joint", "test_joint"), rclcpp::Parameter("actuator", "test_motor"),
          rclcpp::Parameter("transmission", "test_trans"), rclcpp::Parameter("velocity", 0.5),
          rclcpp::Parameter("pid.p", 3.0), rclcpp::Parameter("pid.i", 0.2), rclcpp::Parameter("pid.i_clamp", 1.0)};
}

class JointCalibration : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  void run(JointSim & sim, std::function<void(JointSim &, const Rig &, int state)> during = nullptr)
  {
    Rig rig;
    auto c = rig.load<TestJointController>(jointParams());
    ASSERT_TRUE(c);
    sim.reading = sim.flag(sim.p);
    sim.write(rig);
    ASSERT_TRUE(activate(c));
    rclcpp::Time t(1764240000, 0);
    for (int k = 0; k < 60000 && c->state() != TestJointController::kCalibrated; ++k) {
      sim.write(rig);
      ASSERT_EQ(c->update(t, rclcpp::Duration::from_seconds(kDt)), controller_interface::return_type::OK);
      if (during) during(sim, rig, c->state());
      sim.step(rig);
      t += rclcpp::Duration::from_seconds(kDt);
    }
    ASSERT_EQ(c->state(), TestJointController::kCalibrated);
    EXPECT_EQ(rig.command("test_joint/calibrated"), 1.0);
    EXPECT_NEAR(rig.command("test_motor/zero_offset"), sim.zo_true, 1e-9);
    unload(c);
  }
};
}  // namespace

TEST_F(JointCalibration, FromBelowTheFlag)
{
  JointSim sim;
  sim.p = -0.3;
  run(sim);
}

TEST_F(JointCalibration, FromAboveTheFlag)
{
  // MOVING_TO_LOW, 200 cycles off the flag, then MOVING_TO_HIGH.
  JointSim sim;
  sim.p = 0.6;
  run(sim);
}

TEST_F(JointCalibration, WrongTransitionWaitsOneSecondAndCalibratesAgain)
{
  // Starting above a finite flag, the joint is pushed down into it from the top while it
  // searches upwards: "Joint hit the falling edge instead of the rising edge". ROS 1 slept 1 s in
  // the realtime loop; the port waits 1 s with zero effort (D47), then begins again (out of the
  // flag at the bottom and back up across the right edge).
  JointSim sim;
  sim.flag_width = 0.5;
  sim.p = sim.edge + sim.flag_width + 0.1;
  int waiting_cycles = 0;
  bool wrong_seen = false;
  run(sim, [&](JointSim & s, const Rig & rig, int state) {
    if (state == TestJointController::kWaiting) {
      wrong_seen = true;
      ++waiting_cycles;
      EXPECT_EQ(rig.command("test_joint/effort"), 0.0);
    }
    s.external = (!wrong_seen && state == TestJointController::kMovingToHigh) ? -3.0 : 0.0;
  });
  EXPECT_TRUE(wrong_seen);
  EXPECT_GE(waiting_cycles, 1000);
  EXPECT_LE(waiting_cycles, 1001);
}
