// The trigger and projector controllers with fake interfaces.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ethercat_trigger_controllers/multi_trigger_controller.h"
#include "ethercat_trigger_controllers/projector_controller.h"
#include "ethercat_trigger_controllers/trigger_controller.h"

using ethercat_trigger_controllers::msg::MultiWaveform;
using ethercat_trigger_controllers::msg::MultiWaveformTransition;
using ethercat_trigger_controllers::srv::SetMultiWaveform;
using lifecycle_msgs::msg::State;
using std_msgs::msg::Header;

namespace
{
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
const auto *const rclcpp_environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

template <class Interface>
std::shared_ptr<Interface> makeInterface(const std::string &full_name)
{
  const auto slash = full_name.rfind('/');
  hardware_interface::InterfaceInfo info;
  info.name = full_name.substr(slash + 1);
  info.initial_value = "0.0";
  return std::make_shared<Interface>(hardware_interface::InterfaceDescription(full_name.substr(0, slash), info));
}

MultiWaveform waveform(double period, double zero_offset, std::vector<std::pair<double, unsigned>> transitions,
                       const std::string &topic = "-")
{
  MultiWaveform w;
  w.period = period;
  w.zero_offset = zero_offset;
  for (const auto &[time, value] : transitions)
  {
    MultiWaveformTransition t;
    t.time = time;
    t.value = value;
    t.topic = topic;
    w.transitions.push_back(t);
  }
  return w;
}
}  // namespace

template <class Controller>
struct Rig
{
  std::shared_ptr<Controller> controller = std::make_shared<Controller>();
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands;
  std::map<std::string, hardware_interface::StateInterface::SharedPtr> states;
  std::shared_ptr<rclcpp::Node> client = std::make_shared<rclcpp::Node>("trigger_test_client");
  rclcpp::executors::SingleThreadedExecutor executor;

  Rig(const std::string &name, const std::vector<rclcpp::Parameter> &parameters)
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = name;
    params.update_rate = 1000;
    params.controller_manager_update_rate = 1000;
    params.node_options = rclcpp::NodeOptions().parameter_overrides(parameters);
    EXPECT_EQ(controller->init(params), controller_interface::return_type::OK);
    executor.add_node(client);
    executor.add_node(controller->get_node()->get_node_base_interface());
  }

  bool configure() { return controller->configure().id() == State::PRIMARY_STATE_INACTIVE; }

  void activate()
  {
    std::vector<hardware_interface::LoanedCommandInterface> c;
    std::vector<hardware_interface::LoanedStateInterface> s;
    for (const auto &n : controller->command_interface_configuration().names)
      c.emplace_back(commands[n] = makeInterface<hardware_interface::CommandInterface>(n), []() {});
    for (const auto &n : controller->state_interface_configuration().names)
      s.emplace_back(states[n] = makeInterface<hardware_interface::StateInterface>(n));
    controller->assign_interfaces(std::move(c), std::move(s));
    ASSERT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  }

  void update(double t)
  {
    ASSERT_EQ(controller->update(rclcpp::Time(std::llround(t * 1e9), RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.001)),
              controller_interface::return_type::OK);
  }

  double command(const std::string &name) { return commands.at(name)->get_optional().value(); }

  void spin(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  template <class Srv>
  typename Srv::Response::SharedPtr call(const std::string &name, const typename Srv::Request &request)
  {
    auto c = client->create_client<Srv>(name);
    if (!c->wait_for_service(std::chrono::seconds(5))) return nullptr;
    auto future = c->async_send_request(std::make_shared<typename Srv::Request>(request));
    if (executor.spin_until_future_complete(future, std::chrono::seconds(5)) != rclcpp::FutureReturnCode::SUCCESS)
      return nullptr;
    return future.get();
  }
};

TEST(Waveform, Checks)
{
  EXPECT_EQ(controller::checkWaveform(waveform(1, 0, {{0, 14}})), "");
  EXPECT_EQ(controller::checkWaveform(waveform(1, 0, {{0, 1}, {0.5, 0}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(0, 0, {{0, 1}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(-1, 0, {{0, 1}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(1, 0, {})), "");
  EXPECT_NE(controller::checkWaveform(waveform(1, 0, {{1, 1}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(1, 0, {{-0.1, 1}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(1, 0, {{0.5, 1}, {0.5, 0}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(1, 0, {{0, 256}})), "");
  EXPECT_NE(controller::checkWaveform(waveform(NAN, 0, {{0, 1}})), "");
}

TEST(Waveform, NextTransitionIsNeverInThePast)
{
  const auto w = waveform(1, 0.25, {{0.1, 1}, {0.3, 0}});
  const struct { double now, time; size_t index; } cases[] = {
    {100.26, 100.35, 0}, {100.40, 100.55, 1}, {100.60, 101.35, 0}, {101.20, 101.35, 0}, {0.0, 0.35, 0}};
  for (const auto &c : cases)
  {
    const auto next = controller::nextTransition(w, c.now);
    EXPECT_NEAR(next.time, c.time, 1e-9) << c.now;
    EXPECT_EQ(next.index, c.index) << c.now;
    EXPECT_GE(next.time, c.now);
  }
}

TEST(MultiTrigger, NeedsAnOutputAndAValidWaveform)
{
  EXPECT_FALSE(Rig<controller::MultiTriggerController>("trigger", {}).configure());
  EXPECT_FALSE(Rig<controller::MultiTriggerController>("trigger", {
    {"digital_output", "out"}, {"times", std::vector<double>{0.0}}}).configure());
  EXPECT_FALSE(Rig<controller::MultiTriggerController>("trigger", {
    {"digital_output", "out"}, {"period", 0.0}, {"times", std::vector<double>{0.0}},
    {"values", std::vector<int64_t>{1}}, {"topics", std::vector<std::string>{"-"}}}).configure());
}

TEST(MultiTrigger, InitialWaveformServiceAndRestart)
{
  Rig<controller::MultiTriggerController> rig("head_camera_trigger", {
    {"digital_output", "out"}, {"period", 1.0}, {"times", std::vector<double>{0.0}},
    {"values", std::vector<int64_t>{14}}, {"topics", std::vector<std::string>{"-"}}});
  ASSERT_TRUE(rig.configure());
  rig.activate();
  const std::string out = "out/digital_out";
  double now = std::ceil(rig.controller->get_node()->now().seconds()) + 1;
  rig.update(now + 0.001);
  EXPECT_EQ(rig.command(out), 14);

  // A rejected waveform changes nothing.
  SetMultiWaveform::Request req;
  auto res = rig.call<SetMultiWaveform>("/head_camera_trigger/set_waveform", req);
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
  EXPECT_FALSE(res->status_message.empty());

  std::vector<Header> stamps;
  auto sub = rig.client->create_subscription<Header>("/head_camera_trigger/trigger", 100,
                                                     [&](const Header &m) { stamps.push_back(m); });
  req.waveform = waveform(0.04, 0, {{0.01, 1}, {0.02, 0}});
  req.waveform.transitions[0].topic = "trigger";
  res = rig.call<SetMultiWaveform>("/head_camera_trigger/set_waveform", req);
  ASSERT_TRUE(res);
  EXPECT_TRUE(res->success) << res->status_message;
  rig.spin(0.5);
  ASSERT_EQ(rig.client->count_publishers("/head_camera_trigger/trigger"), 1u);
  const auto gid = rig.client->get_publishers_info_by_topic("/head_camera_trigger/trigger")[0].endpoint_gid();

  // Catch up with the time that passed (10 transitions per update at most), then count edges.
  const double start = std::ceil(rig.controller->get_node()->now().seconds()) + 1;
  for (int i = 0; i < 100; i++) rig.update(start - 0.005);
  rig.spin(0.2);
  stamps.clear();
  int rising = 0;
  double last = rig.command(out);
  for (int k = 0; k < 400; k++)
  {
    rig.update(start + k * 0.001);
    rising += rig.command(out) > last;
    last = rig.command(out);
    rig.spin(0.001);
  }
  EXPECT_EQ(rising, 10);
  rig.spin(0.2);
  ASSERT_EQ(stamps.size(), 10u);
  for (const auto &s : stamps)
    EXPECT_NEAR(std::fmod(s.stamp.nanosec * 1e-9, 0.04), 0.01, 0.0011);

  // The same waveform again (the synchronizer's refresh) keeps the publisher.
  res = rig.call<SetMultiWaveform>("/head_camera_trigger/set_waveform", req);
  ASSERT_TRUE(res && res->success);
  rig.spin(0.3);
  ASSERT_EQ(rig.client->count_publishers("/head_camera_trigger/trigger"), 1u);
  EXPECT_EQ(rig.client->get_publishers_info_by_topic("/head_camera_trigger/trigger")[0].endpoint_gid(), gid);

  // Deactivated and activated (D26's restart): the waveform stays, nothing is made up for.
  ASSERT_EQ(rig.controller->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  rig.controller->release_interfaces();
  rig.activate();
  now = std::ceil(rig.controller->get_node()->now().seconds()) + 1;
  for (int i = 0; i < 100; i++) rig.update(now - 0.005);
  rig.update(now + 0.0105);
  EXPECT_EQ(rig.command(out), 1);
  rig.update(now + 0.0205);
  EXPECT_EQ(rig.command(out), 0);
}

TEST(Trigger, Modes)
{
  using ethercat_trigger_controllers::srv::SetWaveform;
  Rig<controller::TriggerController> rig("trigger", {{"actuator", "out"}, {"rep_rate", 10.0}, {"running", true}});
  ASSERT_TRUE(rig.configure());
  rig.activate();
  const auto count = [&](double start, int cycles) {
    int high = 0;
    rig.update(start - 0.0005);
    for (int k = 0; k < cycles; k++)
    {
      rig.update(start + 0.0005 + k * 0.001);
      high += rig.command("out/digital_out") == 1;
    }
    return high;
  };
  EXPECT_EQ(count(1000, 1000), 10);  // pulses of one cycle
  SetWaveform::Request req;
  req.rep_rate = 10;
  req.duty_cycle = 0.3;
  req.running = 1;
  ASSERT_TRUE(rig.call<SetWaveform>("/trigger/set_waveform", req));
  EXPECT_NEAR(count(1010, 1000), 300, 10);  // rectangular
  req.running = 0;
  req.active_low = 1;
  ASSERT_TRUE(rig.call<SetWaveform>("/trigger/set_waveform", req));
  EXPECT_EQ(count(1020, 100), 100);  // constant
}

TEST(Projector, OnAndOff)
{
  Rig<controller::ProjectorController> rig("projector_controller", {{"actuator", "led"}});
  ASSERT_TRUE(rig.configure());
  std::vector<Header> rising;
  auto sub = rig.client->create_subscription<Header>("/projector_controller/rising_edge_timestamps", 10,
                                                     [&](const Header &m) { rising.push_back(m); });
  rig.activate();
  EXPECT_EQ(rig.command("led/enable"), 1);
  EXPECT_EQ(rig.command("led/current"), 0);
  EXPECT_EQ(rig.command("led/pulse_replicator"), 0);
  rig.spin(0.5);
  rig.update(100.0);
  EXPECT_EQ(rig.command("led/current"), 27);
  rig.spin(0.2);
  EXPECT_TRUE(rising.empty());
  ASSERT_TRUE(rig.states.at("led/rising_timestamp_us")->set_value(1234.0));
  rig.update(100.0017);
  rig.spin(0.3);
  ASSERT_EQ(rising.size(), 1u);
  EXPECT_EQ(rising[0].stamp.sec, 100);
  EXPECT_EQ(rising[0].stamp.nanosec, 1000000u);
  ASSERT_EQ(rig.controller->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(rig.command("led/enable"), 0);
  EXPECT_EQ(rig.command("led/current"), 0);
  EXPECT_EQ(rig.command("led/pulse_replicator"), 1);
}
