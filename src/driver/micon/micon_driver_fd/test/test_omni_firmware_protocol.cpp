#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <memory>
#include <pty.h>
#include <thread>
#include <unistd.h>
#include "HardwareSerial.h"
#include "micon_driver_fd/serial_writer.hpp"

int mock_pin_state[64] = {};
MockSerial Serial;
#include "omni_md10c3.ino"

TEST(OmniFirmwareProtocol, EncodesAppliedPwmAndEchoesRelayToHost)
{
  Serial.sent.clear();
  applied_pwm[0] = 204;
  applied_pwm[1] = -409;
  applied_pwm[2] = 0;
  mock_pin_state[kRelayPin] = HIGH;
  uint8_t command[serial_protocol::kHeaderSize] = {1, 2, 42, 0, 17};
  reportStatus(command);
  ASSERT_FALSE(Serial.sent.empty());
  EXPECT_EQ(Serial.sent.back(), 0);
  Serial.sent.pop_back();
  std::array<float, 3> duty{};
  bool relay = false;
  ASSERT_TRUE(micon_driver_fd::decode_md10c3_telemetry(Serial.sent, duty, relay));
  EXPECT_NEAR(duty[0], 204.0 / 2047.0, 1e-6);
  EXPECT_NEAR(duty[1], -409.0 / 2047.0, 1e-6);
  EXPECT_FLOAT_EQ(duty[2], 0.0F);
  EXPECT_TRUE(relay);
}

TEST(OmniFirmwareProtocol, AcceptsFourSlotHostFrameAndRejectsLegacyThreeSlotLength)
{
  auto packet = micon_driver_fd::encode_md10c3_packet({0.1F, 0.2F, -0.3F}, {}, 1);
  packet.pop_back();
  uint8_t raw[serial_protocol::kMaximumRawFrameSize]{};
  size_t length = 0;
  ASSERT_TRUE(serial_protocol::cobsDecode(packet.data(), packet.size(), raw, sizeof(raw), length));
  EXPECT_EQ(length, 24U);
  Serial.sent.clear();
  EXPECT_TRUE(processCommand(raw, length));
  EXPECT_FALSE(processCommand(raw, length - sizeof(float)));
  EXPECT_FALSE(Serial.sent.empty());
}

TEST(OmniFirmwareProtocol, FirmwareReplyReachesRosAppliedDutyTopic)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  close(slave_fd);
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("serial_port", std::string(slave_name)),
    rclcpp::Parameter("command_profile", "md10c3_duty"),
  });
  auto driver = std::make_shared<micon_driver_fd::SerialWriter>(options);
  auto io = std::make_shared<rclcpp::Node>("firmware_telemetry_test_io");
  std::vector<float> received;
  auto sub = io->create_subscription<std_msgs::msg::Float32MultiArray>(
    "/micon/applied_duty", 10,
    [&received](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {received = msg->data;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(io);
  Serial.sent.clear();
  applied_pwm[0] = 204;
  applied_pwm[1] = -409;
  applied_pwm[2] = 0;
  uint8_t command[serial_protocol::kHeaderSize] = {1, 2, 42, 0, 17};
  reportStatus(command);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(write(master_fd, Serial.sent.data(), Serial.sent.size()),
      static_cast<ssize_t>(Serial.sent.size()));
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_EQ(received.size(), 3U);
  EXPECT_NEAR(received[0], 204.0 / 2047.0, 1e-6);
  EXPECT_NEAR(received[1], -409.0 / 2047.0, 1e-6);
  EXPECT_FLOAT_EQ(received[2], 0.0F);
  executor.remove_node(io);
  executor.remove_node(driver);
  sub.reset();
  io.reset();
  driver.reset();
  close(master_fd);
  rclcpp::shutdown();
}
