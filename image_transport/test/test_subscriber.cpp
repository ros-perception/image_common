// Copyright (c) 2018 Open Source Robotics Foundation, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/utilities.hpp"

#include "image_transport/image_transport.hpp"

#include "utils.hpp"

class TestSubscriber : public ::testing::Test
{
protected:
  void SetUp()
  {
    node_ = rclcpp::Node::make_shared("test_subscriber");
  }

  rclcpp::Node::SharedPtr node_;
};
TEST_F(TestSubscriber, construction_and_destruction) {
  std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn =
    [](const auto & msg) {(void)msg;};

  auto sub = image_transport::create_subscription(*node_, "camera/image", fcn, "raw",
    rclcpp::SystemDefaultsQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.spin_node_some(node_->get_node_base_interface());
}

TEST_F(TestSubscriber, shutdown) {
  std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn =
    [](const auto & msg) {(void)msg;};

  auto sub = image_transport::create_subscription(*node_, "camera/image", fcn, "raw",
    rclcpp::SystemDefaultsQoS());
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers("camera/image"), 1u);
  sub.shutdown();
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers("camera/image"),
    0u);
}

TEST_F(TestSubscriber, camera_sub_shutdown) {
  std::function<void(
      const sensor_msgs::msg::Image::ConstSharedPtr &,
      const sensor_msgs::msg::CameraInfo::ConstSharedPtr &)> fcn =
    [](const auto & msg, const auto &) {(void)msg;};

  auto sub = image_transport::create_camera_subscription(*node_, "camera/image", fcn, "raw",
    rclcpp::SystemDefaultsQoS());
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers("camera/image"), 1u);
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers("camera/camera_info"), 1u);
  sub.shutdown();
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers("camera/image"),
    0u);
  EXPECT_EQ(node_->get_node_graph_interface()->count_subscribers(
    "camera/camera_info"), 0u);
}

TEST_F(TestSubscriber, camera_sub_shutdown_unsynchronized) {
  using namespace std::chrono_literals;

  std::function<void(
      const sensor_msgs::msg::Image::ConstSharedPtr &,
      const sensor_msgs::msg::CameraInfo::ConstSharedPtr &)> fcn =
    [](const auto & msg, const auto &) {(void)msg;};

  auto sub = image_transport::create_camera_subscription(*node_, "camera/image", fcn, "raw",
    rclcpp::SystemDefaultsQoS());
  EXPECT_NE(static_cast<void *>(sub), nullptr);
  EXPECT_EQ(sub.getInfoTopic(), "/camera/camera_info");

  // Publish images without camera_info, so that the topics look unsynchronized.
  auto pub = node_->create_publisher<sensor_msgs::msg::Image>(
    "camera/image", rclcpp::SystemDefaultsQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());

  auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < 500ms) {
    pub->publish(sensor_msgs::msg::Image());
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  sub.shutdown();
  EXPECT_EQ(static_cast<void *>(sub), nullptr);
  EXPECT_EQ(sub.getInfoTopic(), "");
  EXPECT_EQ(sub.getNumPublishers(), 0u);

  // The synchronization check runs every second.
  // It must not use the subscriptions after shutdown().
  start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < 1500ms) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
}

TEST_F(TestSubscriber, callback_groups) {
  using namespace std::chrono_literals;

  // Create a publisher node.
  auto node_publisher = rclcpp::Node::make_shared(
    "image_publisher",
    rclcpp::NodeOptions());

  image_transport::ImageTransport it_publisher(*node_publisher);
  image_transport::Publisher pub = it_publisher.advertise("camera/image", 1);

  auto msg = sensor_msgs::msg::Image();
  auto base_node_interface = node_publisher->get_node_base_interface();
  auto base_timers_interface = node_publisher->get_node_timers_interface();
  auto timer = rclcpp::create_wall_timer(
    100ms,
    [&]() {pub.publish(msg);},
    nullptr,
    base_node_interface.get(),
    base_timers_interface.get());

  // Create a subscriber to read the images.
  std::atomic<bool> flag_1 = false;
  std::atomic<bool> flag_2 = false;
  std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn1 =
    [&](const auto & msg) {
      (void)msg;
      flag_1 = true;
      std::this_thread::sleep_for(1s);
    };
  std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn2 =
    [&](const auto & msg) {
      (void)msg;
      flag_2 = true;
      std::this_thread::sleep_for(1s);
    };

    auto cb_group =
    node_->get_node_base_interface()->create_callback_group(
    rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = cb_group;

    image_transport::ImageTransport it(*node_);

    auto subscriber_1 = it.subscribe("camera/image", 1, fcn1, nullptr, nullptr, sub_options);
    auto subscriber_2 = it.subscribe("camera/image", 1, fcn2, nullptr, nullptr, sub_options);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node_->get_node_base_interface());
    executor.add_node(node_publisher->get_node_base_interface());
    // Both callbacks should be executed and the flags should be set.
    std::thread executor_thread([&]() {executor.spin();});

    // The callbacks sleep for 5 seconds and mutually exclusive callbacks should be blocked.
    // However, because of the the multithreaded executor and renentrant callback group,
    // the flags should be set, as the callbacks should be in different threads.
    auto timeout_elapsed = 0.0s;
    auto sleep_duration = 0.1s;
    auto timeout = 0.5s;

    while (!(flag_1 && flag_2)) {
    std::this_thread::sleep_for(sleep_duration);
    timeout_elapsed += sleep_duration;
    }
    executor.cancel();
    executor_thread.join();

    EXPECT_LT(timeout_elapsed, timeout);
}

TEST_F(TestSubscriber, callback_groups_custom_qos) {
    using namespace std::chrono_literals;

    // Create a publisher node.
    auto node_publisher = rclcpp::Node::make_shared(
      "image_publisher",
      rclcpp::NodeOptions());

    image_transport::ImageTransport it_publisher(*node_publisher);
    image_transport::Publisher pub = it_publisher.advertise(
      "camera/image",
      rclcpp::SensorDataQoS());

    auto msg = sensor_msgs::msg::Image();
    auto base_node_interface = node_publisher->get_node_base_interface();
    auto base_timers_interface = node_publisher->get_node_timers_interface();
    auto timer = rclcpp::create_wall_timer(
      100ms,
    [&]() {pub.publish(msg);},
      nullptr,
      base_node_interface.get(),
      base_timers_interface.get());

    // Create a subscriber to read the images.
    std::atomic<bool> flag_1 = false;
    std::atomic<bool> flag_2 = false;
    std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn1 =
    [&](const auto & msg) {
      (void)msg;
      flag_1 = true;
      std::this_thread::sleep_for(1s);
    };
    std::function<void(const sensor_msgs::msg::Image::ConstSharedPtr & msg)> fcn2 =
    [&](const auto & msg) {
      (void)msg;
      flag_2 = true;
      std::this_thread::sleep_for(1s);
    };

    auto cb_group =
    node_->get_node_base_interface()->create_callback_group(
    rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = cb_group;

    image_transport::ImageTransport it(*node_);

  auto subscriber_1 = it.subscribe(
    "camera/image", rclcpp::SensorDataQoS(), fcn1, nullptr,
    nullptr, sub_options);
  auto subscriber_2 = it.subscribe(
    "camera/image", rclcpp::SensorDataQoS(), fcn2, nullptr,
    nullptr, sub_options);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node_->get_node_base_interface());
    executor.add_node(node_publisher->get_node_base_interface());
    // Both callbacks should be executed and the flags should be set.
    std::thread executor_thread([&]() {executor.spin();});

    // The callbacks sleep for 5 seconds and mutually exclusive callbacks should be blocked.
    // However, because of the the multithreaded executor and renentrant callback group,
    // the flags should be set, as the callbacks should be in different threads.
    auto timeout_elapsed = 0.0s;
    auto sleep_duration = 0.1s;
    auto timeout = 0.5s;

    while (!(flag_1 && flag_2)) {
    std::this_thread::sleep_for(sleep_duration);
    timeout_elapsed += sleep_duration;
    }
    executor.cancel();
    executor_thread.join();

    EXPECT_LT(timeout_elapsed, timeout);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
