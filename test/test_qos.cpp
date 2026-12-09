// Copyright 2026 Hatchbed L.L.C.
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
//    * Neither the name of the copyright holder nor the names of its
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

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <hatchbed_common/qos.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using hatchbed_common::qos::compatibleQos;
using hatchbed_common::qos::Offer;

TEST(CompatibleQos, NoPublishersIsPermissive)
{
  const auto p = compatibleQos(Offer{}).get_rmw_qos_profile();
  EXPECT_EQ(p.reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  EXPECT_EQ(p.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(CompatibleQos, ReliableOnlyIfAllReliable)
{
  Offer offer;
  offer.publisher_count = 2;
  offer.all_reliable = true;
  EXPECT_EQ(
    compatibleQos(offer).get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  offer.all_reliable = false;
  EXPECT_EQ(
    compatibleQos(offer).get_rmw_qos_profile().reliability,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
}

TEST(CompatibleQos, TransientLocalOnlyIfAllLatchedAndAllowed)
{
  Offer offer;
  offer.publisher_count = 1;
  offer.all_reliable = true;
  offer.all_transient_local = true;
  offer.max_depth = 1;
  auto p = compatibleQos(offer).get_rmw_qos_profile();
  EXPECT_EQ(p.durability, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  EXPECT_EQ(p.depth, 1u);

  p = compatibleQos(offer, 10, false).get_rmw_qos_profile();
  EXPECT_EQ(p.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
  EXPECT_EQ(p.depth, 10u);

  offer.all_transient_local = false;
  EXPECT_EQ(
    compatibleQos(offer).get_rmw_qos_profile().durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

// End-to-end: an adaptive subscription must receive from every publisher QoS class.
class AdaptiveSubscriptionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // Publishes with the given QoS and returns the number of messages received.
  int run(const rclcpp::QoS & pub_qos, bool publish_before_subscribe)
  {
    static int counter = 0;
    const std::string topic = "/qos_test_" + std::to_string(++counter);
    auto node = std::make_shared<rclcpp::Node>("qos_test_" + std::to_string(counter));
    auto pub = node->create_publisher<std_msgs::msg::String>(topic, pub_qos);

    std_msgs::msg::String msg;
    msg.data = "x";
    if (publish_before_subscribe) {
      pub->publish(msg);
    }

    int received = 0;
    hatchbed_common::qos::AdaptiveSubscription<std_msgs::msg::String>::Options options;
    options.poll_period = std::chrono::milliseconds(100);
    auto sub = hatchbed_common::qos::makeAdaptiveSubscription<std_msgs::msg::String>(
      node.get(), topic,
      [&received](const std_msgs::msg::String::ConstSharedPtr &) {++received;}, options);

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < end && received == 0) {
      if (!publish_before_subscribe) {
        pub->publish(msg);
      }
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return received;
  }
};

TEST_F(AdaptiveSubscriptionTest, ReceivesFromBestEffortPublisher)
{
  EXPECT_GT(run(rclcpp::SensorDataQoS(), false), 0);
}

TEST_F(AdaptiveSubscriptionTest, ReceivesFromReliablePublisher)
{
  EXPECT_GT(run(rclcpp::QoS(10).reliable(), false), 0);
}

TEST_F(AdaptiveSubscriptionTest, ReceivesLatchedSampleFromTransientLocalPublisher)
{
  EXPECT_GT(run(hatchbed_common::qos::latched(), true), 0);
}
