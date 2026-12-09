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

#ifndef HATCHBED_COMMON__QOS_H_
#define HATCHBED_COMMON__QOS_H_

/**
 * QoS helpers.
 *
 * Publisher profiles: use one of the named profiles below so a topic's data class
 * decides its QoS, not the individual node.
 *
 *   sensorData()  - high rate sensor streams (best-effort, volatile, shallow)
 *   latched()     - last-value topics such as maps, targets, status flags
 *                   (reliable, transient_local, depth 1)
 *   reliable()    - commands and state (reliable, volatile)
 *
 * Subscribers on topics whose publisher is not known at compile time should use
 * AdaptiveSubscription. It inspects the publishers actually present on the topic and
 * picks the strongest profile every one of them can satisfy:
 *
 *   reliability: reliable only if ALL publishers are reliable, otherwise best-effort
 *   durability:  transient_local only if ALL publishers are transient_local, otherwise
 *                volatile (a transient_local subscriber cannot match a volatile publisher)
 *
 * With no publishers yet it starts best-effort/volatile (matches everything) and is
 * re-evaluated periodically, so a latched publisher that appears later is picked up and
 * its last sample is delivered.
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace hatchbed_common {
namespace qos {

/// High-rate sensor stream profile.
inline rclcpp::QoS sensorData(size_t depth = 5)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).best_effort().durability_volatile();
}

/// Last-value (latched) profile for maps, targets, status flags.
inline rclcpp::QoS latched()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
}

/// Reliable, volatile profile for commands and state.
inline rclcpp::QoS reliable(size_t depth = 10)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().durability_volatile();
}

/// Summary of what a set of publishers offers.
struct Offer
{
  size_t publisher_count = 0;
  bool all_reliable = false;
  bool all_transient_local = false;
  size_t max_depth = 0;
};

inline Offer summarize(const std::vector<rclcpp::TopicEndpointInfo> & publishers)
{
  Offer offer;
  offer.publisher_count = publishers.size();
  if (publishers.empty()) {
    return offer;
  }
  offer.all_reliable = true;
  offer.all_transient_local = true;
  for (const auto & pub : publishers) {
    const rclcpp::QoS qos = pub.qos_profile();
    const auto & profile = qos.get_rmw_qos_profile();
    offer.all_reliable = offer.all_reliable &&
      profile.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    offer.all_transient_local = offer.all_transient_local &&
      profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    if (profile.depth > offer.max_depth) {
      offer.max_depth = profile.depth;
    }
  }
  return offer;
}

/**
 * Pick a subscriber QoS that is compatible with every publisher in `offer`.
 *
 * @param offer         Summary of the publishers currently on the topic.
 * @param default_depth History depth used for non-latched subscriptions.
 * @param allow_latched If false, never request transient_local (the subscriber does not
 *                      want the last sample replayed on connect).
 */
inline rclcpp::QoS compatibleQos(
  const Offer & offer, size_t default_depth = 10, bool allow_latched = true)
{
  const bool latched = allow_latched && offer.all_transient_local;
  const size_t depth = latched ? std::max<size_t>(1, offer.max_depth) : default_depth;
  rclcpp::QoS qos{rclcpp::KeepLast(depth)};
  if (offer.all_reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  if (latched) {
    qos.transient_local();
  } else {
    qos.durability_volatile();
  }
  return qos;
}

/// Non-template base so owners can hold any AdaptiveSubscription type.
class AdaptiveSubscriptionBase
{
public:
  virtual ~AdaptiveSubscriptionBase() = default;
};

/**
 * Subscription that adapts its QoS to the publishers present on the topic.
 *
 * NodeT may be rclcpp::Node or rclcpp_lifecycle::LifecycleNode. The node must outlive
 * this object (it is normally a member of, or owner of, the node).
 */
template<typename MsgT, typename NodeT = rclcpp::Node>
class AdaptiveSubscription : public AdaptiveSubscriptionBase
{
public:
  using Callback = std::function<void (const typename MsgT::ConstSharedPtr &)>;

  struct Options
  {
    size_t depth = 10;                       // history depth when not latched
    bool allow_latched = true;               // accept transient_local when offered
    std::chrono::milliseconds poll_period{1000};
    rclcpp::SubscriptionOptions subscription_options;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group;
  };

  AdaptiveSubscription(
    NodeT * node, const std::string & topic, Callback callback, const Options & options)
  : node_(node), topic_(topic), callback_(std::move(callback)), options_(options)
  {
    graph_ = node_->get_node_graph_interface();
    resolved_topic_ = node_->get_node_topics_interface()->resolve_topic_name(topic_);
    update();
    timer_ = node_->create_wall_timer(
      options_.poll_period, [this]() {update();}, options_.timer_callback_group);
  }

  /// QoS of the currently active subscription.
  rclcpp::QoS currentQos() const {return current_qos_;}

private:
  static bool same(const rclcpp::QoS & a, const rclcpp::QoS & b)
  {
    const auto & pa = a.get_rmw_qos_profile();
    const auto & pb = b.get_rmw_qos_profile();
    return pa.reliability == pb.reliability && pa.durability == pb.durability &&
           pa.depth == pb.depth;
  }

  void update()
  {
    const Offer offer = summarize(graph_->get_publishers_info_by_topic(resolved_topic_));
    const rclcpp::QoS desired = compatibleQos(offer, options_.depth, options_.allow_latched);
    if (sub_ && same(desired, current_qos_)) {
      return;
    }

    // Create the replacement before dropping the old subscription.
    auto new_sub = node_->template create_subscription<MsgT>(
      topic_, desired, callback_, options_.subscription_options);
    sub_ = new_sub;
    current_qos_ = desired;

    const auto & p = desired.get_rmw_qos_profile();
    RCLCPP_INFO(
      node_->get_logger(), "[qos] '%s': %zu publisher(s), subscribing %s %s depth %zu.",
      resolved_topic_.c_str(), offer.publisher_count,
      p.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE ? "reliable" : "best_effort",
      p.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL ? "transient_local" : "volatile",
      p.depth);
  }

  NodeT * node_;
  std::string topic_;
  std::string resolved_topic_;
  Callback callback_;
  Options options_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
  rclcpp::QoS current_qos_{rclcpp::KeepLast(1)};
  rclcpp::TimerBase::SharedPtr timer_;
};

/// Convenience factory; deduces the node type.
template<typename MsgT, typename NodeT>
std::shared_ptr<AdaptiveSubscription<MsgT, NodeT>> makeAdaptiveSubscription(
  NodeT * node, const std::string & topic,
  typename AdaptiveSubscription<MsgT, NodeT>::Callback callback,
  const typename AdaptiveSubscription<MsgT, NodeT>::Options & options =
  typename AdaptiveSubscription<MsgT, NodeT>::Options())
{
  return std::make_shared<AdaptiveSubscription<MsgT, NodeT>>(
    node, topic, std::move(callback), options);
}

}  // namespace qos
}  // namespace hatchbed_common

#endif  // HATCHBED_COMMON__QOS_H_
