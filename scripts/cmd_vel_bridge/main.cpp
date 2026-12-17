// One Twist subscription, one Twist publisher. The supervisor owns the run and Wi-Fi checks.
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sys/socket.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <thread>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;
using Clock = std::chrono::steady_clock;
using Endpoint = rclcpp::TopicEndpointInfo;
constexpr auto guard_timeout = 1000ms;
constexpr auto zero_hold_timeout = 400ms;
constexpr auto input_timeout = 1500ms;
constexpr auto stamp_max_age = 1000ms;
constexpr auto stamp_max_future = 100ms;
constexpr auto topic = "/cmd_vel";
constexpr auto type = "geometry_msgs/msg/Twist";
volatile std::sig_atomic_t stopping = 0;
const bool panel = std::getenv("MPPI_BRIDGE_PANEL") != nullptr;

void require(bool ok, const std::string &reason) {
  if (!ok) throw std::runtime_error(reason);
}

std::string name(const Endpoint &ep) {
  return ep.node_namespace() + (ep.node_namespace() == "/" ? "" : "/") + ep.node_name();
}

struct Domain {
  rclcpp::Context::SharedPtr ctx = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  Domain(int id, const char *node_name) {
    rclcpp::InitOptions opts;
    opts.set_domain_id(id);
    opts.auto_initialize_logging(id == 52);
    ctx->init(0, nullptr, opts);
    node = std::make_shared<rclcpp::Node>(node_name, rclcpp::NodeOptions()
      .context(ctx).use_global_arguments(false).enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false));
  }
  ~Domain() {
    node.reset();
    ctx->shutdown("bridge stopped");
  }
};

// Timestamped datagrams prevent a stalled supervisor from leaving a backlog of valid permits.
struct Guard {
  int fd;
  int64_t heartbeat = 0;
  void check() {
    int64_t value;
    while (true) {
      auto n = recv(fd, &value, sizeof(value), MSG_DONTWAIT);
      if (n < 0 && errno == EAGAIN) break;
      require(n == sizeof(value) && value > 0, "导航停止或监管进程已退出");
      heartbeat = value;
    }
    require(!stopping, "手动停止");
    const auto age = Clock::now().time_since_epoch() - std::chrono::nanoseconds(heartbeat);
    require(age >= 0ns && age < guard_timeout, "导航或网络检查超时");
  }
};

std::array<uint8_t, RMW_GID_STORAGE_SIZE> discover_source_and_check_conflict(
    rclcpp::Node &src, rclcpp::Node &dst, Guard &guard) {
  const auto min_settle = Clock::now() + 500ms;
  const auto deadline = Clock::now() + 4s;
  while (Clock::now() < deadline) {
    guard.check();
    require(dst.count_publishers(topic) == 0, "目标域已有 /cmd_vel 发布者");
    const auto writers = src.get_publishers_info_by_topic(topic);
    if (Clock::now() >= min_settle && writers.size() == 1 &&
        name(writers.front()) == "/keep_alive_zero" && writers.front().topic_type() == type) {
      return writers.front().endpoint_gid();
    }
    std::this_thread::sleep_for(25ms);
  }
  require(dst.count_publishers(topic) == 0, "目标域已有 /cmd_vel 发布者");
  const auto writers = src.get_publishers_info_by_topic(topic);
  require(writers.size() == 1 && name(writers.front()) == "/keep_alive_zero" &&
          writers.front().topic_type() == type, "52 域速度源不唯一或类型错误");
  return writers.front().endpoint_gid();
}

void bridge(Guard &guard, int target_domain) {
  guard.check();
  Domain src(52, "mppi_velocity_input");
  Domain dst(target_domain, "mppi_velocity_output");
  const auto source_gid = discover_source_and_check_conflict(*src.node, *dst.node, guard);
  guard.check();
  auto qos = rclcpp::QoS(1).reliable().durability_volatile();
  auto output_qos = qos;
  // Match keep_zero.py's proven ROS 2 QoS (infinite lifespan/deadline/liveliness).
  // Never set a short DDS lifespan on Domain 42: Jetson and the TITA dog have
  // unsynchronized wall clocks on the offline hotspot, so a 500ms lifespan causes
  // the dog's DDS stack to silently drop every /cmd_vel packet as expired.
  const rmw_time_t infinite = RMW_DURATION_INFINITE;
  output_qos.deadline(infinite).liveliness_lease_duration(infinite).lifespan(infinite);
  require(dst.node->count_publishers(topic) == 0, "目标域速度发布冲突");
  auto sub = src.node->create_subscription<Twist>(topic, qos, [](Twist::ConstSharedPtr) {});
  auto pub = dst.node->create_publisher<Twist>(topic, output_qos);
  if (panel) std::cout << "MPPI_ARMING" << std::endl;
  else std::cout << "正在等待 52 域连续零速，通过后直接向 " << target_domain
                 << " 域发布 /cmd_vel…" << std::endl;
  auto started = Clock::now(), last = started, zero_start = started, last_hold_zero = started;
  auto last_sub_report = started - 10s;
  bool active = false, zero_seen = false;
  uint64_t published_frames = 0;
  std::string last_sub_summary = "__unset__";
  auto report_subscribers = [&](bool force) {
    const auto now_t = Clock::now();
    if (!force && now_t - last_sub_report < 500ms) return;
    last_sub_report = now_t;
    const size_t matched = pub->get_subscription_count();
    const auto subs = dst.node->get_subscriptions_info_by_topic(topic);
    std::string names;
    for (const auto &ep : subs) {
      if (ep.topic_type() != type) continue;
      if (!names.empty()) names += ",";
      names += name(ep);
    }
    const std::string summary = std::to_string(matched) + (names.empty() ? "" : (" " + names));
    if (!force && summary == last_sub_summary) return;
    last_sub_summary = summary;
    if (panel) {
      std::cout << "MPPI_SUBS " << summary << std::endl;
    } else {
      std::cout << target_domain << " 域 /cmd_vel 已匹配订阅者=" << matched
                << (names.empty() ? "（仍在持续发布）" : (" [" + names + "]")) << std::endl;
    }
  };
  // Humble rmw_cyclonedds uses a GUID in the graph, but a publication handle
  // in MessageInfo. Pin them independently during the zero-only handshake.
  rmw_gid_t sample_gid{};
  int64_t previous_stamp = 0;
  try {
    for (;;) {
      guard.check();
      const auto now = Clock::now();
      require(active || now - started < 8s, "未收到 52 域连续零速");
      if (zero_seen || active) {
        const auto silent = now - last;
        require(silent < input_timeout, "52 域速度输入超时");
        // keep_zero.py has a ~300-350ms handover gap when smoothed cmd stops.
        // Emit fail-safe zero during brief pauses instead of dropping the bridge.
        if (active && silent >= zero_hold_timeout && now - last_hold_zero >= 50ms) {
          const auto outputs = dst.node->get_publishers_info_by_topic(topic);
          require(outputs.size() == 1 && name(outputs.front()) == dst.node->get_fully_qualified_name(),
                  "目标域速度发布冲突");
          pub->publish(Twist{});
          ++published_frames;
          last_hold_zero = now;
        }
      }
      if (active) report_subscribers(false);
      Twist msg;
      rclcpp::MessageInfo info;
      if (!sub->take(msg, info)) {
        std::this_thread::sleep_for(3ms);
        continue;
      }
      const auto &meta = info.get_rmw_message_info();
      const auto sources = src.node->get_publishers_info_by_topic(topic);
      require(sources.size() == 1 && sources.front().endpoint_gid() == source_gid &&
              sub->get_publisher_count() == 1, "52 域速度源发生变化");
      if (!sample_gid.implementation_identifier) {
        sample_gid = meta.publisher_gid;
        require(std::any_of(std::begin(sample_gid.data), std::end(sample_gid.data),
                            [](auto byte) { return byte != 0; }), "速度源标识无效");
      }
      require(std::equal(std::begin(sample_gid.data), std::end(sample_gid.data),
                         meta.publisher_gid.data), "收到其他发布者的速度");
      const auto outputs = dst.node->get_publishers_info_by_topic(topic);
      require(outputs.size() == 1 && name(outputs.front()) == dst.node->get_fully_qualified_name(),
              "目标域速度发布冲突");
      bool zero = true;
      for (double v : {msg.linear.x, msg.linear.y, msg.linear.z,
                       msg.angular.x, msg.angular.y, msg.angular.z}) {
        require(std::isfinite(v), "收到无效速度");
        zero &= v == 0;
      }
      guard.check();
      const auto age = std::chrono::system_clock::now().time_since_epoch() -
                       std::chrono::nanoseconds(meta.source_timestamp);
      require(meta.source_timestamp > 0 && meta.source_timestamp >= previous_stamp &&
              age >= -stamp_max_future && age < stamp_max_age,
              "速度源时间戳无效、倒退或过期");
      previous_stamp = meta.source_timestamp;
      last = now;
      if (!active) {
        require(zero, "请先取消导航目标，确保静止后重新开启桥接");
        if (!zero_seen) zero_start = now;
        zero_seen = true;
        if (now - zero_start < 500ms) continue;
        active = true;
        if (panel) std::cout << "MPPI_ACTIVE" << std::endl;
        else std::cout << "桥接已开启 /cmd_vel 52 → " << target_domain
                       << "（直接发布，无需等待底盘先订阅），Ctrl+C 停止" << std::endl;
        report_subscribers(true);
      }
      pub->publish(msg);
      ++published_frames;
    }
  } catch (...) {
    if (active) {
      for (int i = 0; i < 6; ++i) {
        pub->publish(Twist{});
        std::this_thread::sleep_for(50ms);
      }
      std::cerr << "本次累计转发 " << published_frames << " 帧（已补发 6 帧零速）" << std::endl;
    }
    throw;
  }
}

int main(int argc, char **argv) {
  if (argc != 3 || !std::getenv("CYCLONEDDS_URI")) return 2;
  for (int sig : {SIGINT, SIGTERM, SIGHUP}) std::signal(sig, [](int) { stopping = 1; });
  try {
    Guard guard{std::stoi(argv[1])};
    const int domain = std::stoi(argv[2]);
    require(domain == 42 || domain == 53, "目标域错误");
    bridge(guard, domain);
  } catch (const std::exception &e) {
    std::cerr << "桥接关闭，" << e.what() << std::endl;
    return stopping ? 0 : 1;
  }
}
