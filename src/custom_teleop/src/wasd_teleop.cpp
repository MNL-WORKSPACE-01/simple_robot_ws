#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kAngularMaxLeft = 0.70;
constexpr double kAngularMaxRight = -0.40;
constexpr double kSteerStep = 0.06;
constexpr double kPublishHz = 20.0;
constexpr double kStatusHz = 1.0;

const std::map<char, double> kSpeedLevels = {
  {'1', 0.10},
  {'2', 0.18},
  {'3', 0.25},
  {'4', 0.35},
  {'5', 0.45},
};

volatile std::sig_atomic_t g_stop_requested = 0;

void signal_handler(int)
{
  g_stop_requested = 1;
}

double clamp(double value, double lo, double hi)
{
  return std::max(lo, std::min(hi, value));
}

void print_help()
{
  std::printf(
    "\n"
    "=========================================\n"
    "  WASD 조향 제어 (C++)\n"
    "=========================================\n"
    "  W / S : 전진 / 후진 유지\n"
    "  A / D : 좌회전 / 우회전 조향 누적\n"
    "  X     : 조향 중립\n"
    "  Space : 속도 정지, 조향 유지\n"
    "  1 ~ 5 : 속도 레벨 변경\n"
    "  Q     : 종료\n"
    "=========================================\n");
  std::fflush(stdout);
}

class TerminalRawMode
{
public:
  explicit TerminalRawMode(int fd) : fd_(fd)
  {
    if (!isatty(fd_)) {
      throw std::runtime_error("wasd_teleop must be run from an interactive terminal");
    }
    if (tcgetattr(fd_, &original_) != 0) {
      throw std::runtime_error(std::string("tcgetattr failed: ") + std::strerror(errno));
    }

    termios raw = original_;
    raw.c_lflag &= static_cast<unsigned int>(~(ECHO | ICANON | IEXTEN));
    raw.c_iflag &= static_cast<unsigned int>(~(IXON | IXOFF | IXANY | ICRNL));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &raw) != 0) {
      throw std::runtime_error(std::string("tcsetattr failed: ") + std::strerror(errno));
    }
    active_ = true;
  }

  ~TerminalRawMode()
  {
    restore();
  }

  void restore()
  {
    if (active_) {
      tcsetattr(fd_, TCSANOW, &original_);
      active_ = false;
    }
  }

private:
  int fd_;
  termios original_{};
  bool active_{false};
};

class WasdTeleop : public rclcpp::Node
{
public:
  WasdTeleop() : Node("wasd_teleop")
  {
    const auto topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_teleop");
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    pub_ = create_publisher<geometry_msgs::msg::Twist>(topic, qos);
  }

  bool handle_key(char key)
  {
    if (key >= 'A' && key <= 'Z') {
      key = static_cast<char>(key - 'A' + 'a');
    }
    if (key == 'q' || key == 3) {
      return false;
    }

    const auto speed_it = kSpeedLevels.find(key);
    if (speed_it != kSpeedLevels.end()) {
      speed_ = speed_it->second;
    } else if (key == 'w') {
      direction_ = 1.0;
    } else if (key == 's') {
      direction_ = -1.0;
    } else if (key == 'a') {
      steer_ = clamp(steer_ + kSteerStep, kAngularMaxRight, kAngularMaxLeft);
    } else if (key == 'd') {
      steer_ = clamp(steer_ - kSteerStep, kAngularMaxRight, kAngularMaxLeft);
    } else if (key == 'x') {
      steer_ = 0.0;
    } else if (key == ' ') {
      direction_ = 0.0;
    }
    return true;
  }

  void publish_cmd()
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = direction_ * speed_;
    msg.angular.z = steer_;
    pub_->publish(msg);
    ++publish_count_;
  }

  void stop()
  {
    pub_->publish(geometry_msgs::msg::Twist{});
  }

  void print_status() const
  {
    std::printf(
      "\r속도: %+0.3f m/s  |  조향: %+0.2f rad/s  |  속도레벨: %0.2f  |  pub: %llu    ",
      direction_ * speed_, steer_, speed_,
      static_cast<unsigned long long>(publish_count_));
    std::fflush(stdout);
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  double speed_{0.10};
  double direction_{0.0};
  double steer_{0.0};
  std::uint64_t publish_count_{0};
};

bool wait_for_key_or_timeout(int fd, std::chrono::steady_clock::duration timeout)
{
  if (timeout < 0ms) {
    timeout = 0ms;
  }
  auto usec = std::chrono::duration_cast<std::chrono::microseconds>(timeout);
  timeval tv;
  tv.tv_sec = static_cast<time_t>(usec.count() / 1000000);
  tv.tv_usec = static_cast<suseconds_t>(usec.count() % 1000000);

  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(fd, &read_set);
  const int ret = select(fd + 1, &read_set, nullptr, nullptr, &tv);
  return ret > 0 && FD_ISSET(fd, &read_set);
}

}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<WasdTeleop>();
    TerminalRawMode terminal(STDIN_FILENO);
    print_help();

    const auto publish_period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / kPublishHz));
    const auto status_period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / kStatusHz));

    auto next_publish = std::chrono::steady_clock::now();
    auto next_status = next_publish;
    bool running = true;

    while (rclcpp::ok() && running && !g_stop_requested) {
      const auto now = std::chrono::steady_clock::now();
      const auto next_event = std::min(next_publish, next_status);
      if (wait_for_key_or_timeout(STDIN_FILENO, next_event - now)) {
        char ch = 0;
        while (read(STDIN_FILENO, &ch, 1) == 1) {
          if (!node->handle_key(ch)) {
            running = false;
            break;
          }
        }
        node->print_status();
      }

      const auto after_wait = std::chrono::steady_clock::now();
      if (after_wait >= next_publish) {
        node->publish_cmd();
        next_publish += publish_period;
        if (next_publish < after_wait - publish_period) {
          next_publish = after_wait + publish_period;
        }
      }
      if (after_wait >= next_status) {
        node->print_status();
        next_status = after_wait + status_period;
      }
    }

    node->stop();
    terminal.restore();
    std::printf("\n");
  } catch (const std::exception & e) {
    std::fprintf(stderr, "\nwasd_teleop error: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
