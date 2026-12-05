// RSF (GNSS 時刻) のスタンプと PC の受信時刻の組を chrony の SHM 基準時計へ渡し, PC の時計を RSF に合わせる.
// chrony 側の設定は config/chrony_rsf.conf.
#include <sys/ipc.h>
#include <sys/shm.h>
#include <time.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace rsf_bringup
{

// ntpd / chrony の SHM 基準時計の共有メモリ
struct ShmTime
{
  int mode;
  volatile int count;
  time_t clock_sec;
  int clock_usec;
  time_t receive_sec;
  int receive_usec;
  int leap;
  int precision;
  int nsamples;
  volatile int valid;
  unsigned clock_nsec;
  unsigned receive_nsec;
  int dummy[8];
};

class RsfTimeSource : public rclcpp::Node
{
public:
  RsfTimeSource()
  : Node("rsf_time_source"),
    unit_(declare_parameter<int>("shm_unit", 2)),
    max_offset_(declare_parameter<double>("max_offset", 10.0)),
    max_step_(declare_parameter<double>("max_step", 0.1))
  {
    subscription_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      declare_parameter<std::string>("topic", "/rsf/nav_sat_fix"), rclcpp::SensorDataQoS(),
      std::bind(&RsfTimeSource::on_fix, this, std::placeholders::_1));
  }

private:
  static double seconds(const timespec & t) {return t.tv_sec + t.tv_nsec * 1e-9;}

  bool attach()
  {
    if (shm_) {
      return true;
    }
    // chrony と同じ鍵. どちらが先に起動しても同じ領域を使う
    int id = shmget(0x4e545030 + unit_, sizeof(ShmTime), IPC_CREAT | 0666);
    void * address = id < 0 ? reinterpret_cast<void *>(-1) : shmat(id, nullptr, 0);
    if (address == reinterpret_cast<void *>(-1)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "cannot open the chrony SHM unit %d: %s", unit_,
        strerror(errno));
      return false;
    }
    shm_ = static_cast<ShmTime *>(address);
    return true;
  }

  void on_fix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
  {
    timespec received;
    clock_gettime(CLOCK_REALTIME, &received);
    timespec stamp{msg->header.stamp.sec, static_cast<long>(msg->header.stamp.nanosec)};
    const double offset = seconds(received) - seconds(stamp);
    // RSF の時計が飛んだ (受信間隔とスタンプ間隔が合わない) ときは, その 1 個を渡さない
    const double step = has_last_ ? (seconds(received) - last_received_) - (seconds(stamp) - last_stamp_) : 0.0;
    // 接続直後の 1 個目は RSF 側に溜まっていた古いデータで, スタンプが約 1 秒古い. 比べる相手が無いので渡さない
    const bool first = !has_last_;
    has_last_ = true;
    last_received_ = seconds(received);
    last_stamp_ = seconds(stamp);

    const char * reason = nullptr;
    if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
      reason = "no GNSS fix";
    } else if (std::fabs(offset) > max_offset_) {
      reason = "RSF stamp is too far from the PC clock";
    } else if (std::fabs(step) > max_step_) {
      reason = "RSF stamp or PC clock jumped";
    }
    if (first) {
      return;
    }
    if (reason) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "not feeding chrony: %s (PC - RSF = %+.3f s, step %+.3f s)",
        reason, offset, step);
      return;
    }
    if (!attach()) {
      return;
    }
    shm_->mode = 1;
    shm_->valid = 0;
    shm_->count = shm_->count + 1;
    shm_->clock_sec = stamp.tv_sec;
    shm_->clock_usec = stamp.tv_nsec / 1000;
    shm_->clock_nsec = stamp.tv_nsec;
    shm_->receive_sec = received.tv_sec;
    shm_->receive_usec = received.tv_nsec / 1000;
    shm_->receive_nsec = received.tv_nsec;
    shm_->leap = 0;
    shm_->precision = -10;
    shm_->count = shm_->count + 1;
    shm_->valid = 1;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 60000, "feeding chrony: PC - RSF = %+.3f s", offset);
  }

  int unit_;
  double max_offset_;
  double max_step_;
  ShmTime * shm_{nullptr};
  bool has_last_{false};
  double last_received_{0.0};
  double last_stamp_{0.0};
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subscription_;
};

}  // namespace rsf_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rsf_bringup::RsfTimeSource>());
  rclcpp::shutdown();
  return 0;
}
