#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace
{

struct TorqueMarginRow
{
  std::string joint_name;
  double total{0.0};
  double limit{0.0};
  double ratio{0.0};
  double margin{0.0};
  std::string state{"OK"};
};

double parseDoubleValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const std::string & key,
  const double fallback)
{
  for (const auto & value : status.values) {
    if (value.key != key) {
      continue;
    }
    try {
      return std::stod(value.value);
    } catch (const std::exception &) {
      return fallback;
    }
  }
  return fallback;
}

std::string parseStringValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const std::string & key,
  const std::string & fallback)
{
  for (const auto & value : status.values) {
    if (value.key == key) {
      return value.value;
    }
  }
  return fallback;
}

std::vector<TorqueMarginRow> parseRows(const diagnostic_msgs::msg::DiagnosticArray & msg)
{
  std::vector<TorqueMarginRow> rows;
  rows.reserve(msg.status.size());
  for (const auto & status : msg.status) {
    TorqueMarginRow row;
    row.joint_name = status.name;
    row.total = parseDoubleValue(status, "total", 0.0);
    row.limit = parseDoubleValue(status, "limit", 0.0);
    row.ratio = parseDoubleValue(status, "ratio", 0.0);
    row.margin = parseDoubleValue(status, "margin", std::numeric_limits<double>::quiet_NaN());
    row.state = parseStringValue(status, "state", status.message.empty() ? "OK" : status.message);
    rows.push_back(std::move(row));
  }
  return rows;
}

}  // namespace

class TorqueMarginMonitorNode final : public rclcpp::Node
{
public:
  TorqueMarginMonitorNode()
  : Node("ulh_torque_margin_monitor_node")
  {
    topic_ = declare_parameter<std::string>("torque_margin_topic", "/g1/ulh_mpc/torque_margin");
    const int64_t requested_top_n = declare_parameter<int64_t>("top_n", 8);
    top_n_ = requested_top_n > 0 ? static_cast<std::size_t>(requested_top_n) : 8U;
    print_rate_hz_ = declare_parameter<double>("print_rate_hz", 5.0);
    if (!std::isfinite(print_rate_hz_) || print_rate_hz_ <= 0.0) {
      throw std::runtime_error("print_rate_hz must be positive and finite");
    }

    subscription_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      topic_, rclcpp::QoS(10),
      [this](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_msg_ = std::move(msg);
      });

    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / print_rate_hz_)),
      [this]() { printLatest(); });
  }

private:
  void printLatest()
  {
    diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      msg = latest_msg_;
    }
    if (msg == nullptr) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Waiting for torque margin diagnostics on %s",
        topic_.c_str());
      return;
    }

    std::vector<TorqueMarginRow> rows = parseRows(*msg);
    std::sort(
      rows.begin(), rows.end(),
      [](const TorqueMarginRow & lhs, const TorqueMarginRow & rhs) {
        return lhs.ratio > rhs.ratio;
      });

    std::size_t displayed_rows = std::min(top_n_, rows.size());
    std::size_t saturated_count = 0;
    std::size_t warning_count = 0;
    double max_ratio = 0.0;
    double min_margin = std::numeric_limits<double>::infinity();
    for (const auto & row : rows) {
      max_ratio = std::max(max_ratio, row.ratio);
      if (std::isfinite(row.margin)) {
        min_margin = std::min(min_margin, row.margin);
      }
      if (row.state == "SAT" || row.ratio >= 0.95) {
        ++saturated_count;
      } else if (row.state == "WARN" || row.ratio >= 0.80) {
        ++warning_count;
      }
    }
    while (displayed_rows < rows.size() && (rows[displayed_rows].state == "SAT" || rows[displayed_rows].ratio >= 0.95)) {
      ++displayed_rows;
    }

    const rclcpp::Time stamp(msg->header.stamp);
    std::ostringstream output;
    output << std::fixed << std::setprecision(3);
    output << "\ntime " << stamp.seconds() << " | worst torque margins | top " << displayed_rows
           << "\n";
    output << "  " << std::left << std::setw(28) << "joint" << std::right << std::setw(9)
           << "total" << std::setw(9) << "limit" << std::setw(9) << "ratio" << std::setw(9)
           << "margin" << "   state\n";

    for (std::size_t i = 0; i < displayed_rows; ++i) {
      const auto & row = rows[i];
      output << "  " << std::left << std::setw(28) << row.joint_name << std::right
             << std::setw(9) << row.total << std::setw(9) << row.limit << std::setw(9)
             << row.ratio << std::setw(9) << row.margin << "   " << row.state << "\n";
    }
    output << "  max=" << max_ratio << " SAT joints=" << saturated_count
           << " WARN joints=" << warning_count;
    if (std::isfinite(min_margin)) {
      output << " min_margin=" << min_margin << "Nm";
    }
    output << "\n";

    std::cout << output.str() << std::flush;
  }

  std::string topic_;
  std::size_t top_n_{8};
  double print_rate_hz_{5.0};
  std::mutex mutex_;
  diagnostic_msgs::msg::DiagnosticArray::SharedPtr latest_msg_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TorqueMarginMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
