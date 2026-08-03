#pragma once

#include <mutex>

#include <sensor_msgs/msg/joy.hpp>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// PicoButtonReceiver owns Pico Joy button parsing.
//
// Input:
// - sensor_msgs::msg::Joy from the ROS wrapper.
//
// Output:
// - PicoPostureButtons command snapshot consumed by FullIkInput.
//
// Main public API:
// - updateFromJoy() parses one Joy message and returns the parsed buttons for
//   optional outer-layer monitoring.
// - consume() returns and clears latched rising-edge button commands.
//
// Target/core function:
// - Keep button layout and consume-once event latching out of the ROS wrapper.
class PicoButtonReceiver
{
public:
  PicoPostureButtons updateFromJoy(const sensor_msgs::msg::Joy & msg);
  PicoPostureButtons consume();

private:
  std::mutex mutex_;
  PicoPostureButtons latest_levels_;
  PicoPostureButtons pending_commands_;
};

}  // namespace full_ik_solver
