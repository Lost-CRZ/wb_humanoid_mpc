#include "full_ik_solver/input/pico_button_receiver.hpp"

namespace full_ik_solver
{
namespace
{

PicoPostureButtons parseButtons(const sensor_msgs::msg::Joy & msg)
{
  PicoPostureButtons buttons;
  if (msg.buttons.size() > 0) buttons.a = msg.buttons[0] != 0;
  if (msg.buttons.size() > 1) buttons.b = msg.buttons[1] != 0;
  if (msg.buttons.size() > 2) buttons.x = msg.buttons[2] != 0;
  if (msg.buttons.size() > 3) buttons.y = msg.buttons[3] != 0;
  return buttons;
}

void latchRisingEdges(
  const PicoPostureButtons & current,
  const PicoPostureButtons & previous,
  PicoPostureButtons & pending)
{
  pending.a = pending.a || (current.a && !previous.a);
  pending.b = pending.b || (current.b && !previous.b);
  pending.x = pending.x || (current.x && !previous.x);
  pending.y = pending.y || (current.y && !previous.y);
}

}  // namespace

PicoPostureButtons PicoButtonReceiver::updateFromJoy(const sensor_msgs::msg::Joy & msg)
{
  const PicoPostureButtons buttons = parseButtons(msg);

  std::lock_guard<std::mutex> lock(mutex_);
  latchRisingEdges(buttons, latest_levels_, pending_commands_);
  latest_levels_ = buttons;
  return buttons;
}

PicoPostureButtons PicoButtonReceiver::consume()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const PicoPostureButtons buttons = pending_commands_;
  pending_commands_ = PicoPostureButtons{};
  return buttons;
}

}  // namespace full_ik_solver
