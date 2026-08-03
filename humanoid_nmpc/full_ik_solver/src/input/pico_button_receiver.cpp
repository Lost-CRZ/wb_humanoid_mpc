#include "full_ik_solver/input/pico_button_receiver.hpp"

namespace full_ik_solver
{

PicoPostureButtons PicoButtonReceiver::updateFromJoy(const sensor_msgs::msg::Joy & msg)
{
  PicoPostureButtons buttons;
  if (msg.buttons.size() > 0) buttons.a = msg.buttons[0] != 0;
  if (msg.buttons.size() > 1) buttons.b = msg.buttons[1] != 0;
  if (msg.buttons.size() > 2) buttons.x = msg.buttons[2] != 0;
  if (msg.buttons.size() > 3) buttons.y = msg.buttons[3] != 0;

  std::lock_guard<std::mutex> lock(mutex_);
  latest_buttons_ = buttons;
  return buttons;
}

PicoPostureButtons PicoButtonReceiver::consume()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const PicoPostureButtons buttons = latest_buttons_;
  latest_buttons_ = PicoPostureButtons{};
  return buttons;
}

}  // namespace full_ik_solver
