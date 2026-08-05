#pragma once

#include <algorithm>
#include <stdexcept>

namespace ulh_low_level_controller
{

template<typename Scalar>
class PDControllerTpl
{
public:
  PDControllerTpl(const Scalar p, const Scalar d, const Scalar max)
  : p_(p), d_(d), max_(max)
  {
    if (max < Scalar{}) {
      throw std::invalid_argument("PDControllerTpl max effort must be non-negative");
    }
  }

  Scalar compute(
    const Scalar desired_position,
    const Scalar current_position,
    const Scalar desired_velocity,
    const Scalar current_velocity) const
  {
    const Scalar position_error = desired_position - current_position;
    const Scalar velocity_error = desired_velocity - current_velocity;
    return saturate(p_ * position_error + d_ * velocity_error);
  }

  Scalar compute(const Scalar desired_position, const Scalar current_position) const
  {
    return compute(desired_position, current_position, Scalar{}, Scalar{});
  }

  void setGains(const Scalar p, const Scalar d)
  {
    p_ = p;
    d_ = d;
  }

  void setMax(const Scalar max)
  {
    if (max < Scalar{}) {
      throw std::invalid_argument("PDControllerTpl max effort must be non-negative");
    }
    max_ = max;
  }

  Scalar p() const { return p_; }
  Scalar d() const { return d_; }
  Scalar max() const { return max_; }

private:
  Scalar saturate(const Scalar value) const
  {
    return std::clamp(value, -max_, max_);
  }

  Scalar p_{};
  Scalar d_{};
  Scalar max_{};
};

using PDController = PDControllerTpl<double>;

}  // namespace ulh_low_level_controller
