#include "full_ik_solver/threading/full_ik_thread_manager.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace full_ik_solver
{

FullIkThreadManager::FullIkThreadManager(double solver_hz, SolveCallback solve_callback)
: solver_hz_(solver_hz),
  solve_callback_(std::move(solve_callback))
{
  if (solver_hz_ <= 0.0) {
    throw std::runtime_error("FullIkThreadManager solver_hz must be positive");
  }
  if (!solve_callback_) {
    throw std::runtime_error("FullIkThreadManager requires a solve callback");
  }
}

FullIkThreadManager::~FullIkThreadManager()
{
  stop();
}

// ============================================================================
// Thread Lifecycle
// ============================================================================

void FullIkThreadManager::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) {
    return;
  }

  running_ = true;
  worker_ = std::thread([this]() { solveLoop(); });
}

void FullIkThreadManager::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) {
      return;
    }
    running_ = false;
  }

  wakeup_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

// ============================================================================
// Input And Output Buffer
// ============================================================================

void FullIkThreadManager::setInput(const FullIkInput & input)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_input_ = input;
    has_input_ = true;
    input_dirty_ = true;
  }

  wakeup_.notify_one();
}

std::optional<FullIkOutput> FullIkThreadManager::latestOutput() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_output_;
}

// ============================================================================
// Worker Loop
// ============================================================================

void FullIkThreadManager::solveLoop()
{
  const std::chrono::duration<double> period(1.0 / solver_hz_);

  while (true) {
    FullIkInput input;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wakeup_.wait_for(lock, period, [this]() { return !running_ || input_dirty_; });
      if (!running_) {
        break;
      }
      if (!has_input_) {
        continue;
      }

      input = latest_input_;
      input_dirty_ = false;
    }

    FullIkOutput output = solve_callback_(input);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_output_ = std::move(output);
    }
  }
}

}  // namespace full_ik_solver
