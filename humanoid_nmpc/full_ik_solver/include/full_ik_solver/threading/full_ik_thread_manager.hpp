#pragma once

#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "full_ik_solver/common.hpp"

namespace full_ik_solver
{

// FullIkThreadManager owns the asynchronous solve loop.
//
// Input:
// - FullIkInput snapshots from the ROS node through setInput().
// - A solve callback supplied by FullIkSolver.
//
// Output:
// - The latest completed FullIkOutput, protected by the manager mutex.
//
// Main public API:
// - start()/stop() control the worker thread lifecycle.
// - setInput() stores the newest input and wakes the worker.
// - latestOutput() returns the last completed output snapshot.
//
// Target/core function:
// - solveLoop() runs the callback at the configured rate or when fresh input
//   arrives. It does not own IK state or robot model state.
class FullIkThreadManager
{
public:
  using SolveCallback = std::function<FullIkOutput(const FullIkInput &)>;

  FullIkThreadManager(double solver_hz, SolveCallback solve_callback);
  ~FullIkThreadManager();

  FullIkThreadManager(const FullIkThreadManager &) = delete;
  FullIkThreadManager & operator=(const FullIkThreadManager &) = delete;

  void start();
  void stop();
  void setInput(const FullIkInput & input);
  std::optional<FullIkOutput> latestOutput() const;

private:
  void solveLoop();

  double solver_hz_ = 100.0;
  SolveCallback solve_callback_;

  mutable std::mutex mutex_;
  std::condition_variable wakeup_;
  std::thread worker_;
  bool running_ = false;
  bool has_input_ = false;
  bool input_dirty_ = false;
  FullIkInput latest_input_;
  std::optional<FullIkOutput> latest_output_;
};

}  // namespace full_ik_solver
