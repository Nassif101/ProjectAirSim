// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_RAYS_WORKERS_HPP_
#define CORE_SIM_SRC_RAYS_WORKERS_HPP_

#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace microsoft {
namespace projectairsim {

// Threads that wait for work. For work that is there in each step, it would
// take too long to start new ones every time.
class Workers {
 public:
  Workers() {}
  ~Workers();
  Workers(const Workers&) = delete;
  Workers& operator=(const Workers&) = delete;

  // Does something for all numbers below `count` and returns when all are done.
  // Nobody knows in which order, so no number may need the result of another
  // one. Only one thread can call this at a time.
  void Run(int count, const std::function<void(int)>& action);

 private:
  void WaitForWork();
  void Work(std::unique_lock<std::mutex>* lock);

  std::vector<std::thread> threads_;  // there from the first time on
  std::mutex mutex_;
  std::condition_variable has_work_, is_done_;
  const std::function<void(int)>* action_ = nullptr;
  int count_ = 0;
  int next_ = 0;     // the first number that nobody works on
  int working_ = 0;  // how many numbers somebody works on
  bool is_over_ = false;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_RAYS_WORKERS_HPP_
