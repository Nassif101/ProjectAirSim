// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "workers.hpp"

#include <algorithm>

namespace microsoft {
namespace projectairsim {

namespace {

// Other programs and the pictures need some cores, too
int GetThreadCount() {
  const int cores = static_cast<int>(std::thread::hardware_concurrency());
  return std::max(0, std::min(cores - 2, 7));
}

}  // namespace

Workers::~Workers() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_over_ = true;
  }
  has_work_.notify_all();
  for (auto& thread : threads_) thread.join();
}

void Workers::Run(int count, const std::function<void(int)>& action) {
  if (count <= 1) {
    if (count == 1) action(0);
    return;
  }
  if (threads_.empty()) {
    for (int i = GetThreadCount(); i > 0; --i)
      threads_.emplace_back([this]() { WaitForWork(); });
  }

  std::unique_lock<std::mutex> lock(mutex_);
  action_ = &action;
  count_ = count;
  next_ = 0;
  has_work_.notify_all();
  Work(&lock);
  is_done_.wait(lock, [this]() { return working_ == 0; });
}

void Workers::WaitForWork() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    has_work_.wait(lock, [this]() { return is_over_ || next_ < count_; });
    if (is_over_) return;
    Work(&lock);
    if (working_ == 0) is_done_.notify_all();
  }
}

void Workers::Work(std::unique_lock<std::mutex>* lock) {
  while (next_ < count_) {
    const int number = next_++;
    ++working_;
    lock->unlock();
    (*action_)(number);
    lock->lock();
    --working_;
  }
}

}  // namespace projectairsim
}  // namespace microsoft
