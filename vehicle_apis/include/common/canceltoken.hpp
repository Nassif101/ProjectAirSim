// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef MULTIROTOR_API_INCLUDE_COMMON_CANCELTOKEN_HPP_
#define MULTIROTOR_API_INCLUDE_COMMON_CANCELTOKEN_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

#include "core_sim/clock.hpp"

namespace microsoft {
namespace projectairsim {

// Lets one call at a time command a vehicle. A cancel ends all calls that came
// before it, and so does a newer call that takes over.
//
// The simulation can also run the calls in step: it stands still while a call
// does its work and goes on when the call waits for its next turn.
class CancelToken {
 public:
  void Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    // A call that holds the token stays cancelled
    if (depth_ == 0) cancelled_ticket_ = current_ticket_ - 1;
    is_complete_ = false;
    recursion_count_ = 0;
  }

  bool IsCancelled() const { return current_ticket_ <= cancelled_ticket_; }

  void Cancel() {
    std::lock_guard<std::mutex> lock(mutex_);
    cancelled_ticket_ = last_ticket_;
    changed_.notify_all();
  }

  void Complete(bool is_complete = true) { is_complete_ = is_complete; }

  bool IsComplete() const { return is_complete_; }

  int GetRecursionCount() { return recursion_count_; }

  bool Try_lock() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (IsOwner()) {
      ++depth_;
      ++recursion_count_;
      return true;
    }
    if (depth_ > 0 || last_ticket_ != current_ticket_) return false;
    TakeTurn(lock);
    return true;
  }

  void Unlock() {
    std::lock_guard<std::mutex> lock(mutex_);
    --depth_;
    if (recursion_count_ > 0) {
      --recursion_count_;
    }
    changed_.notify_all();
  }

  // Cancels the calls that came before this one and waits for their end
  void CancelAndLock() {
    std::unique_lock<std::mutex> lock(mutex_);
    cancelled_ticket_ = last_ticket_;
    changed_.notify_all();
    TakeTurn(lock);
  }

  // From now on the simulation calls RunInStep() in every step
  void BeginSteps() {
    std::lock_guard<std::mutex> lock(mutex_);
    is_stepped_ = true;
    is_closed_ = false;
  }

  // Cancels all calls and every later one. Returns false if one is still at
  // work after this time.
  bool EndSteps(std::chrono::milliseconds limit) {
    std::unique_lock<std::mutex> lock(mutex_);
    is_stepped_ = false;
    is_closed_ = true;
    cancelled_ticket_ = last_ticket_;
    changed_.notify_all();
    return changed_.wait_for(lock, limit, [this] {
      return depth_ == 0 && last_ticket_ == current_ticket_;
    });
  }

  // Is this called by a call that runs in step with the simulation?
  bool IsInStep() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_stepped_ && IsOwner();
  }

  // For a call that runs in step: waits for the first step in which it is time,
  // or for a cancel
  void WaitForTurn(const std::function<bool()>& is_time) {
    std::unique_lock<std::mutex> lock(mutex_);
    waits_for_ = &is_time;
    is_late_ = false;
    changed_.notify_all();
    changed_.wait(lock,
                  [this] { return waits_for_ == nullptr || IsCancelled(); });
    waits_for_ = nullptr;
  }

  // For the simulation: gives the call its turn if it is time and waits until
  // it has done its work. Returns false if that takes longer than the limit.
  // The simulation then goes on without the call until it waits again.
  bool RunInStep(std::chrono::milliseconds limit) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (IsOwner()) return true;  // the call itself makes the steps
    if (waits_for_ != nullptr && (*waits_for_)()) {
      waits_for_ = nullptr;
      changed_.notify_all();
    }
    const bool is_on_time = changed_.wait_for(lock, limit, [this] {
      return is_late_ ||
             (last_ticket_ == current_ticket_ &&
              (depth_ == 0 || (waits_for_ != nullptr && !IsCancelled())));
    });
    if (!is_on_time) is_late_ = true;
    return is_on_time;
  }

 private:
  bool IsOwner() const {
    return depth_ > 0 && owner_ == std::this_thread::get_id();
  }

  // First come, first served
  void TakeTurn(std::unique_lock<std::mutex>& lock) {
    const int64_t ticket = ++last_ticket_;
    if (is_closed_) cancelled_ticket_ = ticket;
    changed_.wait(lock, [this, ticket] {
      return depth_ == 0 && current_ticket_ == ticket - 1;
    });
    current_ticket_ = ticket;
    owner_ = std::this_thread::get_id();
    depth_ = 1;
    is_late_ = false;
    ++recursion_count_;
  }

  mutable std::mutex mutex_;
  std::condition_variable changed_;  // anything below has changed

  // Every call has a number
  int64_t last_ticket_ = 0;                    // of the newest call
  std::atomic<int64_t> current_ticket_{0};     // of the call that holds this
  std::atomic<int64_t> cancelled_ticket_{-1};  // up to here all are cancelled

  std::thread::id owner_;  // the thread of the current call
  int depth_ = 0;          // how often it holds this

  // What the current call waits for, nullptr while it works
  const std::function<bool()>* waits_for_ = nullptr;
  bool is_late_ = false;     // the simulation goes on without the call
  bool is_stepped_ = false;  // the simulation calls RunInStep()
  bool is_closed_ = false;   // no call may begin

  std::atomic<bool> is_complete_{false};
  std::atomic<int> recursion_count_{0};
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // MULTIROTOR_API_INCLUDE_COMMON_CANCELTOKEN_HPP_
