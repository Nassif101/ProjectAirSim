// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "for_all.hpp"

#include <algorithm>
#include <thread>
#include <vector>

namespace microsoft {
namespace projectairsim {

void ForAll(int count, const std::function<void(int)>& action) {
  const int parts =
      std::min<int>(std::max(1u, std::thread::hardware_concurrency()), 16);
  std::vector<std::thread> threads;
  for (int part = 0; part < parts; ++part) {
    threads.emplace_back([=, &action]() {
      for (int i = part; i < count; i += parts) action(i);
    });
  }
  for (auto& thread : threads) thread.join();
}

}  // namespace projectairsim
}  // namespace microsoft
