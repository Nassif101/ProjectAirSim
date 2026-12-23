// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <chrono>
#include <future>

#include "Semaphore.hpp"
#include "gtest/gtest.h"

using mavlink_utils::Semaphore;

TEST(MavLinkSemaphore, StopsWaitingWhenTheTimeIsUp) {
  Semaphore never_posted;
  auto waiting = std::async(std::launch::async,
                            [&] { return never_posted.timed_wait(50); });
  EXPECT_EQ(waiting.wait_for(std::chrono::seconds(5)),
            std::future_status::ready);
  never_posted.post();  // lets go of it if it waits for too long
  EXPECT_FALSE(waiting.get());
}
