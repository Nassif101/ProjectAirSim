// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <chrono>
#include <future>
#include <memory>

#include "MavLinkConnection.hpp"
#include "MavLinkMessages.hpp"
#include "Semaphore.hpp"
#include "gtest/gtest.h"

using mavlink_utils::Semaphore;
using mavlinkcom::MavLinkConnection;

TEST(MavLinkSemaphore, StopsWaitingWhenTheTimeIsUp) {
  Semaphore never_posted;
  auto waiting = std::async(std::launch::async,
                            [&] { return never_posted.timed_wait(50); });
  EXPECT_EQ(waiting.wait_for(std::chrono::seconds(5)),
            std::future_status::ready);
  never_posted.post();  // lets go of it if it waits for too long
  EXPECT_FALSE(waiting.get());
}

// PX4 in the simulator: we listen on a port, PX4 speaks first, and our commands
// have to find their way back to it.
TEST(MavLinkConnection, AnswersWhoeverSpokeFirst) {
  constexpr int kPort = 14599;
  constexpr int kPatience = 5000;  // ms
  Semaphore we_heard, px4_heard;

  const auto us = MavLinkConnection::connectLocalUdp("us", "127.0.0.1", kPort);
  us->subscribe([&](std::shared_ptr<MavLinkConnection>,
                    const mavlinkcom::MavLinkMessage&) { we_heard.post(); });
  const auto px4 = MavLinkConnection::connectRemoteUdp("px4", "127.0.0.1",
                                                       "127.0.0.1", kPort);
  px4->subscribe([&](std::shared_ptr<MavLinkConnection>,
                     const mavlinkcom::MavLinkMessage&) { px4_heard.post(); });

  px4->sendMessage(mavlinkcom::MavLinkHeartbeat());
  EXPECT_TRUE(we_heard.timed_wait(kPatience));
  EXPECT_NO_THROW(us->sendMessage(mavlinkcom::MavLinkHeartbeat()));
  EXPECT_TRUE(px4_heard.timed_wait(kPatience));

  px4->close();
  us->close();
}
