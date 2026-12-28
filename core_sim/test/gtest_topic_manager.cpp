// Copyright (C) Microsoft Corporation.
// Copyright (C) 2026 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "core_sim/message/pose_stamped_message.hpp"
#include "gtest/gtest.h"
#include "message/message_impl.hpp"
#include "msgpack.hpp"
#include "nng/nng.h"
#include "nng/protocol/pair0/pair.h"
#include "topic_manager.hpp"

namespace microsoft { namespace projectairsim {
class Scene {
 public:
  static Topic MakeLifecycleTopic() {
    return Topic("pose", "/lifecycle", TopicType::kPublished, 0,
                 MessageType::kPosestamped);
  }
};
}}  // namespace microsoft::projectairsim

namespace projectairsim = microsoft::projectairsim;

namespace {

struct LegacyTopicFrame {
  projectairsim::FrameType type;
  std::string topic;
  std::string body;

  MSGPACK_DEFINE(type, topic, body);
};

std::string PackLegacyTopicFrame(projectairsim::FrameType type,
                                 const std::string& topic,
                                 const std::string& body) {
  LegacyTopicFrame frame{type, topic, body};
  msgpack::sbuffer buffer;
  msgpack::pack(buffer, frame);
  return std::string(buffer.data(), buffer.size());
}

std::string PackTopicFrame(projectairsim::FrameType type,
                           const std::string& topic, const std::string& body) {
  msgpack::sbuffer buffer;
  projectairsim::detail::PackTopicFrame(buffer, type, topic, body);
  return std::string(buffer.data(), buffer.size());
}

// A program that listens to a topic
class Listener {
 public:
  Listener(int port, const std::string& topic) : topic_(topic) {
    EXPECT_EQ(nng_pair0_open(&socket_), 0);
    nng_socket_set_ms(socket_, NNG_OPT_RECVTIMEO, 300);
    const std::string address = "tcp://127.0.0.1:" + std::to_string(port);
    EXPECT_EQ(nng_dial(socket_, address.c_str(), nullptr, 0), 0);
  }

  ~Listener() { nng_close(socket_); }

  void Tell(projectairsim::FrameType type) {
    std::string frame = PackTopicFrame(type, topic_, "");
    EXPECT_EQ(nng_send(socket_, frame.data(), frame.size(), 0), 0);
  }

  // The next message as it was sent, or nothing if none comes
  std::string Receive() {
    void* data = nullptr;
    size_t size = 0;
    if (nng_recv(socket_, &data, &size, NNG_FLAG_ALLOC) != 0) return "";
    const std::string frame(static_cast<const char*>(data), size);
    nng_free(data, size);
    return frame;
  }

 private:
  const std::string topic_;
  nng_socket socket_ = NNG_SOCKET_INITIALIZER;
};

// A message that is counted while it exists and when it is packed
class CountedMessage : public projectairsim::Message {
 public:
  struct Counts {
    std::atomic<int> existing{0};
    std::atomic<int> packed{0};
  };

  CountedMessage(const std::string& body, Counts& counts)
      : Message(std::make_shared<Impl>(body, counts)) {}

 private:
  class Impl : public projectairsim::MessageImpl {
   public:
    Impl(const std::string& body, Counts& counts)
        : MessageImpl(projectairsim::MessageType::kPosestamped),
          body_(body),
          counts_(counts) {
      ++counts_.existing;
    }

    ~Impl() override { --counts_.existing; }

    std::string Serialize() override {
      ++counts_.packed;
      return body_;
    }

   private:
    const std::string body_;
    Counts& counts_;
  };
};

}  // namespace

TEST(TopicManager, TopicFrameViewMatchesLegacyFrameBytes) {
  const std::string topic =
      "/Sim/SceneBasicDrone/robots/Drone1/sensors/DownCamera/scene_camera";
  const std::string body{"\x82\xa5image\xc4\x03\x01\x02\x03", 11};

  EXPECT_EQ(
      PackTopicFrame(projectairsim::FrameType::kMessage, topic, body),
      PackLegacyTopicFrame(projectairsim::FrameType::kMessage, topic, body));
}

TEST(TopicManager, PackedTopicFrameSizeMatchesWireBytes) {
  const std::string topic =
      "/Sim/SceneBasicDrone/robots/Drone1/sensors/DownCamera/scene_camera";
  const std::string body(1024, '\x7f');

  const std::string packed =
      PackTopicFrame(projectairsim::FrameType::kMessage, topic, body);

  EXPECT_EQ(projectairsim::detail::GetPackedTopicFrameSize(
                projectairsim::FrameType::kMessage, topic, body),
            packed.size());
}

TEST(TopicManager, NngTopicFrameMessageMatchesLegacyFrameBytes) {
  const std::string topic =
      "/Sim/SceneBasicDrone/robots/Drone1/sensors/DownCamera/scene_camera";
  const std::string body(1024 * 1024, '\x5a');

  nng_msg* message = nullptr;
  ASSERT_EQ(projectairsim::detail::AllocPackedTopicFrameMessage(
                &message, projectairsim::FrameType::kMessage, topic, body),
            0);
  ASSERT_NE(message, nullptr);

  const std::string packed =
      PackLegacyTopicFrame(projectairsim::FrameType::kMessage, topic, body);
  EXPECT_EQ(nng_msg_len(message), packed.size());
  EXPECT_EQ(std::string(static_cast<const char*>(nng_msg_body(message)),
                        nng_msg_len(message)),
            packed);

  nng_msg_free(message);
}

TEST(TopicManager, NngTopicFrameMessageRejectsNullOutputPointer) {
  const std::string topic = "/topic";
  const std::string body = "body";

  EXPECT_EQ(projectairsim::detail::AllocPackedTopicFrameMessage(
                nullptr, projectairsim::FrameType::kMessage, topic, body),
            NNG_EINVAL);
}

TEST(TopicManager, NngSendmsgTransfersPackedTopicFrameOnSuccess) {
  nng_socket sender = NNG_SOCKET_INITIALIZER;
  nng_socket receiver = NNG_SOCKET_INITIALIZER;
  ASSERT_EQ(nng_pair0_open(&sender), 0);
  ASSERT_EQ(nng_pair0_open(&receiver), 0);

  const char* url = "inproc://topic-manager-send-success";
  ASSERT_EQ(nng_listen(receiver, url, nullptr, 0), 0);
  ASSERT_EQ(nng_dial(sender, url, nullptr, 0), 0);

  const std::string topic = "/topic";
  const std::string body{"\xc4\x03\x01\x02\x03", 5};
  const std::string packed =
      PackLegacyTopicFrame(projectairsim::FrameType::kMessage, topic, body);

  nng_msg* message = nullptr;
  ASSERT_EQ(projectairsim::detail::AllocPackedTopicFrameMessage(
                &message, projectairsim::FrameType::kMessage, topic, body),
            0);
  ASSERT_NE(message, nullptr);
  ASSERT_EQ(nng_sendmsg(sender, message, 0), 0);
  message = nullptr;

  void* received_data = nullptr;
  size_t received_size = 0;
  ASSERT_EQ(nng_recv(receiver, &received_data, &received_size, NNG_FLAG_ALLOC),
            0);
  EXPECT_EQ(std::string(static_cast<const char*>(received_data), received_size),
            packed);
  nng_free(received_data, received_size);

  nng_close(sender);
  nng_close(receiver);
}

TEST(TopicManager, NngSendmsgFailureLeavesPackedTopicFrameAvailableForCleanup) {
  const std::string topic = "/topic";
  const std::string body = "body";

  nng_msg* message = nullptr;
  ASSERT_EQ(projectairsim::detail::AllocPackedTopicFrameMessage(
                &message, projectairsim::FrameType::kMessage, topic, body),
            0);
  ASSERT_NE(message, nullptr);

  nng_socket invalid_socket = NNG_SOCKET_INITIALIZER;
  EXPECT_NE(nng_sendmsg(invalid_socket, message, 0), 0);
  nng_msg_free(message);
}

TEST(TopicManager, BlockingReceiveAllowsBoundedStopWithoutTraffic) {
  auto logger_callback = [](const std::string&, projectairsim::LogLevel,
                            const std::string&) {};
  projectairsim::Logger logger(logger_callback);
  projectairsim::TopicManager manager(logger);
  manager.Load(nlohmann::json{{"ip", "127.0.0.1"}, {"port", 18989}});

  manager.Start();
  const auto start = std::chrono::steady_clock::now();
  manager.Stop();
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_LT(elapsed, std::chrono::seconds(1));
}

namespace {

void RequireNngSuccess(int result) {
  if (result != 0) {
    std::fprintf(stderr, "NNG setup failed: %s\n", nng_strerror(result));
    std::_Exit(2);
  }
}

void CheckConnectedShutdown(bool pending_frames) {
  // A deadlock must fail in a bounded child process, not hang the test runner.
  std::thread([] {
    std::this_thread::sleep_for(std::chrono::seconds(10));
    std::fprintf(stderr, "TopicManager shutdown timed out\n");
    std::_Exit(3);
  }).detach();

  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  {
    projectairsim::TopicManager manager(logger);
    const int port = pending_frames ? 18992 : 18991;
    manager.Load(nlohmann::json{{"ip", "127.0.0.1"}, {"port", port}});
    const std::string url = "tcp://127.0.0.1:" + std::to_string(port);

    for (int iteration = 0; iteration < 3; ++iteration) {
      manager.Start();
      nng_socket peer = NNG_SOCKET_INITIALIZER;
      RequireNngSuccess(nng_pair0_open(&peer));
      RequireNngSuccess(nng_socket_set_ms(peer, NNG_OPT_SENDTIMEO, 1000));
      RequireNngSuccess(nng_dial(peer, url.c_str(), nullptr, 0));

      if (pending_frames) {
        // Even an unknown topic takes manager_lock_ in RecvLoop. Queue frames
        // while stopping to exercise the receive path as well as disconnect.
        const std::string frame = PackTopicFrame(
            projectairsim::FrameType::kSubscribe, "/shutdown-test", "");
        for (int frame_index = 0; frame_index < 16; ++frame_index) {
          RequireNngSuccess(nng_send(peer, const_cast<char*>(frame.data()),
                                     frame.size(), 0));
        }
        std::promise<void> start;
        const auto ready = start.get_future().share();
        std::thread first([&] { ready.wait(); manager.Stop(); });
        std::thread second([&] { ready.wait(); manager.Stop(); });
        start.set_value();
        first.join();
        second.join();
      } else {
        manager.Stop();
      }

      // Keep the peer open until Stop returns: closing it beforehand hides
      // the disconnect callback's lock cycle. Repeated Stop must be harmless.
      manager.Stop();
      RequireNngSuccess(nng_close(peer));
    }
  }
  std::_Exit(0);
}

}  // namespace

TEST(TopicManagerDeathTest, ConnectedClientCanStopAndRestart) {
  ::testing::GTEST_FLAG(death_test_style) = "threadsafe";
  ASSERT_EXIT(CheckConnectedShutdown(false), ::testing::ExitedWithCode(0), "");
}

TEST(TopicManagerDeathTest, PendingFramesAndConcurrentStopsCanRestart) {
  ::testing::GTEST_FLAG(death_test_style) = "threadsafe";
  ASSERT_EXIT(CheckConnectedShutdown(true), ::testing::ExitedWithCode(0), "");
}

TEST(TopicManager, QueuedPublicationsDoNotCrossTopicRegistrationLifetimes) {
  std::atomic<int> errors{0};
  std::atomic<int> stale_messages{0};
  std::atomic<bool> armed{false};
  projectairsim::Logger logger(
      [&](const std::string&, projectairsim::LogLevel level, const std::string&) {
        if (level == projectairsim::LogLevel::kError) ++errors;
      });
  std::promise<void> delivered;
  auto complete = delivered.get_future();
  projectairsim::TopicManager manager(logger);
  auto topic = projectairsim::Scene::MakeLifecycleTopic();
  projectairsim::PoseStampedMessage old_message(1, projectairsim::Vector3::Zero(),
                                                projectairsim::Quaternion::Identity());
  projectairsim::PoseStampedMessage new_message(2, projectairsim::Vector3::Zero(),
                                                projectairsim::Quaternion::Identity());
  manager.SetCallbackTopicPublished(
      [&](const std::string&, const projectairsim::MessageType&, const std::string& body) {
        if (armed && body == old_message.Serialize()) ++stale_messages;
        if (body == new_message.Serialize()) delivered.set_value();
      });
  manager.SetTopicPublishedCallbackEnabled(true);
  manager.RegisterTopic(topic);
  for (int i = 0; i < 2000; ++i) manager.PublishTopic(topic, old_message);
  manager.UnregisterTopic(topic);
  manager.RegisterTopic(topic);
  armed = true;
  manager.PublishTopic(topic, new_message);
  ASSERT_EQ(complete.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(stale_messages.load(), 0);
  EXPECT_EQ(errors.load(), 0);
  // Incorrect new publications must still be diagnosed at the call site.
  manager.UnregisterTopic(topic);
  manager.PublishTopic(topic, new_message);
  EXPECT_EQ(errors.load(), 1);
}

TEST(TopicManager, PublicationCallbackCanPublishAnotherMessage) {
  projectairsim::Logger logger([](const std::string&, projectairsim::LogLevel,
                                  const std::string&) {});
  std::promise<void> delivered;
  auto complete = delivered.get_future();
  projectairsim::TopicManager manager(logger);
  auto topic = projectairsim::Scene::MakeLifecycleTopic();
  projectairsim::PoseStampedMessage first(1, projectairsim::Vector3::Zero(),
                                          projectairsim::Quaternion::Identity());
  projectairsim::PoseStampedMessage second(2, projectairsim::Vector3::Zero(),
                                           projectairsim::Quaternion::Identity());
  manager.RegisterTopic(topic);
  manager.SetCallbackTopicPublished(
      [&](const std::string&, const projectairsim::MessageType&, const std::string& body) {
        if (body == first.Serialize()) manager.PublishTopic(topic, second);
        else if (body == second.Serialize()) delivered.set_value();
      });
  manager.SetTopicPublishedCallbackEnabled(true);
  manager.PublishTopic(topic, first);
  ASSERT_EQ(complete.wait_for(std::chrono::seconds(2)), std::future_status::ready);
}

// Cameras only take pictures while somebody wants them, so their last picture
// is as old as the last subscription. But their details are published only
// once.
TEST(TopicManager, StartsASubscriptionWithTheLastValueUnlessItIsOld) {
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  projectairsim::TopicManager manager(logger);
  manager.Load(nlohmann::json{{"ip", "127.0.0.1"}, {"port", 18987}});
  manager.Start();
  const auto topic = projectairsim::Scene::MakeLifecycleTopic();
  Listener listener(18987, topic.GetPath());
  projectairsim::PoseStampedMessage value(
      1, projectairsim::Vector3::Zero(), projectairsim::Quaternion::Identity());

  for (const bool keeps_last_value : {true, false}) {
    SCOPED_TRACE(keeps_last_value);
    manager.RegisterTopic(
        topic, [](const projectairsim::Topic&, bool) {}, keeps_last_value);
    listener.Tell(projectairsim::FrameType::kSubscribe);
    EXPECT_EQ(listener.Receive(), "");
    manager.PublishTopic(topic, value);
    EXPECT_NE(listener.Receive(), "");

    listener.Tell(projectairsim::FrameType::kUnsubscribe);
    listener.Tell(projectairsim::FrameType::kSubscribe);
    EXPECT_EQ(!listener.Receive().empty(), keeps_last_value);
    manager.PublishTopic(topic, value);
    EXPECT_NE(listener.Receive(), "");
    manager.UnregisterTopic(topic);
  }
  manager.Stop();
}

// People, cars and drones tell their places at every step, and mostly nobody
// wants to know. If all of that had to wait until it is packed, a simulator
// that runs as fast as it can would fill the memory.
TEST(TopicManager, KeepsOnlyTheNewestOfWhatNobodyListensTo) {
  projectairsim::Logger logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {});
  CountedMessage::Counts counts;
  projectairsim::TopicManager manager(logger);
  manager.Load(nlohmann::json{{"ip", "127.0.0.1"}, {"port", 18987}});
  manager.Start();
  const auto topic = projectairsim::Scene::MakeLifecycleTopic();
  Listener listener(18987, topic.GetPath());
  const auto publish = [&](const std::string& body) {
    manager.PublishTopic(topic, CountedMessage(body, counts));
  };
  const auto sent = [&](const std::string& body) {
    return PackTopicFrame(projectairsim::FrameType::kMessage, topic.GetPath(),
                          body);
  };

  for (const bool keeps_last_value : {true, false}) {
    SCOPED_TRACE(keeps_last_value);
    std::promise<void> unsubscribed;
    manager.RegisterTopic(
        topic,
        [&](const projectairsim::Topic&, bool is_subscribed) {
          if (!is_subscribed) unsubscribed.set_value();
        },
        keeps_last_value);
    counts.packed = 0;
    for (int i = 1; i <= 1000; ++i) publish(std::to_string(i));
    EXPECT_LE(counts.existing, 1);
    EXPECT_EQ(counts.packed, 0);

    // Who starts to listen gets the newest at once, and then everything
    listener.Tell(projectairsim::FrameType::kSubscribe);
    EXPECT_EQ(listener.Receive(), keeps_last_value ? sent("1000") : "");
    for (const char* body : {"a", "b", "c"}) publish(body);
    for (const char* body : {"a", "b", "c"}) {
      EXPECT_EQ(listener.Receive(), sent(body));
    }

    // The same again after somebody stopped listening
    listener.Tell(projectairsim::FrameType::kUnsubscribe);
    ASSERT_EQ(unsubscribed.get_future().wait_for(std::chrono::seconds(2)),
              std::future_status::ready);
    for (const char* body : {"d", "e"}) publish(body);
    listener.Tell(projectairsim::FrameType::kSubscribe);
    EXPECT_EQ(listener.Receive(), keeps_last_value ? sent("e") : "");
    manager.UnregisterTopic(topic);
  }
  manager.Stop();
}
