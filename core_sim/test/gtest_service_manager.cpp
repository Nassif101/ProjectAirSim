// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef _WIN32
#include <sys/resource.h>
#endif

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/request_message.hpp"
#include "core_sim/message/response_failure_message.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/service_method.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "nng/nng.h"
#include "nng/protocol/reqrep0/req.h"

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

namespace {

constexpr int kPort = 18994;

projectairsim::ServiceManager MakeServices() {
  projectairsim::ServiceManager services(projectairsim::Logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {}));
  services.Load({{"ip", "127.0.0.1"}, {"port", kPort}});
  return services;
}

void Register(projectairsim::ServiceManager& services, const std::string& name,
              const std::function<void()>& work) {
  services.RegisterMethod(projectairsim::ServiceMethod(name, {""}),
                          [work](const projectairsim::MethodParameters&) {
                            work();
                            return json(true);
                          });
}

class Client {
 public:
  Client() {
    EXPECT_EQ(nng_req0_open(&socket_), 0);
    nng_socket_set_ms(socket_, NNG_OPT_RECVTIMEO, 5000);
    const auto url = "tcp://127.0.0.1:" + std::to_string(kPort);
    EXPECT_EQ(nng_dial(socket_, url.c_str(), nullptr, 0), 0);
  }
  ~Client() { nng_close(socket_); }

  // Returns why the method failed, or nothing if it did not fail
  std::string Ask(const std::string& method,
                  const json& params = json::object()) {
    std::string request =
        projectairsim::RequestMessage(1, method, params, 1.0f).Serialize();
    if (nng_send(socket_, request.data(), request.size(), 0) != 0)
      return "not sent";
    void* reply = nullptr;
    size_t size = 0;
    if (nng_recv(socket_, &reply, &size, NNG_FLAG_ALLOC) != 0)
      return "no answer";
    const std::string text(static_cast<char*>(reply), size);
    nng_free(reply, size);
    if (!json::from_msgpack(text).contains("error")) return "";
    projectairsim::ResponseFailureMessage failure;
    failure.Deserialize(text);
    return failure.GetError()["message"].get<std::string>();
  }

 private:
  nng_socket socket_ = NNG_SOCKET_INITIALIZER;
};

// What a client is told when the method that it calls fails with `error`
template <typename Error>
std::string GetReason(const Error& error) {
  auto services = MakeServices();
  Register(services, "/fail", [error] { throw error; });
  services.Start();
  const std::string reason = Client().Ask("/fail");
  services.Stop();
  return reason;
}

}  // namespace

TEST(ServiceManager, TellsWhyAMethodFailed) {
  EXPECT_EQ(GetReason(projectairsim::Error("no such robot")), "no such robot");
  EXPECT_EQ(GetReason(std::invalid_argument("not on the map")),
            "not on the map");
}

// Every scene brings its own methods, and other programs go on asking while it
// is loaded.
TEST(ServiceManager, CanBeAskedWhileItsMethodsChange) {
  auto services = MakeServices();
  Register(services, "/ping", [] {});
  services.Start();
  std::atomic<bool> is_over{false};
  std::vector<std::thread> clients;
  for (int i = 0; i < 4; ++i) {
    clients.emplace_back([&] {
      Client client;
      while (!is_over) client.Ask("/ping");
    });
  }
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < end) {
    services.UnregisterAllMethods();
    for (int i = 0; i < 50; ++i)
      Register(services, "/method" + std::to_string(i), [] {});
    Register(services, "/ping", [] {});
  }
  is_over = true;
  for (auto& client : clients) client.join();
  EXPECT_EQ(Client().Ask("/ping"), "");
  services.Stop();
}

// The methods of a drone are there before the drone is ready to be used.
TEST(ServiceManager, RefusesRequestsUntilTheSceneRuns) {
  auto services = MakeServices();
  Register(services, "/ping", [] {});
  services.Start();
  Client client;
  EXPECT_EQ(client.Ask("/ping"), "");

  services.StopAnswering();
  EXPECT_NE(client.Ask("/ping").find("Try again"), std::string::npos);

  services.StartAnswering();
  EXPECT_EQ(client.Ask("/ping"), "");
  services.Stop();
}

// A request uses the scene until it ends.
TEST(ServiceManager, WaitsForRunningRequests) {
  auto services = MakeServices();
  std::promise<void> has_started;
  std::atomic<bool> has_ended{false};
  Register(services, "/slow", [&] {
    has_started.set_value();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    has_ended = true;
  });
  services.Start();
  auto asking =
      std::async(std::launch::async, [] { return Client().Ask("/slow"); });
  has_started.get_future().wait();
  services.StopAnswering();
  EXPECT_FALSE(services.WaitForRequests(std::chrono::milliseconds(20)));
  EXPECT_FALSE(has_ended);
  EXPECT_TRUE(services.WaitForRequests(std::chrono::seconds(5)));
  EXPECT_TRUE(has_ended);
  EXPECT_EQ(asking.get(), "");
  services.Stop();
}

// Loading a scene is a request, too.
TEST(ServiceManager, DoesNotWaitForTheRequestThatWaits) {
  auto services = MakeServices();
  std::atomic<bool> all_ended{false};
  Register(services, "/load", [&] {
    services.StopAnswering();
    all_ended = services.WaitForRequests(std::chrono::seconds(2));
    services.StartAnswering();
  });
  services.Start();
  EXPECT_EQ(Client().Ask("/load"), "");
  EXPECT_TRUE(all_ended);
  services.Stop();
}

#ifndef _WIN32
// A simulator runs for hours and gets up to a hundred requests per second.
TEST(ServiceManager, ForgetsRequestsThatAreAnswered) {
  const auto most_memory = [] {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return usage.ru_maxrss;
  };
  auto services = MakeServices();
  Register(services, "/ping", [] {});
  services.Start();
  Client client;
  const json large = {{"text", std::string(1000000, 'a')}};
  client.Ask("/ping", large);
  const auto before = most_memory();
  for (int i = 0; i < 300; ++i) client.Ask("/ping", large);
  EXPECT_LT(most_memory(), 2 * before);
  services.Stop();
}
#endif
