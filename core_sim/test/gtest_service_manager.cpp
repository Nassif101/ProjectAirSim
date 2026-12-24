// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <stdexcept>
#include <string>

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

// What a client is told when the method that it calls fails with `error`
template <typename Error>
std::string GetReason(const Error& error) {
  const int port = 18994;
  projectairsim::ServiceManager services(projectairsim::Logger(
      [](const std::string&, projectairsim::LogLevel, const std::string&) {}));
  services.Load({{"ip", "127.0.0.1"}, {"port", port}});
  services.RegisterMethod(
      projectairsim::ServiceMethod("/fail", {""}),
      [error](const projectairsim::MethodParameters&) -> json { throw error; });
  services.Start();

  nng_socket socket = NNG_SOCKET_INITIALIZER;
  EXPECT_EQ(nng_req0_open(&socket), 0);
  nng_socket_set_ms(socket, NNG_OPT_RECVTIMEO, 5000);
  const auto url = "tcp://127.0.0.1:" + std::to_string(port);
  EXPECT_EQ(nng_dial(socket, url.c_str(), nullptr, 0), 0);
  std::string request =
      projectairsim::RequestMessage(1, "/fail", json::object(), 1.0f)
          .Serialize();
  EXPECT_EQ(nng_send(socket, request.data(), request.size(), 0), 0);

  void* reply = nullptr;
  size_t size = 0;
  std::string reason;
  EXPECT_EQ(nng_recv(socket, &reply, &size, NNG_FLAG_ALLOC), 0);
  if (reply != nullptr) {
    projectairsim::ResponseFailureMessage response;
    response.Deserialize(std::string(static_cast<char*>(reply), size));
    nng_free(reply, size);
    reason = response.GetError()["message"].get<std::string>();
  }
  nng_close(socket);
  services.Stop();
  return reason;
}

}  // namespace

TEST(ServiceManager, TellsWhyAMethodFailed) {
  EXPECT_EQ(GetReason(projectairsim::Error("no such robot")), "no such robot");
  EXPECT_EQ(GetReason(std::invalid_argument("not on the map")),
            "not on the map");
}
