// Copyright (C) 2026 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
//
// Tests how the client matches answers to requests, and what it learns about
// topics. They use a real connection to a server in this process that answers
// when and in the order it is told to.

#include <ProjectAirsimClient/ProjectAirsimClient.h>
#include <nng/nng.h>
#include <nng/protocol/pair0/pair.h>
#include <nng/protocol/reqrep0/rep.h>

#include <ProjectAirSimMessage/request_message.hpp>
#include <ProjectAirSimMessage/response_message.hpp>
#include <chrono>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <msgpack.hpp>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

namespace {

namespace asc = microsoft::projectairsim::client;
using json = nlohmann::json;

constexpr unsigned int kPortTopics = 18995;
constexpr unsigned int kPortServices = 18996;

bool Expect(bool condition, const std::string& message) {
  if (!condition) std::cerr << "[FAIL] " << message << std::endl;
  return condition;
}

class TestServer {
 public:
  // A request that the server got and can answer once
  struct Request {
    ~Request() { nng_ctx_close(context); }
    nng_ctx context = NNG_CTX_INITIALIZER;
    std::string method;
  };

  TestServer() {
    nng_rep0_open(&services_);
    nng_pair0_open(&topics_);
    is_listening_ = nng_listen(services_, Url(kPortServices).c_str(), nullptr,
                               0) == 0 &&
                    nng_listen(topics_, Url(kPortTopics).c_str(), nullptr,
                               0) == 0;
    topics_thread_ = std::thread([this]() { ServeTopicList(); });
  }
  ~TestServer() {
    nng_close(services_);
    nng_close(topics_);
    topics_thread_.join();
  }

  bool IsListening() const { return is_listening_; }

  // Waits for the next request
  std::unique_ptr<Request> Receive() {
    auto request = std::make_unique<Request>();
    nng_ctx_open(&request->context, services_);
    nng_ctx_set_ms(request->context, NNG_OPT_RECVTIMEO, 5000);
    nng_msg* data = nullptr;
    if (nng_ctx_recvmsg(request->context, &data, 0) != 0) return request;
    microsoft::projectairsim::RequestMessage message;
    message.Deserialize(std::string(static_cast<char*>(nng_msg_body(data)),
                                    nng_msg_len(data)));
    nng_msg_free(data);
    request->method = message.GetMethod();
    return request;
  }

  void Answer(Request& request, const std::string& result) {
    Send(request, {0, result, asc::kClientAPIVersion});
  }

  // As the simulator does while it loads a scene
  void Refuse(Request& request) {
    Send(request, {0, 1, "try again", asc::kClientAPIVersion});
  }

  void SetTopic(const std::string& path) {
    std::lock_guard<std::mutex> lock(topic_mutex_);
    topic_ = path;
  }

 private:
  static void Send(Request& request,
                   microsoft::projectairsim::ResponseMessage message) {
    const std::string text = message.Serialize();
    nng_msg* data = nullptr;
    nng_msg_alloc(&data, 0);
    nng_msg_append(data, text.data(), text.size());
    if (nng_ctx_sendmsg(request.context, data, 0) != 0) nng_msg_free(data);
  }

  // As in the simulator, the client only gets the list when it asks for it
  void ServeTopicList() {
    void* data = nullptr;
    size_t size = 0;
    while (nng_recv(topics_, &data, &size, NNG_FLAG_ALLOC) == 0) {
      std::tuple<int, std::string, std::string> frame;
      msgpack::unpack(static_cast<const char*>(data), size)
          .get()
          .convert(frame);
      nng_free(data, size);
      constexpr int kSubscribe = 0;
      if (std::get<0>(frame) == kSubscribe && std::get<1>(frame) == "/$topics")
        SendTopicList();
    }
  }

  void SendTopicList() {
    msgpack::sbuffer list;
    msgpack::packer<msgpack::sbuffer> list_packer(list);
    list_packer.pack_array(1);
    list_packer.pack_map(4);
    list_packer.pack("path");
    {
      std::lock_guard<std::mutex> lock(topic_mutex_);
      list_packer.pack(topic_);
    }
    list_packer.pack("type");
    list_packer.pack("published");
    list_packer.pack("message_type");
    list_packer.pack("clock");
    list_packer.pack("frequency");
    list_packer.pack(0);

    constexpr int kMessage = 2;
    msgpack::sbuffer frame;
    msgpack::pack(frame,
                  std::make_tuple(kMessage, std::string("/$topics"),
                                  std::string(list.data(), list.size())));
    nng_send(topics_, frame.data(), frame.size(), 0);
  }

  static std::string Url(unsigned int port) {
    return "tcp://127.0.0.1:" + std::to_string(port);
  }

  nng_socket services_ = NNG_SOCKET_INITIALIZER;
  nng_socket topics_ = NNG_SOCKET_INITIALIZER;
  bool is_listening_ = false;
  std::mutex topic_mutex_;
  std::string topic_ = "/Sim/FirstScene/clock";
  std::thread topics_thread_;
};

struct Connection {
  Connection() {
    is_ready = server.IsListening() &&
               client.Connect("127.0.0.1", kPortTopics, kPortServices) ==
                   asc::Status::OK;
  }
  TestServer server;
  asc::Client client;
  bool is_ready = false;
};

// Waits for the end of a request, but not forever
asc::Status Wait(asc::TAsyncResult<asc::Message>& result) {
  auto status = std::make_shared<std::promise<asc::Status>>();
  auto future = status->get_future();
  std::thread([result, status]() mutable {
    status->set_value(result.Wait());
  }).detach();
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    return asc::Status::InProgress;
  return future.get();
}

std::string Answer(asc::TAsyncResult<asc::Message>& result) {
  if (Wait(result) != asc::Status::OK) return "no answer";
  microsoft::projectairsim::ResponseMessage message;
  message.Deserialize(result.GetResult());
  return message.GetResult().get<std::string>();
}

// A program can ask something while a drone is moving.
bool TestQuestionDuringAMove() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server")) return false;
  auto& [server, client, is_ready] = connection;

  auto move = client.RequestAsync("Move", json::object());
  auto move_request = server.Receive();
  auto question = client.RequestAsync("Question", json::object());
  auto question_request = server.Receive();

  server.Answer(*question_request, "answer to " + question_request->method);
  bool ok = Expect(Answer(question) == "answer to Question",
                   "The question should get its answer during the move");
  ok &= Expect(!move.FIsDone(), "The move should still be under way");

  server.Answer(*move_request, "end of " + move_request->method);
  ok &= Expect(Answer(move) == "end of Move",
               "The move should end when the server says so");
  return ok;
}

// Several drones can move at the same time.
bool TestAnswersInAnotherOrder() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server")) return false;
  auto& [server, client, is_ready] = connection;

  auto first = client.RequestAsync("First", json::object());
  auto second = client.RequestAsync("Second", json::object());
  auto third = client.RequestAsync("Third", json::object());
  std::unique_ptr<TestServer::Request> requests[] = {
      server.Receive(), server.Receive(), server.Receive()};
  for (int i : {2, 0, 1})
    server.Answer(*requests[i], "end of " + requests[i]->method);

  return Expect(Answer(first) == "end of First" &&
                    Answer(second) == "end of Second" &&
                    Answer(third) == "end of Third",
                "Each request should get its own answer");
}

bool TestCancelAllRequests() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server")) return false;
  auto& [server, client, is_ready] = connection;

  auto first = client.RequestAsync("First", json::object());
  auto second = client.RequestAsync("Second", json::object());
  auto first_request = server.Receive();
  auto second_request = server.Receive();
  client.CancelAllRequests();
  bool ok = Expect(first.FIsDone() && second.FIsDone() &&
                       Wait(first) == asc::Status::Canceled &&
                       Wait(second) == asc::Status::Canceled,
                   "CancelAllRequests should end all requests");

  auto next = client.RequestAsync("Next", json::object());
  auto next_request = server.Receive();
  server.Answer(*first_request, "too late");
  server.Answer(*next_request, "end of " + next_request->method);
  ok &= Expect(Answer(next) == "end of Next",
               "The client should be usable after CancelAllRequests");
  return ok;
}

bool TestCancelOneRequest() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server")) return false;
  auto& [server, client, is_ready] = connection;

  auto move = client.RequestAsync("Move", json::object());
  auto request = server.Receive();
  move.Cancel();
  server.Answer(*request, "end of Move");
  return Expect(Wait(move) == asc::Status::Canceled,
                "Waiting for a canceled request should end");
}

bool TestDisconnectDuringARequest() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server")) return false;
  auto& [server, client, is_ready] = connection;

  auto move = client.RequestAsync("Move", json::object());
  auto request = server.Receive();
  client.Disconnect();
  return Expect(Wait(move) == asc::Status::Canceled,
                "Disconnecting should end a request");
}

// Runs a function in another thread. Returns false if that takes too long.
bool EndsInTime(std::function<void()> function) {
  auto end = std::make_shared<std::promise<void>>();
  auto future = end->get_future();
  std::thread([function, end]() {
    function();
    end->set_value();
  }).detach();
  return future.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
}

// A cancel also has to end a request that is just being sent.
bool TestCancelRequestsThatJustStarted() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server"))
    return false;
  int missed = 0;
  for (int i = 0; i < 3000; ++i) {
    auto request = connection.client.RequestAsync("Move", json::object());
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start <
           std::chrono::microseconds(i % 150)) {
    }
    connection.client.CancelAllRequests();
    if (!request.FIsDone()) ++missed;
  }
  return Expect(missed == 0, "CancelAllRequests should end all requests, but " +
                                 std::to_string(missed) + " went on");
}

// A program can end while the simulator loads a scene and refuses everything.
bool TestDisconnectFromABusyServer() {
  TestServer server;
  auto* client = new asc::Client();
  if (!Expect(client->Connect("127.0.0.1", kPortTopics, kPortServices) ==
                  asc::Status::OK,
              "Should connect to the server"))
    return false;
  client->Subscribe("/Sim/FirstScene/clock",
                    [](const std::string&, const std::string&) {});
  std::thread refusing([&server]() { server.Refuse(*server.Receive()); });
  const bool ok = Expect(EndsInTime([client]() {
                           client->Disconnect();
                           delete client;
                         }),
                         "Disconnecting from a busy server should end");
  refusing.join();
  return ok;
}

// If the simulator does not load a scene, the one from before goes on.
bool TestTopicsAfterARefusedScene() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server"))
    return false;
  auto& [server, client, is_ready] = connection;

  auto* p_client = &client;
  auto load = std::async(std::launch::async, [p_client]() {
    asc::Message answer;
    p_client->RequestLoadScene("{}", &answer);
  });
  server.Refuse(*server.Receive());
  load.wait();
  return Expect(client.GetTopicInfo() ==
                    std::vector<std::string>{"/Sim/FirstScene/clock"},
                "The client should still know the topics after a refusal");
}

// Another program may load a scene while this one stays connected.
bool TestTopicInfoIsUpToDate() {
  Connection connection;
  if (!Expect(connection.is_ready, "Should connect to the server"))
    return false;
  auto& [server, client, is_ready] = connection;

  using Topics = std::vector<std::string>;
  bool ok = Expect(client.GetTopicInfo() == Topics{"/Sim/FirstScene/clock"},
                   "The client should know the topics of the first scene");
  server.SetTopic("/Sim/SecondScene/clock");
  ok &= Expect(client.GetTopicInfo() == Topics{"/Sim/SecondScene/clock"},
               "The client should know the topics of the second scene");
  return ok;
}

}  // namespace

int main() {
  int failed = 0;
  failed += TestQuestionDuringAMove() ? 0 : 1;
  failed += TestAnswersInAnotherOrder() ? 0 : 1;
  failed += TestCancelAllRequests() ? 0 : 1;
  failed += TestCancelOneRequest() ? 0 : 1;
  failed += TestDisconnectDuringARequest() ? 0 : 1;
  failed += TestCancelRequestsThatJustStarted() ? 0 : 1;
  failed += TestTopicsAfterARefusedScene() ? 0 : 1;
  failed += TestDisconnectFromABusyServer() ? 0 : 1;
  failed += TestTopicInfoIsUpToDate() ? 0 : 1;
  if (failed != 0) {
    std::cerr << "[FAIL] " << failed << " test(s) failed" << std::endl;
    return 1;
  }
  std::cout << "[OK] C++ client request tests passed" << std::endl;
  return 0;
}
