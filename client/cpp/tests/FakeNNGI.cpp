#include "FakeNNGI.h"

#include <NNGI/NNGI.h>

#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace projectairsim_cpp_tests {
namespace fake_nngi {
namespace {

std::mutex g_mutex;
std::deque<std::string> g_service_responses;
std::deque<std::string> g_topic_messages;
std::string g_topic_list;
std::vector<std::string> g_sent_service_messages;
std::vector<std::string> g_sent_topic_messages;
std::vector<std::string> g_dialed_urls;
uint32_t g_next_socket_id = 1;
constexpr uint32_t kServiceSocketId = 1;
constexpr uint32_t kTopicSocketId = 2;

}  // namespace

std::mutex& Mutex() { return g_mutex; }
std::deque<std::string>& ServiceResponses() { return g_service_responses; }
std::deque<std::string>& TopicMessages() { return g_topic_messages; }
const std::string& TopicList() { return g_topic_list; }
std::vector<std::string>& SentServiceMessagesStore() {
  return g_sent_service_messages;
}
std::vector<std::string>& SentTopicMessagesStore() {
  return g_sent_topic_messages;
}
std::vector<std::string>& DialedUrlsStore() { return g_dialed_urls; }
uint32_t& NextSocketId() { return g_next_socket_id; }
uint32_t ServiceSocketId() { return kServiceSocketId; }
uint32_t TopicSocketId() { return kTopicSocketId; }

void Reset() {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_service_responses.clear();
  g_topic_messages.clear();
  g_topic_list.clear();
  g_sent_service_messages.clear();
  g_sent_topic_messages.clear();
  g_dialed_urls.clear();
  g_next_socket_id = 1;
}

void PushServiceResponse(const std::string& response) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_service_responses.push_back(response);
}

void SetTopicList(const std::string& message) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_topic_list = message;
}

std::vector<std::string> SentServiceMessages() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_sent_service_messages;
}

std::vector<std::string> SentTopicMessages() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_sent_topic_messages;
}

std::vector<std::string> DialedUrls() {
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_dialed_urls;
}

}  // namespace fake_nngi
}  // namespace projectairsim_cpp_tests

namespace nngi {

struct nng_aio {
  std::function<void()> callback;
  int result = 0;
  nng_msg* msg = nullptr;
};

struct nng_msg {
  std::string body;
};

int nng_aio_alloc(nng_aio** aio, void (*callback)(void*), void* arg) {
  *aio = new nng_aio;
  (*aio)->callback = [callback, arg] { callback(arg); };
  return 0;
}

void nng_aio_cancel(nng_aio*) {}

nng_msg* nng_aio_get_msg(nng_aio* aio) { return aio->msg; }

void nng_aio_reap(nng_aio* aio) { delete aio; }

int nng_aio_result(nng_aio* aio) { return aio->result; }

int nng_close(nng_socket) { return 0; }

int nng_ctx_close(nng_ctx) { return 0; }

int nng_ctx_open(nng_ctx* ctx, nng_socket socket) {
  ctx->id = socket.id;
  return 0;
}

void nng_ctx_recv(nng_ctx ctx, nng_aio* aio) {
  void* data = nullptr;
  std::size_t size = 0;
  aio->result = nng_recv(nng_socket{ctx.id}, &data, &size, NNG_FLAG_ALLOC);
  if (aio->result == 0) {
    aio->msg = new nng_msg{std::string(static_cast<char*>(data), size)};
    nng_free(data, size);
  }
  // The real one also calls back from another thread
  std::thread(aio->callback).detach();
}

int nng_ctx_sendmsg(nng_ctx ctx, nng_msg* msg, int) {
  nng_send(nng_socket{ctx.id}, msg->body.data(), msg->body.size(), 0);
  nng_msg_free(msg);
  return 0;
}

int nng_dial(nng_socket, const char* addr, nng_dialer*, int) {
  std::lock_guard<std::mutex> lock(projectairsim_cpp_tests::fake_nngi::Mutex());
  projectairsim_cpp_tests::fake_nngi::DialedUrlsStore().emplace_back(addr);
  return 0;
}

void nng_free(void* buf, std::size_t) { delete[] static_cast<uint8_t*>(buf); }

int nng_msg_alloc(nng_msg** msg, std::size_t size) {
  *msg = new nng_msg{std::string(size, '\0')};
  return 0;
}

int nng_msg_append(nng_msg* msg, const void* data, std::size_t size) {
  msg->body.append(static_cast<const char*>(data), size);
  return 0;
}

void* nng_msg_body(nng_msg* msg) { return msg->body.data(); }

void nng_msg_free(nng_msg* msg) { delete msg; }

std::size_t nng_msg_len(const nng_msg* msg) { return msg->body.size(); }

int nng_pair0_open(nng_socket* socket) {
  std::lock_guard<std::mutex> lock(projectairsim_cpp_tests::fake_nngi::Mutex());
  socket->id = projectairsim_cpp_tests::fake_nngi::NextSocketId()++;
  return 0;
}

int nng_req0_open(nng_socket* socket) {
  std::lock_guard<std::mutex> lock(projectairsim_cpp_tests::fake_nngi::Mutex());
  socket->id = projectairsim_cpp_tests::fake_nngi::NextSocketId()++;
  return 0;
}

int nng_recv(nng_socket socket, void* buf, std::size_t* size, int flags) {
  if ((flags & NNG_FLAG_ALLOC) == 0) return NNG_EINVAL;

  std::lock_guard<std::mutex> lock(projectairsim_cpp_tests::fake_nngi::Mutex());
  if (socket.id == projectairsim_cpp_tests::fake_nngi::TopicSocketId()) {
    if (projectairsim_cpp_tests::fake_nngi::TopicMessages().empty()) {
      return NNG_ETIMEDOUT;
    }

    const std::string response =
        projectairsim_cpp_tests::fake_nngi::TopicMessages().front();
    projectairsim_cpp_tests::fake_nngi::TopicMessages().pop_front();

    auto* bytes = new uint8_t[response.size()];
    std::memcpy(bytes, response.data(), response.size());
    *static_cast<void**>(buf) = bytes;
    *size = response.size();
    return 0;
  }

  if (socket.id != projectairsim_cpp_tests::fake_nngi::ServiceSocketId()) {
    return NNG_ETIMEDOUT;
  }
  if (projectairsim_cpp_tests::fake_nngi::ServiceResponses().empty()) {
    return NNG_ECANCELED;
  }

  const std::string response =
      projectairsim_cpp_tests::fake_nngi::ServiceResponses().front();
  projectairsim_cpp_tests::fake_nngi::ServiceResponses().pop_front();

  auto* bytes = new uint8_t[response.size()];
  std::memcpy(bytes, response.data(), response.size());
  *static_cast<void**>(buf) = bytes;
  *size = response.size();
  return 0;
}

int nng_send(nng_socket socket, void* buf, std::size_t len, int) {
  std::lock_guard<std::mutex> lock(projectairsim_cpp_tests::fake_nngi::Mutex());
  if (socket.id == projectairsim_cpp_tests::fake_nngi::ServiceSocketId()) {
    projectairsim_cpp_tests::fake_nngi::SentServiceMessagesStore().emplace_back(
        static_cast<const char*>(buf), len);
  } else if (socket.id == projectairsim_cpp_tests::fake_nngi::TopicSocketId()) {
    const std::string message(static_cast<const char*>(buf), len);
    projectairsim_cpp_tests::fake_nngi::SentTopicMessagesStore().push_back(
        message);
    const std::string& topic_list =
        projectairsim_cpp_tests::fake_nngi::TopicList();
    if (!topic_list.empty() && message.find("/$topics") != std::string::npos)
      projectairsim_cpp_tests::fake_nngi::TopicMessages().push_back(topic_list);
  }
  return 0;
}

int nng_socket_set_ms(nng_socket, const char*, nng_duration) { return 0; }

const char* nng_strerror(int error) {
  switch (error) {
    case NNG_ETIMEDOUT:
      return "timed out";
    case NNG_ECLOSED:
      return "closed";
    case NNG_ECANCELED:
      return "canceled";
    case NNG_EINVAL:
      return "invalid";
    default:
      return "fake nng error";
  }
}

const char* nng_version(void) { return "fake-nng"; }

}  // namespace nngi
