// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SERVICE_MANAGER_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SERVICE_MANAGER_HPP_

#include <chrono>
#include <memory>

#include "core_sim/client_authorization.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/service.hpp"
#include "core_sim/service_method.hpp"
#include "json.hpp"

namespace microsoft {
namespace projectairsim {

using json = nlohmann::json;

class ServiceManager {
 public:
  explicit ServiceManager(const Logger& logger,
                          const ClientAuthorization& client_authorization);
  explicit ServiceManager(const Logger& logger);

  void Load(const json& config_json);

  void RegisterMethod(const ServiceMethod& method,
                      MethodHandler method_handler);

  void UnregisterMethod(const ServiceMethod& method);

  void UnregisterAllMethods();

  // From now on every request is refused, because what the methods use is about
  // to go or is still being made.
  void StopAnswering();

  // Waits for the end of the requests that are running, except for one that
  // calls this itself. Returns false if it takes longer than the limit.
  bool WaitForRequests(std::chrono::milliseconds limit);

  void StartAnswering();

  void Start();

  void Stop();

 private:
  class Impl;
  std::shared_ptr<Impl> pimpl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SERVICE_MANAGER_HPP_
