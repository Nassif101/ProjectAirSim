// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "SocketInit.hpp"

#include <stdexcept>

#include "Utils.hpp"

#ifdef _WIN32
#include <Windows.h>
#endif

using namespace mavlink_utils;

SocketInit::SocketInit() {
#ifdef _WIN32
  // Several threads may open their first connection at the same moment. All of
  // them wait here until Winsock is ready.
  static const int rc = [] {
    WSADATA wsaData;
    return WSAStartup(MAKEWORD(2, 2), &wsaData);
  }();
  if (rc != 0) {
    throw std::runtime_error(
        Utils::stringf("WSAStartup failed with error : %d\n", rc));
  }
#endif
}
