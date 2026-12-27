// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_FOR_ALL_HPP_
#define CORE_SIM_SRC_WORLD_FOR_ALL_HPP_

#include <functional>

namespace microsoft {
namespace projectairsim {

// Does something for all numbers below `count`, on all cores. Nobody knows in
// which order, so no number may need the result of another one.
void ForAll(int count, const std::function<void(int)>& action);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_FOR_ALL_HPP_
