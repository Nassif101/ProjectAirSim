// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_RAYS_VISIBLE_THINGS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_RAYS_VISIBLE_THINGS_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "core_sim/segmentation_ids.hpp"

namespace microsoft {
namespace projectairsim {

// The names and labels of all things that sensors can see. Any thread can use
// it at any time.
class VisibleThings {
 public:
  // `ids` are the labels of the things
  explicit VisibleThings(std::shared_ptr<SegmentationIds> ids =
                             std::make_shared<SegmentationIds>());

  // The number of a new thing. Several things can have the same name.
  int Add(const std::string& name);
  void Remove(int thing);

  // "" if there is no such thing
  std::string GetName(int thing) const;

  // The segmentation ID of a thing, the same as in the label pictures of
  // cameras, or -1 if there is no such thing or if there are no labels
  int GetLabel(int thing) const;

  // Something else as soon as other things are there
  int GetVersion() const;

  // The names of all numbers so far, "" for those that are gone
  std::vector<std::string> GetNames() const;

 private:
  struct Thing {
    std::string name;
    int label = -1;
    bool is_there = false;
  };

  const std::shared_ptr<SegmentationIds> ids_;
  mutable std::mutex mutex_;
  mutable std::vector<Thing> things_;
  mutable int ids_version_;  // for which the labels of the things are right
  std::vector<int> free_numbers_;
  int version_ = 0;
};

// The things that a sensor does not see
class HiddenThings {
 public:
  HiddenThings() {}

  // A * in a name stands for any letters, also for none
  explicit HiddenThings(std::vector<std::string> names);

  void Add(const std::string& name);

  // Whether something with this name is hidden
  bool Has(const std::string& name) const;

  bool Has(int thing) const {
    return thing >= 0 && thing < static_cast<int>(is_hidden_.size()) &&
           is_hidden_[thing];
  }

  // Looks for the names again if there are other things now
  void Update(const VisibleThings& things);

 private:
  std::vector<std::string> names_;
  std::vector<char> is_hidden_;  // for each number of a thing
  int version_ = -1;             // of the things for which this is right
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_RAYS_VISIBLE_THINGS_HPP_
