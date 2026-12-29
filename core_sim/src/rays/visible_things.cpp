// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/rays/visible_things.hpp"

#include <algorithm>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

// Whether a name is as `pattern` says, in which a * stands for any letters
bool IsLike(const std::string& name, const std::string& pattern) {
  size_t at = 0, wanted = 0;
  size_t star = std::string::npos, after_star = 0;
  while (at < name.size()) {
    if (wanted < pattern.size() && pattern[wanted] == '*') {
      star = wanted++;
      after_star = at;
    } else if (wanted < pattern.size() && pattern[wanted] == name[at]) {
      ++wanted;
      ++at;
    } else if (star != std::string::npos) {
      // The last star stands for one letter more
      wanted = star + 1;
      at = ++after_star;
    } else {
      return false;
    }
  }
  while (wanted < pattern.size() && pattern[wanted] == '*') ++wanted;
  return wanted == pattern.size();
}

}  // namespace

// class VisibleThings

VisibleThings::VisibleThings(std::shared_ptr<SegmentationIds> ids)
    : ids_(std::move(ids)), ids_version_(ids_->GetVersion()) {}

int VisibleThings::Add(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  ++version_;
  int number = static_cast<int>(things_.size());
  if (free_numbers_.empty()) {
    things_.emplace_back();
  } else {
    number = free_numbers_.back();
    free_numbers_.pop_back();
  }
  things_[number] = {name, ids_->Reserve(name), true};
  return number;
}

void VisibleThings::Remove(int thing) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (thing < 0 || thing >= static_cast<int>(things_.size()) ||
      !things_[thing].is_there)
    return;
  ++version_;
  things_[thing] = {};
  free_numbers_.push_back(thing);
}

std::string VisibleThings::GetName(int thing) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (thing < 0 || thing >= static_cast<int>(things_.size())) return "";
  return things_[thing].name;
}

int VisibleThings::GetLabel(int thing) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (thing < 0 || thing >= static_cast<int>(things_.size())) return -1;
  const int ids_version = ids_->GetVersion();
  if (ids_version != ids_version_) {
    ids_version_ = ids_version;
    for (Thing& known : things_) {
      if (known.is_there) known.label = ids_->Reserve(known.name);
    }
  }
  return things_[thing].label;
}

int VisibleThings::GetVersion() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return version_;
}

std::vector<std::string> VisibleThings::GetNames() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> names;
  for (const Thing& thing : things_) names.push_back(thing.name);
  return names;
}

// class HiddenThings

HiddenThings::HiddenThings(std::vector<std::string> names)
    : names_(std::move(names)) {}

void HiddenThings::Add(const std::string& name) {
  names_.push_back(name);
  version_ = -1;
}

bool HiddenThings::Has(const std::string& name) const {
  return std::any_of(
      names_.begin(), names_.end(),
      [&name](const std::string& pattern) { return IsLike(name, pattern); });
}

void HiddenThings::Update(const VisibleThings& things) {
  if (names_.empty()) return;
  const int version = things.GetVersion();
  if (version == version_) return;
  version_ = version;
  is_hidden_.clear();
  for (const std::string& name : things.GetNames())
    is_hidden_.push_back(Has(name));
}

}  // namespace projectairsim
}  // namespace microsoft
