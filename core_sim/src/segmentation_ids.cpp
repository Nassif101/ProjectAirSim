// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/segmentation_ids.hpp"

#include <regex>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

// The label images have a color of its own for every ID up to this one
constexpr int kHighestId = 65535;

char MakeSmall(char letter) {
  return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a')
                                        : letter;
}

bool AreSameLetters(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (MakeSmall(a[i]) != MakeSmall(b[i])) return false;
  }
  return true;
}

// All letters of a name together
int AddLetters(const std::string& name) {
  int sum = 5;
  for (const char letter : name) {
    const int number = static_cast<unsigned char>(MakeSmall(letter));
    if (number >= 'a') sum += number;
  }
  return sum % 256;
}

std::regex MakeRegex(const std::string& text,
                     std::regex::flag_type flags = std::regex::ECMAScript) {
  try {
    return std::regex(text, flags);
  } catch (const std::regex_error& error) {
    throw Error("'" + text + "' is not a regular expression: " + error.what());
  }
}

}  // namespace

int SegmentationIds::Add(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  Known& known = FindOrMake(name);
  ++known.count;
  return known.id;
}

void SegmentationIds::Remove(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto known = known_.find(name);
  if (known != known_.end() && known->second.count > 0) --known->second.count;
}

int SegmentationIds::Reserve(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  return FindOrMake(name).id;
}

int SegmentationIds::Get(const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto same = known_.find(name);
  if (same != known_.end() && same->second.count > 0) return same->second.id;
  for (const auto& [known_name, known] : known_) {
    if (known.count > 0 && AreSameLetters(known_name, name)) return known.id;
  }
  return -1;
}

bool SegmentationIds::Set(const std::string& name, int id, bool is_regex) {
  if (id < -1 || id > kHighestId)
    throw Error("A segmentation ID must be between 0 and " +
                std::to_string(kHighestId) + ", or -1 for none.");
  std::regex regex;
  if (is_regex)
    regex = MakeRegex(name, std::regex::ECMAScript | std::regex::icase);

  std::lock_guard<std::mutex> lock(mutex_);
  bool is_found = false;
  for (auto& [known_name, known] : known_) {
    if (known.count == 0) continue;
    if (is_regex ? !std::regex_match(known_name, regex) : known_name != name)
      continue;
    known.id = id;
    is_found = true;
  }
  if (is_found) {
    set_ids_.insert(id);
    ++version_;
  }
  return is_found;
}

std::map<std::string, int> SegmentationIds::GetAll() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, int> all;
  for (const auto& [name, known] : known_) {
    if (known.count > 0 && known.id >= 0) all[name] = known.id;
  }
  return all;
}

std::vector<std::string> SegmentationIds::Find(const std::string& text) const {
  const std::regex regex = MakeRegex(text);
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> names;
  for (const auto& [name, known] : known_) {
    if (known.count > 0 && std::regex_match(name, regex)) names.push_back(name);
  }
  return names;
}

SegmentationIds::Known& SegmentationIds::FindOrMake(const std::string& name) {
  const auto [known, is_new] = known_.try_emplace(name);
  if (is_new) known->second.id = MakeId(name);
  return known->second;
}

int SegmentationIds::MakeId(const std::string& name) {
  if (kind_ == Kind::kNone) return -1;
  if (kind_ == Kind::kFromName) return AddLetters(name);
  do {
    ++last_id_;
  } while (set_ids_.count(last_id_) > 0);
  return last_id_ <= kHighestId ? last_id_ : -1;
}

}  // namespace projectairsim
}  // namespace microsoft
