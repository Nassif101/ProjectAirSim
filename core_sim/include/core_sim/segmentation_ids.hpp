// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SEGMENTATION_IDS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SEGMENTATION_IDS_HPP_

#include <atomic>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <vector>

namespace microsoft {
namespace projectairsim {

// The segmentation IDs of the objects in a scene, by their names. A camera
// draws an object in the color of its ID, and a laser scanner tells the ID of
// what it has hit. Any thread can use this at any time.
class SegmentationIds {
 public:
  enum class Kind {
    kNone,      // No object has an ID until somebody gives it one
    kFromName,  // 0 to 255, made of the letters of a name. Digits don't count,
                // so Chair_1 and Chair_2 have the same one.
    kUnique     // Every name has its own one: 1, 2, 3, and so on
  };

  explicit SegmentationIds(Kind kind = Kind::kFromName) : kind_(kind) {}

  // There is one more object with this name. Returns its ID, -1 if it has none.
  int Add(const std::string& name);

  // There is one less. If its name comes back later, it has the same ID again.
  void Remove(const std::string& name);

  // The ID that an object with exactly this name has or would have, -1 if none
  int Reserve(const std::string& name);

  // The ID of the object with this name, or if there is none, of one whose name
  // differs only in small and capital letters. -1 if there is no such object.
  int Get(const std::string& name) const;

  // Gives the objects with this name another ID, -1 for none. If `is_regex`,
  // all whose complete name fits, no matter whether letters are small or
  // capital ones. Returns false if there are none. Throws an Error if the regex
  // or the ID is wrong.
  bool Set(const std::string& name, int id, bool is_regex);

  // The names of all objects that have an ID, and these IDs
  std::map<std::string, int> GetAll() const;

  // The names of all objects whose complete name fits
  std::vector<std::string> Find(const std::string& regex) const;

  // Another number as soon as an object has got another ID
  int GetVersion() const { return version_; }

 private:
  struct Known {
    int id = -1;
    int count = 0;  // of the objects that have this name now
  };

  Known& FindOrMake(const std::string& name);

  int MakeId(const std::string& name);

  const Kind kind_;
  mutable std::mutex mutex_;
  std::map<std::string, Known> known_;
  std::set<int> set_ids_;  // those that somebody has set
  int last_id_ = 0;        // of the unique ones
  std::atomic<int> version_{0};
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SEGMENTATION_IDS_HPP_
