// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/segmentation_ids.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;
using projectairsim::SegmentationIds;
using Kind = SegmentationIds::Kind;
using Names = std::vector<std::string>;
using NamesAndIds = std::map<std::string, int>;

TEST(SegmentationIds, AreMadeOfTheLettersOfAName) {
  SegmentationIds ids;
  EXPECT_EQ(ids.Add("Chair_1"), 12);  // 5 + 99 + 104 + 97 + 105 + 114 - 512
  EXPECT_EQ(ids.Add("Chair_2"), 12);
  EXPECT_EQ(ids.Add("CHAIR"), 12);
  EXPECT_EQ(ids.Add("Tree_12"), 181);
  EXPECT_EQ(ids.Add("12"), 5);
}

TEST(SegmentationIds, AreAllDifferentIfWanted) {
  SegmentationIds ids(Kind::kUnique);
  EXPECT_EQ(ids.Add("Ground"), 1);
  EXPECT_EQ(ids.Add("Chair_1"), 2);
  EXPECT_EQ(ids.Add("Chair_2"), 3);
  EXPECT_EQ(ids.Add("Chair_1"), 2);
  EXPECT_EQ(ids.Add("chair_1"), 4);
  EXPECT_EQ(
      ids.GetAll(),
      NamesAndIds(
          {{"Ground", 1}, {"Chair_1", 2}, {"Chair_2", 3}, {"chair_1", 4}}));
}

TEST(SegmentationIds, CanBeSetForOneName) {
  SegmentationIds ids(Kind::kUnique);
  ids.Add("Chair_1");
  ids.Add("Chair_10");
  EXPECT_TRUE(ids.Set("Chair_1", 77, false));
  EXPECT_EQ(ids.Get("Chair_1"), 77);
  EXPECT_EQ(ids.Get("Chair_10"), 2);
  EXPECT_FALSE(ids.Set("chair_1", 78, false));
  EXPECT_FALSE(ids.Set("Chair_.*", 78, false));
  EXPECT_FALSE(ids.Set("Table", 78, false));
  EXPECT_EQ(ids.Get("Chair_1"), 77);
  // A second object with this name has the same one
  EXPECT_EQ(ids.Add("Chair_1"), 77);
}

TEST(SegmentationIds, CanBeSetForAllNamesThatFit) {
  SegmentationIds ids(Kind::kUnique);
  for (const char* name : {"Chair_1", "Chair_2", "Armchair_1", "Table_1"})
    ids.Add(name);
  EXPECT_TRUE(ids.Set("chair_.*", 40, true));
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Armchair_1", 3},
                                       {"Chair_1", 40},
                                       {"Chair_2", 40},
                                       {"Table_1", 4}}));
  EXPECT_FALSE(ids.Set("chair", 41, true));  // Not a complete name
  EXPECT_TRUE(ids.Set(".*", 0, true));
  EXPECT_EQ(ids.Get("Table_1"), 0);
}

TEST(SegmentationIds, AreNeverGivenTwice) {
  SegmentationIds ids(Kind::kUnique);
  ids.Add("Chair");
  EXPECT_TRUE(ids.Set("Chair", 65535, false));
  EXPECT_EQ(ids.Add("Table"), 2);
  EXPECT_TRUE(ids.Set("Chair", 3, false));
  EXPECT_FALSE(ids.Set("Lamp", 5, false));  // Nobody has got this one
  EXPECT_EQ(ids.Add("Lamp"), 4);
  EXPECT_EQ(ids.Add("Door"), 5);
}

TEST(SegmentationIds, CanBeReservedForObjectsThatComeLater) {
  SegmentationIds ids(Kind::kUnique);
  EXPECT_EQ(ids.Reserve("Chair"), 1);
  EXPECT_EQ(ids.Reserve("Chair"), 1);
  EXPECT_EQ(ids.Add("Table"), 2);
  // There is no chair yet
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Table", 2}}));
  EXPECT_EQ(ids.Get("Chair"), -1);
  EXPECT_TRUE(ids.Find("Chair").empty());
  EXPECT_FALSE(ids.Set("Chair", 5, false));
  EXPECT_EQ(ids.Add("Chair"), 1);
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Chair", 1}, {"Table", 2}}));

  ids.Remove("Chair");
  EXPECT_EQ(ids.Reserve("Chair"), 1);
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Table", 2}}));
}

TEST(SegmentationIds, EndWithTheLastColor) {
  SegmentationIds ids(Kind::kUnique);
  for (int i = 1; i < 65535; ++i) ids.Add(std::to_string(i));
  EXPECT_EQ(ids.Add("the last one"), 65535);
  EXPECT_EQ(ids.Add("one too many"), -1);
  EXPECT_EQ(ids.Get("one too many"), -1);
}

TEST(SegmentationIds, CanBeGivenOnlyToChosenObjects) {
  SegmentationIds ids(Kind::kNone);
  EXPECT_EQ(ids.Add("Chair"), -1);
  EXPECT_EQ(ids.Add("Table"), -1);
  EXPECT_TRUE(ids.GetAll().empty());
  EXPECT_TRUE(ids.Set("Chair", 7, false));
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Chair", 7}}));
  EXPECT_EQ(ids.Get("Table"), -1);

  // And can be taken away
  EXPECT_TRUE(ids.Set("Chair", -1, false));
  EXPECT_TRUE(ids.GetAll().empty());
  EXPECT_EQ(ids.Get("Chair"), -1);
}

TEST(SegmentationIds, CanBeAskedWithoutCapitalLetters) {
  SegmentationIds ids(Kind::kUnique);
  ids.Add("Chair");
  ids.Add("chair");
  ids.Add("Table");
  EXPECT_EQ(ids.Get("Chair"), 1);
  EXPECT_EQ(ids.Get("chair"), 2);
  EXPECT_EQ(ids.Get("tABLE"), 3);
  EXPECT_EQ(ids.Get("Tabl"), -1);
  EXPECT_EQ(ids.Get("Tables"), -1);
}

TEST(SegmentationIds, KnowOnlyObjectsThatAreThere) {
  SegmentationIds ids(Kind::kUnique);
  ids.Add("Chair");
  ids.Add("Chair");
  ids.Add("Table");
  ids.Remove("Chair");
  EXPECT_EQ(ids.Get("Chair"), 1);  // There is another one
  ids.Remove("Chair");
  EXPECT_EQ(ids.Get("Chair"), -1);
  EXPECT_EQ(ids.GetAll(), NamesAndIds({{"Table", 2}}));
  EXPECT_EQ(ids.Find(".*"), Names({"Table"}));
  EXPECT_FALSE(ids.Set("Chair", 5, false));
  EXPECT_FALSE(ids.Set("chair", 5, true));
  ids.Remove("Chair");
  ids.Remove("Lamp");

  EXPECT_EQ(ids.Add("Chair"), 1);
  EXPECT_EQ(ids.Get("Chair"), 1);
  ids.Remove("Chair");
  EXPECT_EQ(ids.Get("Chair"), -1);
}

TEST(SegmentationIds, FindNames) {
  SegmentationIds ids;
  for (const char* name : {"Chair_2", "Chair_1", "Armchair_1", "Table_1"})
    ids.Add(name);
  EXPECT_EQ(ids.Find("Chair_.*"), Names({"Chair_1", "Chair_2"}));
  EXPECT_EQ(ids.Find("chair_.*"), Names());
  EXPECT_EQ(ids.Find("Chair"), Names());
  EXPECT_EQ(ids.Find(".*_1"), Names({"Armchair_1", "Chair_1", "Table_1"}));
}

TEST(SegmentationIds, RefuseWhatMakesNoSense) {
  SegmentationIds ids;
  ids.Add("Chair");
  EXPECT_THROW(ids.Set("Chair", 65536, false), projectairsim::Error);
  EXPECT_THROW(ids.Set("Chair", -2, false), projectairsim::Error);
  EXPECT_THROW(ids.Set("Chair(", 5, true), projectairsim::Error);
  EXPECT_THROW(ids.Find("Chair("), projectairsim::Error);
  EXPECT_FALSE(ids.Set("Chair(", 5, false));  // A name, not a regex
  EXPECT_EQ(ids.Get("Chair"), 12);
}

TEST(SegmentationIds, TellWhenTheyChange) {
  SegmentationIds ids;
  ids.Add("Chair");
  const int before = ids.GetVersion();
  ids.Add("Table");
  ids.Remove("Table");
  ids.Set("Table", 5, false);
  EXPECT_EQ(ids.GetVersion(), before);
  ids.Set("Chair", 5, false);
  EXPECT_NE(ids.GetVersion(), before);
}

TEST(SegmentationIds, CanBeUsedByManyThreads) {
  SegmentationIds ids(Kind::kUnique);
  ids.Add("Chair");
  std::atomic<bool> is_done{false};
  std::thread asks([&] {
    while (!is_done) {
      const int version = ids.GetVersion();
      const int id = ids.Get("Chair");
      EXPECT_TRUE(version == 0 ? id >= 1 : id >= 1000) << id;
      ids.GetAll();
      ids.Find("C.*");
    }
  });
  for (int i = 0; i < 300; ++i) {
    ids.Add("Table_" + std::to_string(i));
    ids.Set("Chair", 1000 + i, false);
    ids.Remove("Table_" + std::to_string(i));
  }
  is_done = true;
  asks.join();
  EXPECT_EQ(ids.Get("Chair"), 1299);
}
