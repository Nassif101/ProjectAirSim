// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_materials.hpp"

#include <map>

namespace microsoft {
namespace projectairsim {

namespace {

// Not everything that is dark for people is dark in infrared light. Most dyes
// for clothes let it through to the bright threads below them, but soot, which
// makes plastic and rubber black, does not.
const std::map<std::string, WorldMaterial>& GetMaterials() {
  static const Eigen::Vector3f unknown = WorldMaterial().color;
  static const std::map<std::string, WorldMaterial> materials = {
      // Buildings
      {"plaster", {{0.70f, 0.67f, 0.62f}, 0.9f}},
      {"ceiling", {{0.75f, 0.75f, 0.71f}, 0.8f}},
      {"tiles", {{0.19f, 0.16f, 0.15f}, 0.25f}},
      {"carpet", {{0.04f, 0.03f, 0.02f}, 0.4f}},
      {"wood_floor", {{0.22f, 0.12f, 0.06f}, 0.55f}},
      {"brick", {{0.14f, 0.09f, 0.07f}, 0.4f}},
      {"concrete", {{0.25f, 0.25f, 0.24f}, 0.3f}},
      {"roof_tiles", {unknown, 0.4f}},
      {"glass", {unknown, 0.05f}},
      {"window", {unknown, 0.05f}},
      {"lamp", {unknown, 0.7f}},
      // Furniture and goods
      {"wood", {{0.36f, 0.21f, 0.10f}, 0.65f}},
      {"wood_dark", {{0.11f, 0.03f, 0.02f}, 0.45f}},
      {"wood_white", {{0.71f, 0.71f, 0.67f}, 0.8f}},
      {"wood_cut", {unknown, 0.65f}},
      {"plastic_black", {{0.01f, 0.01f, 0.01f}, 0.05f}},
      {"plastic_white", {{0.69f, 0.69f, 0.69f}, 0.8f}},
      {"plastic_blue", {{0.01f, 0.05f, 0.26f}, 0.5f}},
      {"plastic_gray", {unknown, 0.4f}},
      {"cardboard", {{0.39f, 0.21f, 0.09f}, 0.6f}},
      {"paper", {{0.79f, 0.77f, 0.69f}, 0.8f}},
      {"book_blue", {unknown, 0.5f}},
      {"book_green", {unknown, 0.5f}},
      {"book_red", {unknown, 0.6f}},
      {"wrap", {{0.52f, 0.60f, 0.66f}, 0.4f}},
      {"ceramic", {unknown, 0.8f}},
      // Metal, most of it with paint on it
      {"metal", {unknown, 0.5f}},
      {"sheet_white", {{0.61f, 0.61f, 0.58f}, 0.7f}},
      {"sheet_gray", {{0.21f, 0.23f, 0.26f}, 0.35f}},
      {"sheet_green", {unknown, 0.35f}},
      {"sheet_red", {unknown, 0.45f}},
      {"paint_white", {unknown, 0.8f}},
      {"paint_gray", {{0.26f, 0.29f, 0.32f}, 0.35f}},
      {"paint_blue", {{0.01f, 0.04f, 0.20f}, 0.4f}},
      {"paint_green", {unknown, 0.35f}},
      {"paint_orange", {{0.69f, 0.11f, 0.01f}, 0.65f}},
      {"paint_red", {unknown, 0.55f}},
      {"paint_yellow", {{0.83f, 0.45f, 0.01f}, 0.7f}},
      // People
      {"skin_light", {unknown, 0.6f}},
      {"skin_tan", {unknown, 0.55f}},
      {"skin_dark", {unknown, 0.45f}},
      {"hair_black", {unknown, 0.2f}},
      {"hair_brown", {unknown, 0.4f}},
      {"hair_blond", {unknown, 0.6f}},
      {"hair_gray", {unknown, 0.5f}},
      {"fabric_beige", {unknown, 0.6f}},
      {"fabric_black", {unknown, 0.3f}},
      {"fabric_blue", {unknown, 0.5f}},
      {"fabric_gray", {unknown, 0.45f}},
      {"fabric_green", {unknown, 0.5f}},
      {"fabric_red", {unknown, 0.6f}},
      {"denim", {unknown, 0.5f}},
      {"leather", {unknown, 0.3f}},
      // Nature and roads
      {"leaves", {unknown, 0.5f}},
      {"needles", {unknown, 0.35f}},
      {"bark", {unknown, 0.35f}},
      {"bark_smooth", {unknown, 0.45f}},
      {"grass", {unknown, 0.45f}},
      {"crop", {unknown, 0.5f}},
      {"straw", {unknown, 0.5f}},
      {"moss", {unknown, 0.35f}},
      {"forest_floor", {unknown, 0.35f}},
      {"soil", {unknown, 0.25f}},
      {"rock", {unknown, 0.3f}},
      {"asphalt", {unknown, 0.17f}}};
  return materials;
}

}  // namespace

const WorldMaterial& GetMaterial(const std::string& name) {
  static const WorldMaterial unknown;
  const auto found = GetMaterials().find(name);
  return found != GetMaterials().end() ? found->second : unknown;
}

bool HasMaterial(const std::string& name) {
  return GetMaterials().count(name) > 0;
}

}  // namespace projectairsim
}  // namespace microsoft
