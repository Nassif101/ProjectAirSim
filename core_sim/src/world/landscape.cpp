// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "landscape.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"
#include "nature_models.hpp"
#include "vehicle_models.hpp"
#include "world_ground.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kHalfRoad = 0.5 * RingRoad::kWidth;
constexpr double kRoadside = 0.8;  // m next to the road that are level too
constexpr double kSteepest = 0.4;  // between level places
constexpr double kDeepest = 3.0;   // m, how far level ground goes into a hill
constexpr int kHillLayers = 4;

// How far a place is outside of a rectangle, which is turned to this heading
double GetDistanceToBox(const Vector2d& place, const Vector2d& middle,
                        double heading, const Vector2d& half) {
  const Vector2d way = Eigen::Rotation2Dd(-heading) * (place - middle);
  return (way.cwiseAbs() - half).cwiseMax(0.0).norm();
}

AlignedBox2d Grow(const AlignedBox2d& box, double margin) {
  const Vector2d edge = Vector2d::Constant(margin);
  return AlignedBox2d(box.min() - edge, box.max() + edge);
}

double GetHeadingOf(const Vector2d& way) {
  return std::atan2(way.y(), way.x());
}

// How far the cables between two masts hang down in their middle, in m
double GetSag(const Vector2d& from, const Vector2d& to) {
  return 0.6 * (to - from).squaredNorm() / (40.0 * 40.0);
}

}  // namespace

RingRoad::RingRoad(const Vector2d& middle, const Vector2d& radii, double waves,
                   WorldRandom* random) {
  constexpr double kMost[] = {0.10, 0.07, 0.04};
  double heights[3], starts[3];
  for (int i = 0; i < 3; ++i) {
    heights[i] = waves * random->Get(-kMost[i], kMost[i]);
    starts[i] = random->Get(0.0, 2.0 * M_PI);
  }
  const auto get_place = [&](double angle) {
    double size = 1.0;
    for (int i = 0; i < 3; ++i)
      size += heights[i] * std::cos((i + 2) * angle + starts[i]);
    const Vector2d way(std::cos(angle), std::sin(angle));
    return Vector2d(middle + size * radii.cwiseProduct(way));
  };

  // Many small steps first, then places that are equally far apart
  constexpr int kSteps = 4000;
  std::vector<Vector2d> fine;
  std::vector<double> lengths;
  for (int i = 0; i <= kSteps; ++i) {
    fine.push_back(get_place(2.0 * M_PI * i / kSteps));
    lengths.push_back(i == 0 ? 0.0
                             : lengths[i - 1] + (fine[i] - fine[i - 1]).norm());
  }
  const int count = std::max(8, static_cast<int>(lengths.back() / 2.0));
  AlignedBox2d box;
  for (int i = 0, k = 0; i < count; ++i) {
    const double at = lengths.back() * i / count;
    while (lengths[k + 1] <= at) ++k;
    const double part = (at - lengths[k]) / (lengths[k + 1] - lengths[k]);
    places_.push_back(fine[k] + part * (fine[k + 1] - fine[k]));
    box.extend(places_.back());
  }

  box = Grow(box, kFar);
  corner_ = box.min();
  rows_ = static_cast<int>(box.sizes().x() / kCell) + 1;
  columns_ = static_cast<int>(box.sizes().y() / kCell) + 1;
  cells_.resize(rows_ * columns_);
  const double reach = kFar + 0.71 * kCell + 1.5;
  for (int row = 0; row < rows_; ++row) {
    for (int column = 0; column < columns_; ++column) {
      const Vector2d here = corner_ + kCell * Vector2d(row + 0.5, column + 0.5);
      for (int i = 0; i < count; ++i)
        if ((places_[i] - here).norm() < reach)
          cells_[row * columns_ + column].push_back(i);
    }
  }
}

Vector2d RingRoad::GetRight(int number) const {
  const int count = static_cast<int>(places_.size());
  const Vector2d ahead =
      places_[(number + 1) % count] - places_[(number + count - 1) % count];
  return Vector2d(-ahead.y(), ahead.x()).normalized();
}

double RingRoad::GetDistance(const Vector2d& place, double* along) const {
  const Vector2d cell = (place - corner_) / kCell;
  if (cell.minCoeff() < 0.0 || cell.x() >= rows_ || cell.y() >= columns_)
    return kFar;
  double nearest = kFar;
  const int row = static_cast<int>(cell.x()),
            column = static_cast<int>(cell.y());
  for (int i : cells_[row * columns_ + column]) {
    const Vector2d& from = places_[i];
    const Vector2d way = places_[(i + 1) % places_.size()] - from;
    const double part =
        std::clamp((place - from).dot(way) / way.squaredNorm(), 0.0, 1.0);
    const double distance = (from + part * way - place).norm();
    if (distance >= nearest) continue;
    nearest = distance;
    if (along != nullptr) *along = i + part;
  }
  return nearest;
}

Parcels::Parcels(const Vector2d& middle, double reach, double width,
                 double woods, WorldRandom* random)
    : middle_(middle), width_(width), heading_(random->Get(-M_PI, M_PI)) {
  const int half = static_cast<int>(reach / width) + 2;
  start_ = -width * (half - random->Get(0.0, 1.0));
  for (int i = 0; i < 2 * half; ++i) {
    Row row;
    double border = -reach - width * random->Get(0.4, 1.6);
    while (true) {
      row.borders.push_back(border);
      if (border > reach + 0.4 * width) break;
      const double pick = random->Get(0.0, 1.0);
      const double kind = (pick - woods) / (1.0 - woods);
      row.kinds.push_back(kind < 0.0    ? kWood
                          : kind < 0.42 ? kMeadow
                          : kind < 0.76 ? kCrop
                                        : kPlowed);
      border += width * random->Get(0.8, 1.6);
    }
    rows_.push_back(std::move(row));
  }
}

Parcels::Kind Parcels::GetKind(const Vector2d& place, double* to_border) const {
  const Vector2d way = Eigen::Rotation2Dd(-heading_) * (place - middle_);
  const double across = (way.x() - start_) / width_;
  const int number = std::clamp(static_cast<int>(std::floor(across)), 0,
                                static_cast<int>(rows_.size()) - 1);
  const Row& row = rows_[number];
  const auto next =
      std::upper_bound(row.borders.begin() + 1, row.borders.end() - 1, way.y());
  *to_border =
      std::min({width_ * (across - number), width_ * (number + 1 - across),
                *next - way.y(), way.y() - *(next - 1)});
  return row.kinds[next - row.borders.begin() - 1];
}

std::vector<Parcels::Border> Parcels::GetBorders() const {
  const auto get_place = [&](double across, double along) {
    return Vector2d(middle_ +
                    Eigen::Rotation2Dd(heading_) * Vector2d(across, along));
  };
  std::vector<Border> borders;
  for (size_t i = 0; i < rows_.size(); ++i) {
    const double low = start_ + width_ * i;
    const std::vector<double>& sides = rows_[i].borders;
    for (size_t k = 0; k + 1 < sides.size(); ++k) {
      borders.push_back(
          {get_place(low, sides[k]), get_place(low, sides[k + 1])});
      borders.push_back(
          {get_place(low, sides[k]), get_place(low + width_, sides[k])});
    }
  }
  return borders;
}

double Landscape::Site::GetDistance(const Vector2d& other) const {
  return GetDistanceToBox(other, place, heading, half);
}

bool Landscape::Site::IsBeyond(double distance, const Vector2d& other) const {
  return (other - place).norm() > half.norm() + distance;
}

Landscape::Landscape(const LandscapeSettings& settings, uint64_t seed,
                     const RobotPlaces& robots)
    : settings_(settings),
      seed_(seed),
      land_(
          GetGroundBox(settings.area, settings.margin, settings.ground_count)),
      hills_(seed, "hills"),
      patches_(seed, "patches"),
      hill_at_start_(hills_.GetRough(0.0, 0.0, kHillLayers)),
      road_([&] {
        WorldRandom random(seed, "road");
        return RingRoad(settings.road_middle, settings.road_radii,
                        settings.road_waves, &random);
      }()),
      parcels_([&] {
        WorldRandom random(seed, "parcels");
        return Parcels(land_.center(), 0.5 * land_.sizes().norm(),
                       settings.field_width, settings.woods, &random);
      }()) {
  // A road is not as rough and not as steep as the hills around it
  constexpr double kSteepestRoad = 0.12;
  constexpr int kReach = 7, kMostRounds = 50;
  const std::vector<Vector2d>& places = road_.GetPlaces();
  const int count = static_cast<int>(places.size());
  for (const Vector2d& place : places) road_heights_.push_back(GetHill(place));
  double steepest = 1.0;
  for (int round = 0; round < kMostRounds && steepest > kSteepestRoad;
       ++round) {
    const std::vector<double> before = road_heights_;
    for (int i = 0; i < count; ++i) {
      double sum = 0.0;
      for (int k = -kReach; k <= kReach; ++k)
        sum += (kReach + 1 - std::abs(k)) * before[(i + k + count) % count];
      road_heights_[i] = sum / ((kReach + 1) * (kReach + 1));
    }
    steepest = 0.0;
    for (int i = 0; i < count; ++i) {
      const int next = (i + 1) % count;
      steepest =
          std::max(steepest, std::abs(road_heights_[next] - road_heights_[i]) /
                                 (places[next] - places[i]).norm());
    }
  }
  PlanLine(robots);
  PlanSites(robots);
}

double Landscape::GetHill(const Vector2d& place) const {
  // As high at the start as where the ground ends
  constexpr double kFlatEdge = 40.0;  // m
  const double to_edge = std::min((place - land_.min()).minCoeff(),
                                  (land_.max() - place).minCoeff());
  const double part =
      RiseBetween(settings_.flat_edge, 4.0 * settings_.flat_edge,
                  settings_.flat.exteriorDistance(place)) *
      RiseBetween(0.0, kFlatEdge, to_edge);
  if (part <= 0.0) return 0.0;
  const Vector2d at = place / settings_.hill_length;
  return 0.65 * settings_.hill_height * part *
         (hills_.GetRough(at.x(), at.y(), kHillLayers) - hill_at_start_);
}

double Landscape::GetRoadHeight(double along) const {
  const size_t number = static_cast<size_t>(along) % road_heights_.size();
  const double next = road_heights_[(number + 1) % road_heights_.size()];
  const double part = along - std::floor(along);
  return road_heights_[number] + part * (next - road_heights_[number]);
}

double Landscape::GetHeight(const Vector2d& place) const {
  constexpr double kSlope = 9.0;  // m, from level ground to the hills
  double sum = GetHill(place), weight = 1.0;
  const auto add_level = [&](double height, double distance) {
    if (distance >= kSlope) return;
    const double level = 1.0 - RiseBetween(0.0, kSlope, distance);
    const double share = level / (1.0 - level + 1e-6);
    sum += share * height;
    weight += share;
  };
  double along = 0.0;
  const double to_road = road_.GetDistance(place, &along);
  if (to_road < RingRoad::kFar) {
    add_level(GetRoadHeight(along), to_road - kHalfRoad - kRoadside);
  }
  for (const Site& site : sites_) {
    if (!site.IsBeyond(kSlope, place))
      add_level(site.height, site.GetDistance(place));
  }
  return sum / weight;
}

std::vector<double> Landscape::GetShares(const Vector2d& place) const {
  double to_border = 0.0;
  const Parcels::Kind kind = parcels_.GetKind(place, &to_border);
  const double to_road = road_.GetDistance(place) - kHalfRoad;
  double soil = 0.0, to_building = RingRoad::kFar;
  for (const Site& site : sites_) {
    if (site.IsBeyond(std::max(4.0, site.to_road + 3.0), place)) continue;
    // Houses have a garden and a way to the road, the others have a yard
    const double outside = site.GetDistance(place);
    const Vector2d ahead = GetHeading(site.heading).head<2>();
    const double half = 0.5 * site.to_road;
    double to_soil = GetDistanceToBox(place, site.place + half * ahead,
                                      site.heading, Vector2d(half, 1.7));
    if (buildings_[site.building].model.name != "House")
      to_soil = std::min(to_soil, outside);
    soil = std::max(soil, 1.0 - RiseBetween(0.0, 0.8, to_soil));
    to_building = std::min(to_building, outside);
  }
  const double asphalt = 1.0 - RiseBetween(-0.35, 0.35, to_road);
  // There is grass between the fields, next to the road, around the buildings
  // and at the start
  const double field =
      RiseBetween(0.6, 1.4, to_border) * RiseBetween(1.5, 2.3, to_road) *
      RiseBetween(3.0, 3.8, to_building) *
      RiseBetween(6.0, 7.0, settings_.flat.exteriorDistance(place));
  // In some places something else grows or comes through
  constexpr int kGrass = 0, kSoil = 1, kCrops = 2, kAsphalt = 3;
  struct Mixture {
    int most, other;
    double share;  // of the other one, at most
  };
  constexpr Mixture kMixtures[] = {{kGrass, kCrops, 0.3},
                                   {kSoil, kCrops, 0.1},
                                   {kCrops, kSoil, 0.2},
                                   {kSoil, kGrass, 0.7}};  // below trees
  const double patch = RiseBetween(
      0.0, 0.7, patches_.GetRough(place.x() / 12.0, place.y() / 12.0, 3));
  std::vector<double> shares(4, 0.0);
  const auto add = [&](const Mixture& mixture, double share) {
    shares[mixture.most] += share * (1.0 - mixture.share * patch);
    shares[mixture.other] += share * (mixture.share * patch);
  };
  const double rest = (1.0 - asphalt) * (1.0 - soil);
  add(kMixtures[kind], rest * field);
  add(kMixtures[Parcels::kMeadow], rest * (1.0 - field));
  shares[kSoil] += (1.0 - asphalt) * soil;
  shares[kAsphalt] = asphalt;
  return shares;
}

WorldGround Landscape::MakeGround() const {
  return projectairsim::MakeGround(
      settings_.area, settings_.margin, settings_.ground_count,
      [&](double north, double east) { return GetHeight({north, east}); },
      {"grass", "soil", "crop", "asphalt"},
      [&](double north, double east) { return GetShares({north, east}); });
}

double Landscape::GetDistanceToLine(const Vector2d& place) const {
  const Vector2d ahead = GetHeading(settings_.line_heading).head<2>();
  const Vector2d way = place - settings_.line_place;
  return std::abs(ahead.x() * way.y() - ahead.y() * way.x());
}

void Landscape::PlanLine(const RobotPlaces& robots) {
  constexpr int kTries = 40;
  constexpr double kHighEnough = 5.5;  // m over the ground, for the cables
  WorldRandom random(seed_, "power line");
  const Vector2d ahead = GetHeading(settings_.line_heading).head<2>();
  const AlignedBox2d land = Grow(settings_.area, settings_.margin - 4.0);
  double best = -std::numeric_limits<double>::infinity();
  // On steep hills the masts have to be closer to each other
  for (double distance : {40.0, 32.0, 25.0}) {
    const int half = static_cast<int>(land.sizes().norm() / distance) + 1;
    for (int i = 0; i < kTries; ++i) {
      const double start = random.Get(0.0, distance);
      std::vector<Vector2d> masts;
      double room = 2.0, lowest = kHighEnough;
      for (int k = -half; k <= half; ++k) {
        const Vector2d mast =
            settings_.line_place + (start + k * distance) * ahead;
        if (!land.contains(mast)) continue;
        room = std::min({room, road_.GetDistance(mast) - kHalfRoad,
                         settings_.flat.exteriorDistance(mast) - 3.0,
                         (mast - settings_.goal).norm() - 3.0});
        for (const Vector3d& robot : robots)
          room = std::min(room, (mast - robot.head<2>()).norm() - 3.0);
        if (!masts.empty())
          lowest = std::min(lowest, GetCableRoom(masts.back(), mast));
        masts.push_back(mast);
      }
      // Room for the road and for whoever starts comes first
      const double score = 100.0 * room + lowest;
      if (score <= best) continue;
      best = score;
      masts_ = masts;
    }
  }
}

double Landscape::GetCableRoom(const Vector2d& from, const Vector2d& to) const {
  constexpr int kPlaces = 10;
  const double from_height = GetHeight(from), to_height = GetHeight(to);
  double lowest = kCableHeight;
  for (int i = 1; i < kPlaces; ++i) {
    const double part = static_cast<double>(i) / kPlaces;
    const double height = kCableHeight + (1.0 - part) * from_height +
                          part * to_height -
                          4.0 * GetSag(from, to) * part * (1.0 - part);
    lowest = std::min(lowest, height - GetHeight(from + part * (to - from)));
  }
  return lowest;
}

bool Landscape::HasRoom(const Site& site, const RobotPlaces& robots) const {
  const double radius = site.half.norm();
  const Eigen::Rotation2Dd turn(site.heading);
  for (double ahead : {-1.0, 0.0, 1.0}) {
    for (double side : {-1.0, 0.0, 1.0}) {
      const Vector2d way = site.half.cwiseProduct(Vector2d(ahead, side));
      const Vector2d place = site.place + turn * way;
      if (std::abs(GetHill(place) - site.height) > kDeepest) return false;
      double along = 0.0;
      const double room =
          road_.GetDistance(place, &along) - kHalfRoad - kRoadside;
      if (room < 0.5) return false;
      if (room + kHalfRoad + kRoadside >= RingRoad::kFar) continue;
      // The ground between them must not be a cliff
      const double climb = GetRoadHeight(along) - site.height;
      if (std::abs(climb) > kSteepest * room) return false;
    }
  }
  for (const Site& other : sites_) {
    const double room =
        (other.place - site.place).norm() - other.half.norm() - radius;
    if (room < 2.0) return false;
  }
  for (const Vector3d& robot : robots)
    if ((robot.head<2>() - site.place).norm() < radius + 6.0) return false;
  return settings_.flat.exteriorDistance(site.place) >
             radius + 3.0 * settings_.flat_edge &&
         (site.place - settings_.goal).norm() > radius + 8.0 &&
         GetDistanceToLine(site.place) > radius + 3.0 &&
         Grow(settings_.area, settings_.margin - 12.0).contains(site.place);
}

void Landscape::PlanSites(const RobotPlaces& robots) {
  constexpr int kMostTries = 400;
  struct Kind {
    std::string name;
    double share;
    int models;
    Building (*make)(WorldRandom*);
  };
  const Kind kinds[] = {{"house", 0.45, 5, MakeHouse},
                        {"barn", 0.25, 3, MakeBarn},
                        {"garage", 0.15, 2, MakeGarage},
                        {"silo", 0.15, 2, MakeSilo}};
  std::map<std::string, int> numbers;
  WorldRandom random(seed_, "farms");
  const int places = static_cast<int>(road_.GetPlaces().size());
  const int buildings = settings_.buildings;
  for (int i = 0; i < buildings; ++i) {
    int k = 0;
    for (double pick = random.Get(0.0, 1.0); k < 3; ++k) {
      pick -= kinds[k].share;
      if (pick < 0.0) break;
    }
    const std::string name =
        kinds[k].name + " " + std::to_string(random.GetInt(1, kinds[k].models));
    if (numbers.count(name) == 0) {
      WorldRandom look(seed_, name);
      numbers[name] = static_cast<int>(buildings_.size());
      buildings_.push_back(kinds[k].make(&look));
    }
    Site site;
    site.building = numbers[name];
    const Vector2d half = 0.5 * buildings_[site.building].size;
    site.half = half + Vector2d(2.0, k == 3 ? 2.0 : 3.6);
    site.vehicle = 0;
    if (k != 3 && random.IsTrue(0.6))
      site.vehicle = 2 * random.GetInt(0, 1) - 1;

    // All around at first, then anywhere
    const int groups = settings_.farms > 0 ? settings_.farms : buildings;
    for (int attempt = 0; attempt < kMostTries; ++attempt) {
      double part = attempt == 0 ? i % groups + random.Get(0.2, 0.8)
                                 : random.Get(0.0, groups);
      if (settings_.farms > 0) {  // up to 60 m from the middle of a farm
        part =
            std::floor(part) + 0.5 + random.Get(-30.0, 30.0) * groups / places;
      }
      const int at = static_cast<int>(part / groups * places) % places;
      const double side = random.IsTrue(0.5) ? 1.0 : -1.0;
      const Vector2d out = side * road_.GetRight(at);
      const double front = kHalfRoad + random.Get(4.0, 9.0);
      site.to_road = front + half.x();
      site.place = road_.GetPlaces()[at] + site.to_road * out;
      site.heading = GetHeadingOf(-out);
      const double most = 0.05 * site.to_road;
      site.height =
          road_heights_[at] +
          std::clamp(GetHill(site.place) - road_heights_[at], -most, most);
      if (!HasRoom(site, robots)) continue;
      sites_.push_back(site);
      break;
    }
  }
}

bool Landscape::IsFree(const Vector2d& place, double radius,
                       const WorldFiller& filler) const {
  return settings_.flat.exteriorDistance(place) >
             radius + settings_.flat_edge &&
         road_.GetDistance(place) > kHalfRoad + radius + 0.6 &&
         GetDistanceToLine(place) > radius + 1.5 &&
         filler.IsFree(place, radius);
}

void Landscape::AddFarms(WorldFiller* filler) const {
  WorldRandom random(seed_, "parked vehicles");
  std::vector<int> models, cars;
  for (const Building& building : buildings_)
    models.push_back(filler->AddModel(building.model));
  int tractor = -1;
  for (const Site& site : sites_) {
    filler->KeepFree(site.place, site.half.norm());
    filler->Add(models[site.building], filler->GetGround(site.place),
                site.heading);
    if (site.vehicle == 0) continue;

    // Next to the building, some of them backwards
    const Building& building = buildings_[site.building];
    int model = 0;
    if (building.model.name == "Barn") {
      if (tractor < 0) tractor = filler->AddModel(Park(MakeTractor(&random)));
      model = tractor;
    } else {
      if (cars.size() < 5) {
        cars.push_back(filler->AddModel(
            Park(random.IsTrue(0.25) ? MakeVan(&random) : MakeCar(&random))));
      }
      model = cars[random.GetInt(0, static_cast<int>(cars.size()) - 1)];
    }
    const Vector2d to_front(0.5 * building.size.x() - 0.5 * kCarLength,
                            site.vehicle * (0.5 * building.size.y() + 1.5));
    const Vector2d place =
        site.place + Eigen::Rotation2Dd(site.heading) * to_front;
    const double turn = random.IsTrue(0.4) ? M_PI : 0.0;
    filler->Add(model, filler->GetGround(place),
                site.heading + turn + random.Get(-0.06, 0.06));
  }
}

void Landscape::AddPowerLine(WorldFiller* filler) const {
  const int mast = filler->AddModel(MakeMast());
  for (size_t i = 0; i < masts_.size(); ++i) {
    const Vector3d foot = filler->GetGround(masts_[i]);
    filler->KeepFree(masts_[i], 1.0);
    filler->Add(mast, foot, settings_.line_heading);
    if (i + 1 == masts_.size()) break;
    const Vector3d next = filler->GetGround(masts_[i + 1]);
    const Vector3d way((masts_[i + 1] - masts_[i]).norm(), 0.0,
                       next.z() - foot.z());
    const double sag = GetSag(masts_[i], masts_[i + 1]);
    filler->Add(filler->AddModel(MakeCables(way, sag)),
                foot - kCableHeight * Vector3d::UnitZ(),
                settings_.line_heading);
  }
}

void Landscape::AddBorders(const std::string& again,
                           WorldFiller* filler) const {
  WorldRandom random(seed_, "borders" + again);
  const AlignedBox2d region = Grow(settings_.details, 20.0);
  const int fences[] = {filler->AddModel(MakeFence(false)),
                        filler->AddModel(MakeFence(true))};
  const auto bushes = filler->AddModels(4, "Bush", seed_, MakeBush, "bush");
  for (const Parcels::Border& border : parcels_.GetBorders()) {
    const double kind = random.Get(0.0, 1.0);
    const double length = (border.to - border.from).norm();
    const Vector2d ahead = (border.to - border.from) / length;
    const double heading = GetHeadingOf(ahead);
    const bool is_fence = kind < 0.25, is_hedge = !is_fence && kind < 0.36;
    if (!is_fence && !is_hedge) continue;
    const double step = is_fence ? kFenceLength : 1.15;
    const double radius = is_fence ? 0.5 * kFenceLength + 0.1 : 0.55;
    const int count = static_cast<int>((length - 0.6) / step);
    for (int i = 0; i < count; ++i) {
      const Vector2d place = border.from + (0.3 + (i + 0.5) * step) * ahead;
      if (!region.contains(place) || !IsFree(place, radius, *filler)) continue;
      if (is_fence) {
        filler->Add(fences[i % 2],
                    filler->GetGround(place - 0.5 * step * ahead),
                    filler->GetSlope(place, heading, step));
        filler->KeepFree(place, 1.3);
      } else {
        const int model = bushes[random.GetInt(0, 3)];
        const double turn = random.Get(0.0, 2.0 * M_PI);
        filler->Add(model, filler->GetGround(place), turn,
                    random.Get(0.85, 1.15));
        filler->KeepFree(place, 0.5);
      }
    }
  }
}

void Landscape::AddStraw(const std::string& again, WorldFiller* filler) const {
  WorldRandom random(seed_, "straw" + again);
  const int model = filler->AddModel(MakeStrawbale());
  const AlignedBox2d region = Grow(settings_.details, 10.0);
  for (int i = static_cast<int>(region.sizes().prod() / 6000.0); i > 0; --i) {
    Vector2d middle;
    middle.x() = random.Get(region.min().x(), region.max().x());
    middle.y() = random.Get(region.min().y(), region.max().y());
    double to_border = 0.0;
    if (parcels_.GetKind(middle, &to_border) != Parcels::kMeadow) continue;
    for (int k = random.GetInt(4, 9); k > 0; --k) {
      const double angle = random.Get(-M_PI, M_PI);
      const Vector2d place =
          middle + random.Get(0.0, 18.0) * GetHeading(angle).head<2>();
      const double turn = parcels_.GetHeading() + random.Get(-0.2, 0.2);
      parcels_.GetKind(place, &to_border);
      if (to_border < 2.0 || !IsFree(place, 1.5, *filler)) continue;
      filler->KeepFree(place, 1.5);
      filler->Add(model, filler->GetGround(place),
                  filler->GetSlope(place, turn, 1.3));
    }
  }
}

void Landscape::AddTrees(const std::string& again, WorldFiller* filler) const {
  if (settings_.trees <= 0.0 && settings_.woods <= 0.0) return;
  constexpr int kMostTries = 40;
  const auto conifers =
      filler->AddModels(3, "Tree", seed_, MakeConifer, "conifer");
  const auto broadleaves =
      filler->AddModels(4, "Tree", seed_, MakeBroadleaf, "broadleaf");
  const WorldNoise woods(seed_, "woods"), mixture(seed_, "mixture");
  WorldRandom random(seed_, "trees" + again);
  const auto add = [&](const Vector2d& place) {
    const bool is_conifer = mixture.GetRough(place.x() / 30.0, place.y() / 30.0,
                                             2) > random.Get(0.0, 0.6);
    const std::vector<int>& models = is_conifer ? conifers : broadleaves;
    const int model =
        models[random.GetInt(0, static_cast<int>(models.size()) - 1)];
    const double heading = random.Get(0.0, 2.0 * M_PI);
    filler->KeepFree(place, 1.8);
    filler->Add(model, filler->GetGround(place), heading, random.Get(0.8, 1.2));
  };

  // Crowns do not hang over the road
  const auto is_free = [&](const Vector2d& place, double radius) {
    return road_.GetDistance(place) > kHalfRoad + 4.0 &&
           IsFree(place, radius, *filler);
  };

  // On meadows and between the fields, many of them in groups
  const AlignedBox2d land = Grow(settings_.area, settings_.margin - 3.0);
  const int count =
      static_cast<int>(settings_.trees * land.sizes().prod() / 1e4);
  for (int i = 0; i < count; ++i) {
    for (int attempt = 0; attempt < kMostTries; ++attempt) {
      Vector2d place;
      place.x() = random.Get(land.min().x(), land.max().x());
      place.y() = random.Get(land.min().y(), land.max().y());
      const double chance =
          0.08 +
          RiseBetween(-0.1, 0.5,
                      woods.GetRough(place.x() / 45.0, place.y() / 45.0, 2));
      if (!random.IsTrue(chance)) continue;
      double to_border = 0.0;
      if (parcels_.GetKind(place, &to_border) != Parcels::kMeadow &&
          to_border > 1.0)
        continue;
      if (GetDistanceToLine(place) < 5.0 || !is_free(place, 1.8)) continue;
      add(place);
      break;
    }
  }

  const auto fill = [&](double step, const auto& is_wood) {
    for (double north = land.min().x(); north < land.max().x(); north += step) {
      for (double east = land.min().y(); east < land.max().y(); east += step) {
        Vector2d place(north, east);
        place.x() += random.Get(0.0, 0.5 * step);
        place.y() += random.Get(0.0, 0.5 * step);
        if (is_wood(place) && land.contains(place) &&
            GetDistanceToLine(place) > 4.0 && is_free(place, 1.2))
          add(place);
      }
    }
  };
  if (settings_.woods > 0.0) {
    fill(8.0, [&](const Vector2d& place) {
      double to_border = 0.0;
      return parcels_.GetKind(place, &to_border) == Parcels::kWood &&
             to_border > 3.0;
    });
  }
  // Around everything there is a forest, so that nobody sees the end
  const double step = settings_.edge_trees;
  const AlignedBox2d open = Grow(land, -2.5 * step);
  fill(step, [&](const Vector2d& place) { return !open.contains(place); });
}

void Landscape::AddThings(int attempt, WorldFiller* filler) const {
  const std::string again = attempt > 0 ? " " + std::to_string(attempt) : "";
  AddFarms(filler);
  AddPowerLine(filler);
  AddBorders(again, filler);
  AddStraw(again, filler);
  AddTrees(again, filler);
}

}  // namespace projectairsim
}  // namespace microsoft
