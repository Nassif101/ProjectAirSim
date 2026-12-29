// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/rays/surroundings.hpp"

#include <algorithm>
#include <mutex>
#include <utility>

#include "workers.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr int kRaysPerPart = 64;

}  // namespace

class Surroundings::Impl {
 public:
  std::mutex mutex;
  std::vector<std::shared_ptr<RayTarget>> targets;
  Workers workers;
};

Surroundings::Surroundings(std::shared_ptr<SegmentationIds> ids)
    : things_(std::move(ids)), impl_(std::make_unique<Impl>()) {}

Surroundings::~Surroundings() {}

void Surroundings::Add(std::shared_ptr<RayTarget> target) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->targets.push_back(std::move(target));
}

bool Surroundings::IsEmpty() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->targets.empty();
}

std::vector<RayHit> Surroundings::Look(const std::vector<Ray>& rays,
                                       HiddenThings* hidden) {
  std::vector<RayHit> hits(rays.size());
  if (rays.empty()) return hits;
  std::lock_guard<std::mutex> lock(impl_->mutex);

  Eigen::AlignedBox3d region;
  for (const Ray& ray : rays)
    region.extend(ray.from).extend(ray.from + ray.farthest * ray.direction);
  for (const auto& target : impl_->targets) target->Prepare(region);
  hidden->Update(things_);

  const int count = static_cast<int>(rays.size());
  const int parts = (count + kRaysPerPart - 1) / kRaysPerPart;
  impl_->workers.Run(parts, [&](int part) {
    const int end = std::min(count, (part + 1) * kRaysPerPart);
    for (int i = part * kRaysPerPart; i < end; ++i) {
      hits[i].distance = rays[i].farthest;
      for (const auto& target : impl_->targets)
        target->Find(rays[i], *hidden, &hits[i]);
    }
  });
  return hits;
}

}  // namespace projectairsim
}  // namespace microsoft
