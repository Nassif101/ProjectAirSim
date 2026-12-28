// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_NOISE_MODEL_UTILS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_NOISE_MODEL_UTILS_HPP_

#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

using RealT = double;

// The random numbers for the errors of one sensor. The same seed always gives a
// sensor the same errors, but not two sensors: `sensor_path` is the full name
// of the sensor, with its robot and scene.
class SensorNoise {
 public:
  void Seed(const std::string& sensor_path, uint32_t seed) {
    std::vector<uint32_t> seeds(sensor_path.begin(), sensor_path.end());
    seeds.push_back(seed);
    std::seed_seq sequence(seeds.begin(), seeds.end());
    random_.seed(sequence);
    normal_.reset();
  }

  // Normally distributed with a standard deviation of 1
  float Next() { return normal_(random_); }

  Vector3 NextVector() {
    const float x = Next();
    const float y = Next();
    const float z = Next();
    return Vector3(x, y, z);
  }

  // Anywhere between -1 and 1, equally likely
  float NextUniform() { return uniform_(random_); }

 private:
  std::mt19937 random_;
  std::normal_distribution<float> normal_;
  std::uniform_real_distribution<float> uniform_{-1.0f, 1.0f};
};

template <typename TReturn, typename TDistribution, unsigned int Seed = 42>
class RandomGenerator {
 public:
  // for uniform distribution supply min and max (inclusive)
  // for gaussian distribution supply mean and sigma
  template <typename... DistArgs>
  explicit RandomGenerator(DistArgs... dist_args)
      : dist_(dist_args...), rand_(Seed) {}

  void seed(int val) { rand_.seed(val); }

  TReturn next() { return static_cast<TReturn>(dist_(rand_)); }

  void reset() {
    rand_.seed(Seed);
    dist_.reset();
  }

 private:
  TDistribution dist_;
  std::mt19937 rand_;
};

typedef RandomGenerator<RealT, std::normal_distribution<double>, 1>
    RandomGeneratorGaussianXT;
typedef RandomGenerator<RealT, std::normal_distribution<double>, 2>
    RandomGeneratorGaussianYT;
typedef RandomGenerator<RealT, std::normal_distribution<double>, 3>
    RandomGeneratorGaussianZT;
typedef RandomGenerator<float, std::normal_distribution<float>>
    RandomGeneratorGaussianF;

class RandomVectorGaussianR {
 public:
  RandomVectorGaussianR() {}
  RandomVectorGaussianR(RealT mean, RealT stddev)
      : rx_(mean, stddev), ry_(mean, stddev), rz_(mean, stddev) {}
  RandomVectorGaussianR(const Vector3& mean, const Vector3& stddev)
      : rx_(mean.x(), stddev.x()),
        ry_(mean.y(), stddev.y()),
        rz_(mean.z(), stddev.z()) {}

  void reset() {
    rx_.reset();
    ry_.reset();
    rz_.reset();
  }

  Vector3 next() { return Vector3(rx_.next(), ry_.next(), rz_.next()); }

 private:
  RandomGeneratorGaussianXT rx_;
  RandomGeneratorGaussianYT ry_;
  RandomGeneratorGaussianZT rz_;
};

class GaussianMarkov {
 public:
  GaussianMarkov() {}
  GaussianMarkov(float tau, float sigma,
                 float initial_output = 0)  // in seconds
  {
    Initialize(tau, sigma, initial_output);
  }
  void Initialize(float tau, float sigma,
                  float initial_output = 0)  // in seconds
  {
    tau_ = tau;
    sigma_ = sigma;
    rand_ = RandomGeneratorGaussianF(0.0f, 1.0f);

    if (std::isnan(initial_output))
      initial_output_ = getNextRandom() * sigma_;
    else
      initial_output_ = initial_output;

    Reset();
  }

  void Reset() {
    output_ = initial_output_;
    rand_.reset();
  }

  void Update(TimeSec dt) { Update(dt, getNextRandom()); }

  // With a random number (standard deviation 1) from elsewhere
  void Update(TimeSec dt, float random) {
    /*
    Ref:
        A Comparison between Different Error Modeling of MEMS Applied to GPS/INS
    Integrated Systems Quinchia, sec 3.2,
    https://www.ncbi.nlm.nih.gov/pmc/articles/PMC3812568/

        A Study of the Effects of Stochastic Inertial Sensor Errors in
    Dead-Reckoning Navigation John H Wall, 2007, eq 2.5, pg 13,
    http://etd.auburn.edu/handle/10415/945
    */

    double alpha = exp(-dt / tau_);
    // This share of new noise keeps the standard deviation at sigma_ for any dt
    output_ = static_cast<float>(alpha * output_ +
                                 sqrt(1 - alpha * alpha) * random * sigma_);
  }

  float getNextRandom() { return rand_.next(); }

  float getOutput() const { return output_; }

 private:
  RandomGeneratorGaussianF rand_;
  float tau_, sigma_;
  float output_, initial_output_;
  TimeNano last_time_;  // TODO this seems to not be used
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_NOISE_MODEL_UTILS_HPP_
