// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "core_sim/sensors/gps.hpp"

#include <cmath>
#include <deque>
#include <string>
#include <vector>

#include "constant.hpp"
#include "core_sim/error.hpp"
#include "core_sim/first_order_filter.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/message/gps_message.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"
#include "core_sim/topic.hpp"
#include "json.hpp"
#include "sensor_impl.hpp"
#include "sky_view.hpp"

namespace microsoft {
namespace projectairsim {
using json = nlohmann::json;

class Gps::Loader {
 public:
  explicit Loader(Gps::Impl& impl);

  void Load(const json& json);

 private:
  void LoadGpsSettings(const json& json);

  Gps::Impl& impl_;
};

enum NavSatStatusType : char {
  STATUS_NO_FIX = 80,   // unable to fix position
  STATUS_FIX = 0,       // unaugmented fix
  STATUS_SBAS_FIX = 1,  // with satellite-based augmentation
  STATUS_GBAS_FIX = 2   // with ground-based augmentation
};

enum NavSatStatusServiceType : unsigned short int {
  SERVICE_GPS = 1,
  SERVICE_GLONASS = 2,
  SERVICE_COMPASS = 4,  // includes BeiDou.
  SERVICE_GALILEO = 8
};

struct NavSatStatus {
  NavSatStatusType status;
  NavSatStatusServiceType service;
};

enum PositionCovarianceType : unsigned char {
  COVARIANCE_TYPE_UNKNOWN = 0,
  COVARIANCE_TYPE_APPROXIMATED = 1,
  COVARIANCE_TYPE_DIAGONAL_KNOWN = 2,
  COVARIANCE_TYPE_KNOWN = 3
};

enum GnssFixType : unsigned char {
  GNSS_FIX_NO_FIX = 0,
  GNSS_FIX_TIME_ONLY = 1,
  GNSS_FIX_2D_FIX = 2,
  GNSS_FIX_3D_FIX = 3
};

struct GpsData {
  GeoPoint geo_point;
  float eph, epv;  // GPS HDOP/VDOP horizontal/vertical dilution of position
                   // (unitless), 0-100%
  PositionCovarianceType position_cov_type =
      PositionCovarianceType::COVARIANCE_TYPE_UNKNOWN;
  Vector3 velocity;
  GnssFixType fix_type = GnssFixType::GNSS_FIX_NO_FIX;
  NavSatStatus nav_sat_status;

  TimeNano time_stamp = 0;
  TimeMilli time_utc_millis = 0;
  int satellites_used = 0;
};

// What it hears if nothing is ever in the way
const GpsReception kOpenSky{15, true};

class Gps::Impl : public SensorImpl {
 public:
  Impl(const std::string& id, bool is_enabled, const std::string& parent_link,
       const Logger& logger, const TopicManager& topic_manager,
       const std::string& parent_topic_path,
       const ServiceManager& service_manager,
       const StateManager& state_manager);

  void Load(ConfigJson config_json);

  void Initialize(const Kinematics&, const Environment&);

  void LookAt(Surroundings* surroundings, const std::string& robot);

  const GpsParams& GetGpsSettings() const;

  void OnBeginUpdate() override;

  void CreateTopics();

  void UpdateFixType(GpsData&, const TimeSec&);

  void Update(const TimeNano, const TimeNano);

  GpsMessage getOutput();

  void RegisterServiceMethod();

  void OnEndUpdate() override;

 private:
  // Where the robot really was
  struct TrueState {
    TimeNano time;
    GeoPoint geo_point;
    Vector3 place;  // in the scene
    Vector3 velocity;
  };

  size_t GetDriftValueCount() const override { return 3; }

  const TrueState& GetMeasuredState(TimeNano sim_time);

  void UpdateDrift(TimeNano sim_time);

  // Finds out how well it hears the satellites
  void LookAtSky(const TrueState& measured);

  friend class Gps::Loader;

  Gps::Loader loader_;

  GpsParams gps_settings_;

  Topic gps_topic_;

  std::vector<std::reference_wrapper<Topic>> topics_;

  struct GroundTruth {
    const Kinematics* kinematics;
    const Environment* environment;
  } ground_truth_;

  FirstOrderFilter<float> epv_filter, eph_filter;

  // As far back as the latency needs, oldest first
  std::deque<TrueState> past_;
  TimeNano next_fix_time_ = 0;

  Vector3 drift_ = Vector3::Zero();  // Slowly changing position error (NED, m)
  TimeNano last_drift_time_ = 0;

  SensorNoise noise_;

  SkyView sky_view_;
  Surroundings* surroundings_ = nullptr;
  GpsReception reception_;
  TimeNano last_look_time_ = 0;
  bool has_complained_ = false;

  GpsData fix_;     // The newest one that it has
  GpsData output_;  // The last one that it told
};

Gps::Gps() : Sensor(std::shared_ptr<SensorImpl>(nullptr)) {}

Gps::Gps(const std::string& id, bool is_enabled, const std::string& parent_link,
         const Logger& logger, const TopicManager& topic_manager,
         const std::string& parent_topic_path,
         const ServiceManager& service_manager,
         const StateManager& state_manager)
    : Sensor(std::shared_ptr<SensorImpl>(
          new Gps::Impl(id, is_enabled, parent_link, logger, topic_manager,
                        parent_topic_path, service_manager, state_manager))) {}

void Gps::Load(ConfigJson config_json) {
  return static_cast<Gps::Impl*>(pimpl.get())->Load(config_json);
}

void Gps::Initialize(const Kinematics& kinematics,
                     const Environment& environment) {
  static_cast<Gps::Impl*>(pimpl.get())->Initialize(kinematics, environment);
}

const GpsParams& Gps::GetGpsSettings() const {
  return static_cast<Gps::Impl*>(pimpl.get())->GetGpsSettings();
}

void Gps::BeginUpdate() { static_cast<Gps::Impl*>(pimpl.get())->BeginUpdate(); }

void Gps::Update(const TimeNano sim_time, const TimeNano sim_dt_nanos) {
  static_cast<Gps::Impl*>(pimpl.get())->Update(sim_time, sim_dt_nanos);
}

GpsMessage Gps::getOutput() const {
  return static_cast<Gps::Impl*>(pimpl.get())->getOutput();
}

void Gps::EndUpdate() { static_cast<Gps::Impl*>(pimpl.get())->EndUpdate(); }

bool Gps::LooksAround() const { return GetGpsSettings().needs_open_sky; }

void Gps::LookAt(Surroundings* surroundings, const std::string& robot) {
  static_cast<Gps::Impl*>(pimpl.get())->LookAt(surroundings, robot);
}

Gps::Impl::Impl(const std::string& id, bool is_enabled,
                const std::string& parent_link, const Logger& logger,
                const TopicManager& topic_manager,
                const std::string& parent_topic_path,
                const ServiceManager& service_manager,
                const StateManager& state_manager)
    : SensorImpl(SensorType::kGps, id, is_enabled, parent_link,
                 Constant::Component::gps, logger, topic_manager,
                 parent_topic_path, service_manager, state_manager),
      loader_(*this) {
  SetTopicPath();
  CreateTopics();
}

void Gps::Impl::Load(ConfigJson config_json) {
  json json = config_json;
  loader_.Load(json);
}

void Gps::Impl::Initialize(const Kinematics& kinematics,
                           const Environment& environment) {
  this->ground_truth_.kinematics = &kinematics;
  this->ground_truth_.environment = &environment;

  epv_filter.Initialize(gps_settings_.epv_time_constant,
                        gps_settings_.epv_final, gps_settings_.epv_initial);
  eph_filter.Initialize(gps_settings_.eph_time_constant,
                        gps_settings_.eph_final, gps_settings_.eph_initial);
  epv_filter.Reset();  // (re)set input_ & output_ for the filter
  eph_filter.Reset();

  past_.clear();
  next_fix_time_ = 0;

  noise_.Seed(topic_path_, gps_settings_.noise_seed);

  // It has been drifting since long before the start.
  drift_ = Vector3(gps_settings_.horizontal_drift_sigma,
                   gps_settings_.horizontal_drift_sigma,
                   gps_settings_.vertical_drift_sigma)
               .cwiseProduct(noise_.NextVector());
  last_drift_time_ = 0;

  reception_ = kOpenSky;
  last_look_time_ = 0;
}

void Gps::Impl::LookAt(Surroundings* surroundings, const std::string& robot) {
  sky_view_ = SkyView(robot, gps_settings_.hidden_objects);
  surroundings_ = surroundings;
}

void Gps::Impl::CreateTopics() {
  gps_topic_ =
      Topic("gps", topic_path_, TopicType::kPublished, 100, MessageType::kGps);
  topics_.push_back(gps_topic_);
}

const GpsParams& Gps::Impl::GetGpsSettings() const { return gps_settings_; }

void Gps::Impl::OnBeginUpdate() {
  for (const auto& topic_ref : topics_) {
    topic_manager_.RegisterTopic(topic_ref.get());
  }

  RegisterServiceMethod();
}

void Gps::Impl::Update(const TimeNano sim_time, const TimeNano sim_dt_nanos) {
  std::lock_guard<std::mutex> lock(update_lock_);
  UpdateFault(sim_time);

  const TrueState& measured = GetMeasuredState(sim_time);
  const bool is_first = next_fix_time_ == 0;
  const bool is_time_for_fix = sim_time >= next_fix_time_;
  if (is_time_for_fix && gps_settings_.needs_open_sky) LookAtSky(measured);

  //! Apply filter order filter for HDOP & VDOP & update GPS fix type
  UpdateFixType(fix_, sim_dt_nanos / 1.0e9);

  //! Keep the last fix until it is time for a new one
  if (!is_time_for_fix) return;
  const TimeNano period =
      gps_settings_.update_frequency > 0.0f
          ? static_cast<TimeNano>(1.0e9 / gps_settings_.update_frequency)
          : 0;
  next_fix_time_ += period;
  if (next_fix_time_ <= sim_time) next_fix_time_ = sim_time + period;

  UpdateDrift(sim_time);
  const Vector3 stretch = reception_.stretch.cast<float>();
  const Vector3 noise = Vector3(gps_settings_.horizontal_noise_sigma,
                                gps_settings_.horizontal_noise_sigma,
                                gps_settings_.vertical_noise_sigma)
                            .cwiseProduct(noise_.NextVector());
  const Vector3 position_error = GetDriftVector(0, sim_time) +
                                 stretch.cwiseProduct(drift_ + noise) +
                                 reception_.error.cast<float>();
  const Vector3 velocity_error = gps_settings_.velocity_noise_sigma *
                                 stretch.cwiseProduct(noise_.NextVector());

  fix_.time_stamp = sim_time;
  fix_.time_utc_millis =
      static_cast<uint64_t>(measured.time / 1.0e6);  // nanoseconds to millisec
  fix_.satellites_used = reception_.satellites;
  // Without enough satellites, it keeps telling the last position that it knew.
  // At first, that is the place where it was switched on.
  if (reception_.has_fix || is_first) {
    fix_.geo_point = EarthUtils::NedToGeodetic(
        position_error, HomeGeoPoint(measured.geo_point));
    fix_.velocity = measured.velocity + velocity_error;
  }

  if (!Tell(fix_, &output_)) return;
  // A frozen receiver still tells the right time
  output_.time_utc_millis = fix_.time_utc_millis;

  //! Prepare GPS sensor msg to publish
  GpsMessage gps_msg(output_.time_stamp, output_.time_utc_millis,
                     output_.geo_point.latitude, output_.geo_point.longitude,
                     output_.geo_point.altitude, output_.epv, output_.eph,
                     output_.position_cov_type, output_.fix_type,
                     output_.velocity, output_.satellites_used);

  //! Publish GPS sensor output msg
  topic_manager_.PublishTopic(gps_topic_, (Message&)gps_msg);
}

// The state from `update_latency` ago, or the oldest one there is.
const Gps::Impl::TrueState& Gps::Impl::GetMeasuredState(TimeNano sim_time) {
  past_.push_back({sim_time, ground_truth_.environment->env_info.geo_point,
                   ground_truth_.kinematics->pose.position,
                   ground_truth_.kinematics->twist.linear});
  const TimeNano measured_time =
      sim_time - std::llround(gps_settings_.update_latency * 1.0e6) * 1000;
  while (past_.size() > 1 && past_[1].time <= measured_time) past_.pop_front();
  return past_.front();
}

void Gps::Impl::UpdateDrift(TimeNano sim_time) {
  const TimeSec dt = (sim_time - last_drift_time_) / 1.0e9;
  last_drift_time_ = sim_time;

  const auto keep = [dt](float time_constant) {
    return static_cast<float>(std::exp(-dt / time_constant));
  };
  const auto add = [dt](float sigma, float time_constant) {
    return static_cast<float>(
        sigma * std::sqrt(-std::expm1(-2.0 * dt / time_constant)));
  };
  const auto& settings = gps_settings_;
  const float level = settings.horizontal_drift_time_constant;
  const float down = settings.vertical_drift_time_constant;
  drift_ = Vector3(keep(level), keep(level), keep(down)).cwiseProduct(drift_) +
           Vector3(add(settings.horizontal_drift_sigma, level),
                   add(settings.horizontal_drift_sigma, level),
                   add(settings.vertical_drift_sigma, down))
               .cwiseProduct(noise_.NextVector());
}

void Gps::Impl::LookAtSky(const TrueState& measured) {
  if (surroundings_ == nullptr) {
    if (!has_complained_) {
      logger_.LogError(name_,
                       "[%s] '%s' does not work in this program yet, so this "
                       "GPS always has an open sky.",
                       id_.c_str(), Constant::Config::needs_open_sky);
      has_complained_ = true;
    }
    return;
  }
  // The satellites hardly move, and neither does the robot in this time
  constexpr double kPause = 0.1;        // s
  constexpr double kTimeToAdapt = 1.0;  // s, a GPS smooths what it hears
  const double pause = (measured.time - last_look_time_) * 1e-9;
  const bool is_first = last_look_time_ == 0;
  if (!is_first && pause < kPause) return;
  last_look_time_ = measured.time;

  // Another seed also stands for another time of the day
  constexpr double kHour = 3600.0;  // s
  const double time =
      measured.time * 1e-9 + kHour * (gps_settings_.noise_seed % 1000);
  GpsReception now = sky_view_.Look(
      measured.geo_point, time, measured.place.cast<double>(), surroundings_);
  if (now.has_fix && reception_.has_fix && !is_first) {
    const double share = 1.0 - std::exp(-pause / kTimeToAdapt);
    now.stretch =
        reception_.stretch + share * (now.stretch - reception_.stretch);
    now.error = reception_.error + share * (now.error - reception_.error);
  }
  reception_ = now;
}

void Gps::Impl::UpdateFixType(GpsData& gps_data, const TimeSec& dt) {
  if (!reception_.has_fix) {
    // It has to find its position again
    epv_filter.Reset();
    eph_filter.Reset();
  }
  // Update eph & epv using first order filter
  epv_filter.UpdateOutput(dt);
  eph_filter.UpdateOutput(dt);

  // Determine GPS fix type. Beside walls the position gets worse, but it is
  // still one.
  const float eph = eph_filter.GetOutput();
  gps_data.fix_type =
      eph <= gps_settings_.eph_min_3d   ? GnssFixType::GNSS_FIX_3D_FIX
      : eph <= gps_settings_.eph_min_2d ? GnssFixType::GNSS_FIX_2D_FIX
                                        : GnssFixType::GNSS_FIX_NO_FIX;

  const Eigen::Vector3d& stretch = reception_.stretch;
  gps_data.epv = epv_filter.GetOutput() * static_cast<float>(stretch.z());
  gps_data.eph = eph * static_cast<float>(
                           std::sqrt(0.5 * stretch.head<2>().squaredNorm()));
}

GpsMessage Gps::Impl::getOutput() {
  return GpsMessage(output_.time_stamp, output_.time_utc_millis,
                    output_.geo_point.latitude, output_.geo_point.longitude,
                    output_.geo_point.altitude, output_.epv, output_.eph,
                    output_.position_cov_type, output_.fix_type,
                    output_.velocity, output_.satellites_used);
}

void Gps::Impl::RegisterServiceMethod() {
  //! Create a callable for "getOutput" & register as a service method
  //! Note: The service method endpoint is same as the topic name
  auto unique_method_name = topic_path_ + "/" + "gps";
  auto get_gps_data = ServiceMethod(unique_method_name, {""});
  auto get_gps_data_handler =
      get_gps_data.CreateMethodHandler(&Gps::Impl::getOutput, *this);
  service_manager_.RegisterMethod(get_gps_data, get_gps_data_handler);
}

void Gps::Impl::OnEndUpdate() {
  for (const auto& topic : topics_) {
    topic_manager_.UnregisterTopic(topic);
  }
}

Gps::Loader::Loader(Gps::Impl& impl) : impl_(impl) {}

void Gps::Loader::Load(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'GPS_settings'.",
                           impl_.id_.c_str());
  LoadGpsSettings(json);

  impl_.is_loaded_ = true;

  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'GPS_settings' loaded.",
                           impl_.id_.c_str());
}

void Gps::Loader::LoadGpsSettings(const json& json) {
  impl_.gps_settings_.eph_time_constant =
      JsonUtils::GetNumber<float>(json, Constant::Config::eph_time_constant,
                           impl_.gps_settings_.eph_time_constant);
  impl_.gps_settings_.epv_time_constant =
      JsonUtils::GetNumber<float>(json, Constant::Config::epv_time_constant,
                           impl_.gps_settings_.epv_time_constant);

  impl_.gps_settings_.eph_initial = JsonUtils::GetNumber<float>(
      json, Constant::Config::eph_initial, impl_.gps_settings_.eph_initial);

  impl_.gps_settings_.epv_initial = JsonUtils::GetNumber<float>(
      json, Constant::Config::epv_initial, impl_.gps_settings_.epv_initial);

  impl_.gps_settings_.eph_final = JsonUtils::GetNumber<float>(
      json, Constant::Config::eph_final, impl_.gps_settings_.eph_final);

  impl_.gps_settings_.epv_final = JsonUtils::GetNumber<float>(
      json, Constant::Config::epv_final, impl_.gps_settings_.epv_final);

  impl_.gps_settings_.eph_min_3d = JsonUtils::GetNumber<float>(
      json, Constant::Config::eph_min_3d, impl_.gps_settings_.eph_min_3d);

  impl_.gps_settings_.eph_min_2d = JsonUtils::GetNumber<float>(
      json, Constant::Config::eph_min_2d, impl_.gps_settings_.eph_min_2d);

  auto load_positive = [&json](const char* key, float& setting) {
    setting = JsonUtils::GetNumber<float>(json, key, setting);
    if (setting < 0.0f) {
      throw Error(std::string("GPS '") + key + "' must not be negative.");
    }
  };
  auto& settings = impl_.gps_settings_;
  settings.needs_open_sky = JsonUtils::GetBoolean(
      json, Constant::Config::needs_open_sky, settings.needs_open_sky);
  load_positive(Constant::Config::update_frequency, settings.update_frequency);
  load_positive(Constant::Config::update_latency, settings.update_latency);
  load_positive(Constant::Config::horizontal_noise_sigma,
                settings.horizontal_noise_sigma);
  load_positive(Constant::Config::vertical_noise_sigma,
                settings.vertical_noise_sigma);
  load_positive(Constant::Config::velocity_noise_sigma,
                settings.velocity_noise_sigma);
  load_positive(Constant::Config::horizontal_drift_sigma,
                settings.horizontal_drift_sigma);
  load_positive(Constant::Config::vertical_drift_sigma,
                settings.vertical_drift_sigma);
  load_positive(Constant::Config::horizontal_drift_time_constant,
                settings.horizontal_drift_time_constant);
  load_positive(Constant::Config::vertical_drift_time_constant,
                settings.vertical_drift_time_constant);
  if (settings.horizontal_drift_time_constant == 0.0f ||
      settings.vertical_drift_time_constant == 0.0f) {
    throw Error("GPS drift time constants must be above zero.");
  }
  settings.noise_seed = JsonUtils::GetNumber<uint32_t>(
      json, Constant::Config::noise_seed, settings.noise_seed);
  settings.hidden_objects =
      JsonUtils::GetStrings(json, Constant::Config::hidden_objects);

  impl_.logger_.LogVerbose(impl_.name_, "Loaded GPS settings");
}

}  // namespace projectairsim
}  // namespace microsoft
