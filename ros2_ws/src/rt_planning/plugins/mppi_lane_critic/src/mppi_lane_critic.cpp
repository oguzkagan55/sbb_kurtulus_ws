// MPPI serit-takip kritigi implementasyonu (NAV2_AUTONOMY_PLAN Feature 4).
#include "rt_planning/mppi_lane_critic.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <type_traits>
#include <utility>

#include "pluginlib/class_list_macros.hpp"
#include "rt_planning/lane_model.hpp"
#include "tf2/utils.hpp"
#include "xtensor/xmath.hpp"

namespace mppi::critics
{

void LaneKeepingCritic::initialize()
{
  auto node = parent_.lock();
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(lateral_weight_, "lateral_weight", 5.0f);
  getParam(heading_weight_, "heading_weight", 3.0f);
  getParam(lane_timeout_sec_, "lane_timeout_sec", 0.5);
  int power_param = 1;
  getParam(power_param, "power", 1);
  power_ = static_cast<unsigned int>(power_param);
  getParam(route_match_max_distance_, "route_match_max_distance", 2.25f);
  getParam(
    route_match_max_heading_error_, "route_match_max_heading_error", 0.52f);
  getParam(
    route_curvature_check_distance_, "route_curvature_check_distance", 2.0f);
  getParam(linear_fit_weight_scale_, "linear_fit_weight_scale", 0.5f);
  getParam(min_model_confidence_, "min_model_confidence", 0.25f);
  getParam(max_model_extrapolation_, "max_model_extrapolation", 1.5f);
  getParam(prefer_right_lane_, "prefer_right_lane", true);
  // Varsayilan 0.0f: serit tercihi intrinsik olarak KAPALI, bkz. mppi_lane_critic.hpp yorumu -
  // yaml'da override edilmezse bile araç kendiliginden serit degistirmemeli.
  getParam(lane_preference_weight_, "lane_preference_weight", 0.0f);

  lane_sub_ = node->create_subscription<rt_msgs::msg::LaneInfo>(
      "/perception/lane", rclcpp::SensorDataQoS(),
      std::bind(&LaneKeepingCritic::laneCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_,
              "LaneKeepingCritic baslatildi (lateral_weight=%.2f, "
              "heading_weight=%.2f, power=%u, route_match=%.2f m/%.2f rad, "
              "min_confidence=%.2f)",
              lateral_weight_, heading_weight_, power_,
              route_match_max_distance_, route_match_max_heading_error_,
              min_model_confidence_);
}

void LaneKeepingCritic::laneCallback(
  const rt_msgs::msg::LaneInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  lane_valid_ = msg->valid;
  center_offset_ = msg->center_offset;
  heading_error_ = msg->heading_error;
  curvature_ = msg->curvature;
  reference_distance_ = msg->reference_distance;
  fit_degree_ = msg->fit_degree;
  sample_count_ = msg->sample_count;
  observed_min_distance_ = msg->observed_min_distance;
  observed_max_distance_ = msg->observed_max_distance;
  model_confidence_ = msg->model_confidence;
  right_lane_offset_ = msg->right_lane_offset;
  right_lane_valid_ = msg->right_lane_valid;
  left_lane_offset_ = msg->left_lane_offset;
  left_lane_valid_ = msg->left_lane_valid;
  auto node = parent_.lock();
  if (node) {
    const rclcpp::Time sensor_stamp(
      msg->header.stamp, node->get_clock()->get_clock_type());
    last_lane_stamp_ = sensor_stamp.nanoseconds() > 0 ? sensor_stamp : node->now();
  }
}

void LaneKeepingCritic::score(mppi::CriticData & data)
{
  if (!enabled_) {
    return;
  }

  float center_offset = 0.0f;
  float heading_error = 0.0f;
  float curvature = 0.0f;
  float reference_distance = 0.0f;
  unsigned int fit_degree = 0U;
  unsigned int sample_count = 0U;
  float observed_min_distance = 0.0f;
  float observed_max_distance = 0.0f;
  float model_confidence = 0.0f;
  float right_lane_offset = 0.0f;
  bool right_lane_valid = false;
  float left_lane_offset = 0.0f;
  bool left_lane_valid = false;
  bool fresh = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto node = parent_.lock();
    if (lane_valid_ && node) {
      const double age = (node->now() - last_lane_stamp_).seconds();
      fresh = age >= 0.0 && age <= lane_timeout_sec_;
    }
    center_offset = center_offset_;
    heading_error = heading_error_;
    curvature = curvature_;
    reference_distance = reference_distance_;
    fit_degree = static_cast<unsigned int>(fit_degree_);
    sample_count = static_cast<unsigned int>(sample_count_);
    observed_min_distance = observed_min_distance_;
    observed_max_distance = observed_max_distance_;
    model_confidence = model_confidence_;
    right_lane_offset = right_lane_offset_;
    right_lane_valid = right_lane_valid_;
    left_lane_offset = left_lane_offset_;
    left_lane_valid = left_lane_valid_;
  }

  // Serit verisi yoksa/bayatsa bu kritik sessizce devre disi kalir - digerleri
  // (PathAlign, PathAngle vb.) global rota takibini surdurur, arac aniden
  // durmaz.
  const float model_weight_scale = lane_model::modelWeightScale(
    fit_degree, model_confidence, linear_fit_weight_scale_);
  const bool observed_range_valid =
    std::isfinite(observed_min_distance) &&
    std::isfinite(observed_max_distance) &&
    observed_max_distance >= observed_min_distance;
  if (!fresh || sample_count < 2U ||
    model_confidence < min_model_confidence_ ||
    model_weight_scale <= 0.0f || !observed_range_valid)
  {
    return;
  }

  const float x0 = static_cast<float>(data.state.pose.pose.position.x);
  const float y0 = static_cast<float>(data.state.pose.pose.position.y);
  const float yaw0 =
    static_cast<float>(tf2::getYaw(data.state.pose.pose.orientation));
  const float cos_yaw0 = std::cos(yaw0);
  const float sin_yaw0 = std::sin(yaw0);

  const lane_model::LaneModel measured_model{
    center_offset, heading_error, curvature, reference_distance};
  const float alignment_distance = std::clamp(
    reference_distance, observed_min_distance, observed_max_distance);
  const auto route_reference = lane_model::routeReference(
    data.path.x, data.path.y, data.path.yaws, x0, y0, yaw0, alignment_distance);
  auto node = parent_.lock();
  if (!route_reference) {
    if (node) {
      RCLCPP_DEBUG_THROTTLE(
        logger_, *node->get_clock(), 2000,
        "Şerit kritiği kapatıldı: %.2f m ileride rota referansı yok.",
        alignment_distance);
    }
    return;
  }

  std::optional<lane_model::RouteReference> future_route_reference;
  if (route_curvature_check_distance_ > 0.0f) {
    future_route_reference = lane_model::routeReference(
      data.path.x, data.path.y, data.path.yaws, x0, y0, yaw0,
      alignment_distance + route_curvature_check_distance_);
  }
  const auto alignment = lane_model::alignToRoute(
    measured_model, *route_reference, future_route_reference,
    route_match_max_distance_, route_match_max_heading_error_);
  if (node) {
    const float measured_lateral = lane_model::lateralTargetAt(
      route_reference->longitudinal, measured_model);
    const float measured_heading = lane_model::headingTargetAt(
      route_reference->longitudinal, measured_model);
    RCLCPP_INFO_THROTTLE(
      logger_, *node->get_clock(), 2000,
      "LaneKeepingCritic diag: pose=(%.2f,%.2f,%.2f) "
      "lane=(y=%.2f,yaw=%.2f,k=%.3f,ref=%.2f) "
      "fit=(d=%u,n=%u,c=%.2f,obs=%.2f..%.2f) "
      "route=(x=%.2f,y=%.2f,yaw=%.2f) shift=%.2f valid=%d sanitized=%d",
      x0, y0, yaw0, measured_lateral, measured_heading, curvature,
      reference_distance, fit_degree, sample_count, model_confidence,
      observed_min_distance, observed_max_distance, route_reference->longitudinal,
      route_reference->lateral, route_reference->heading,
      alignment.lateral_shift, alignment.valid, alignment.curvature_sanitized);
  }
  if (!alignment.valid) {
    if (node) {
      RCLCPP_DEBUG_THROTTLE(
        logger_, *node->get_clock(), 2000,
        "Şerit kritiği rota çatışmasında kapatıldı: yanal=%.2f m, "
        "başlık=%.2f rad, ileri başlık=%.2f rad.",
        alignment.lateral_distance, alignment.heading_difference,
        alignment.future_heading_difference);
    }
    return;
  }
  if (alignment.curvature_sanitized && node) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node->get_clock(), 2000,
      "Şerit eğriliği rota yönüyle çeliştiği için bu çevrimde sıfırlandı.");
  }

  // LaneInfo sabit bir base_link +x referansındaki şerit hedefidir: +y/sol ve +yaw/CCW
  // pozitiftir. Ölçülen model önce budanmış global planın seçtiği şeride yanal ötelenir;
  // eşleşme yoksa diğer Nav2 kritikleri rotayı tek başına sürdürür. Rollout noktaları aynı
  // gövde eksenine çevrilip eşleştirilmiş lineer/ikinci derece modele karşı puanlanır.
  auto dx = xt::eval(data.trajectories.x - x0);
  auto dy = xt::eval(data.trajectories.y - y0);
  auto longitudinal = xt::eval(dx * cos_yaw0 + dy * sin_yaw0);
  auto lateral = xt::eval(-dx * sin_yaw0 + dy * cos_yaw0);
  auto relative_heading = xt::eval(data.trajectories.yaws - yaw0);

  const lane_model::LaneModel & model = alignment.model;
  auto lateral_error = lane_model::lateralError(longitudinal, lateral, model);
  auto heading_error_term = lane_model::headingError(
    longitudinal, relative_heading, model);

  // Serit tercihi: mevcut serit merkezine cekim (lateral_error, yukarida) HER ZAMAN aktif -
  // bu, EK bir daha zayif terim. Tercih edilen taraf bu karede gecerli degilse
  // preference_weight 0'a duser ve terim sessizce iptal olur (preference_error'un degeri
  // onemsiz kalir) - CostCritic'in engel onleme davranisiyla catismamasi icin bilincli tercih
  // (bkz. mppi_lane_critic.hpp yorumu).
  const bool prefer_valid = prefer_right_lane_ ? right_lane_valid : left_lane_valid;
  const float preferred_offset = prefer_right_lane_ ? right_lane_offset : left_lane_offset;
  const float preference_weight = prefer_valid ? lane_preference_weight_ : 0.0f;
  lane_model::LaneModel preferred_model = model;
  preferred_model.center_offset += preferred_offset - center_offset;
  auto preference_error = lane_model::lateralError(
    longitudinal, lateral, preferred_model);
  auto observation_mask = lane_model::observationMask(
    longitudinal, observed_min_distance, observed_max_distance,
    max_model_extrapolation_);
  auto observed_point_count = xt::eval(xt::sum(observation_mask, {1}));
  auto safe_observed_point_count = xt::eval(xt::where(
      observed_point_count > 0.0f, observed_point_count, 1.0f));

  using ValueType =
    typename std::remove_reference_t<decltype(data.costs)>::value_type;
  xt::xtensor<ValueType, 1> cost;

  if (power_ == 1) {
    cost = xt::eval(model_weight_scale *
        (lateral_weight_ * xt::sum(lateral_error * observation_mask, {1}) +
        heading_weight_ * xt::sum(heading_error_term * observation_mask, {1}) +
        preference_weight * xt::sum(preference_error * observation_mask, {1})) /
        safe_observed_point_count);
  } else if (power_ == 2) {
    cost = xt::eval(model_weight_scale *
        (lateral_weight_ * xt::sum(
          xt::square(lateral_error) * observation_mask, {1}) +
        heading_weight_ *
        xt::sum(xt::square(heading_error_term) * observation_mask, {1}) +
        preference_weight * xt::sum(
          xt::square(preference_error) * observation_mask, {1})) /
        safe_observed_point_count);
  } else {
    cost = xt::eval(
        model_weight_scale *
      (lateral_weight_ * xt::sum(
          xt::pow(lateral_error, power_) * observation_mask, {1}) +
      heading_weight_ * xt::sum(
          xt::pow(heading_error_term, power_) * observation_mask, {1}) +
      preference_weight * xt::sum(
          xt::pow(preference_error, power_) * observation_mask, {1})) /
      safe_observed_point_count);
  }

  data.costs += cost;
}

void CruiseSpeedCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(target_speed_, "target_speed", 2.0f);
  getParam(cost_weight_, "cost_weight", 120.0f);
  getParam(threshold_to_consider_, "threshold_to_consider", 2.5f);
  getParam(min_approach_speed_, "min_approach_speed", 0.3f);
  getParam(path_bend_lookahead_, "path_bend_lookahead", 6.0f);
  getParam(
    path_bend_heading_threshold_, "path_bend_heading_threshold", 0.22f);
  getParam(path_bend_max_speed_, "path_bend_max_speed", 1.2f);

  RCLCPP_INFO(logger_,
              "CruiseSpeedCritic baslatildi (target_speed=%.2f m/s, "
              "cost_weight=%.2f, min_approach_speed=%.2f, "
              "path_bend=%.2f rad/%.2f m/s)",
              target_speed_, cost_weight_, min_approach_speed_,
              path_bend_heading_threshold_, path_bend_max_speed_);
}

void CruiseSpeedCritic::score(mppi::CriticData & data)
{
  if (!enabled_) {
    return;
  }

  const float x0 = static_cast<float>(data.state.pose.pose.position.x);
  const float y0 = static_cast<float>(data.state.pose.pose.position.y);
  const float goal_dx = static_cast<float>(data.goal.position.x) - x0;
  const float goal_dy = static_cast<float>(data.goal.position.y) - y0;
  const float goal_distance = std::hypot(goal_dx, goal_dy);
  const float yaw0 =
    static_cast<float>(tf2::getYaw(data.state.pose.pose.orientation));

  float path_direction_error = 0.0f;
  bool path_bend_slowdown = false;
  if (path_bend_lookahead_ > 0.0f && path_bend_max_speed_ > 0.0f) {
    const auto path_reference = lane_model::routeReference(
      data.path.x, data.path.y, data.path.yaws, x0, y0, yaw0,
      path_bend_lookahead_);
    if (path_reference) {
      path_direction_error = lane_model::routeDirectionError(*path_reference);
      path_bend_slowdown =
        path_direction_error >= path_bend_heading_threshold_;
    }
  }

  const auto horizon_size = data.state.vx.shape()[1];
  if (horizon_size == 0) {
    return;
  }

  // Rollout hizi = data.state.vx'in ufuk ortalamasi (govde-ekseni, isaretli).
  // ONCEKI metrik, ufuk-sonu yer degistirmesinin BASLANGIC yonune projeksiyonuydu:
  // viraji dogru takip eden rollout'lar duz gidenlere gore ~%30-40 "yavas"
  // okunuyordu (90 derecelik yayda kord/yay orani), deficit cezasi da viraj
  // girisinde plandan sapip duz giden rollout'u odullendirerek PathAlign/
  // PathFollow'a karsi viraj kesmeye itiyordu (2026-07-10, (35,10)->(35,20)
  // kosu analizi). vx ortalamasi donuse duyarsizdir; geri vites negatif kalir
  // (deficit cezasi geri gidisi hala "yavas" sayar, PreferForwardCritic ile
  // tutarli).
  auto average_forward_speed = xt::eval(xt::mean(data.state.vx, {1}));

  // Iki rejim (2026-07-10): threshold disinda seyir hizina ITIS (yavasliga ceza),
  // threshold icinde dogrusal daralan hiz TAVANI (fazlaligina ceza). Onceden kritik
  // threshold icinde tamamen susuyordu -> hicbir sey aktif frenlemiyordu, arac hedefe
  // 2.4-2.6 m/s ile girip ~0.9-1.1m asiyordu (canli olcum: (30,15) min 0.88m, (35,20)
  // 1.12m - xy_goal_tolerance 1.0'in hemen disi, dakikalarca dusuk hizli mekik).
  // Tavan: allowed = target * (mesafe/threshold), taban min_approach_speed (hedefe
  // surunerek de olsa ulasabilsin; asiri dusuk taban hedef onunde stall yaratir).
  const float path_speed = path_bend_slowdown ?
    std::min(target_speed_, path_bend_max_speed_) : target_speed_;
  float allowed_speed = path_speed;
  if (goal_distance <= threshold_to_consider_) {
    const float approach_speed =
      std::max(target_speed_ * goal_distance / threshold_to_consider_,
                 min_approach_speed_);
    allowed_speed = std::min(path_speed, approach_speed);
    auto speed_excess =
      xt::eval(xt::maximum(average_forward_speed - allowed_speed, 0.0f));
    data.costs += xt::eval(cost_weight_ * xt::square(speed_excess));
  } else {
    auto speed_deficit =
      xt::eval(xt::maximum(path_speed - average_forward_speed, 0.0f));
    data.costs += xt::eval(cost_weight_ * xt::square(speed_deficit));
    if (path_bend_slowdown) {
      auto speed_excess =
        xt::eval(xt::maximum(average_forward_speed - path_speed, 0.0f));
      data.costs += xt::eval(cost_weight_ * xt::square(speed_excess));
    }
  }

  auto node = parent_.lock();
  if (node) {
    const float sampled_vx_min = xt::amin(data.state.vx)();
    const float sampled_vx_max = xt::amax(data.state.vx)();
    const float sampled_vx_mean = xt::mean(data.state.vx)();
    const float avg_speed_min = xt::amin(average_forward_speed)();
    const float avg_speed_max = xt::amax(average_forward_speed)();
    const float avg_speed_mean = xt::mean(average_forward_speed)();

    RCLCPP_INFO_THROTTLE(
        logger_, *node->get_clock(), 1000,
        "CruiseSpeedCritic diag: current_speed=%.3f target=%.3f "
        "goal_distance=%.2f sampled_vx[min/mean/max]=%.3f/%.3f/%.3f "
        "rollout_avg_speed[min/mean/max]=%.3f/%.3f/%.3f allowed=%.3f "
        "path_error=%.3f bend_cap=%d",
        static_cast<float>(data.state.speed.linear.x), target_speed_,
        goal_distance, sampled_vx_min, sampled_vx_mean, sampled_vx_max,
        avg_speed_min, avg_speed_mean, avg_speed_max, allowed_speed,
        path_direction_error, path_bend_slowdown);
  }
}

} // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::LaneKeepingCritic,
                       mppi::critics::CriticFunction)
PLUGINLIB_EXPORT_CLASS(mppi::critics::CruiseSpeedCritic,
                       mppi::critics::CriticFunction)
