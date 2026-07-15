#ifndef RT_PLANNING__LANE_MODEL_HPP_
#define RT_PLANNING__LANE_MODEL_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

#include "xtensor/xeval.hpp"
#include "xtensor/xmath.hpp"
#include "xtensor/xoperation.hpp"

namespace mppi::critics::lane_model
{

struct LaneModel
{
  float center_offset;
  float heading_error;
  float curvature;
  float reference_distance;
};

struct RouteReference
{
  float longitudinal;
  float lateral;
  float heading;
};

struct LaneAlignment
{
  LaneModel model{0.0f, 0.0f, 0.0f, 0.0f};
  float lateral_distance{std::numeric_limits<float>::infinity()};
  float heading_difference{std::numeric_limits<float>::infinity()};
  float future_heading_difference{0.0f};
  float lateral_shift{0.0f};
  bool curvature_sanitized{false};
  bool valid{false};
};

inline float wrapAngle(float angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline float routeDirectionError(const RouteReference & reference)
{
  if (!std::isfinite(reference.longitudinal) ||
    !std::isfinite(reference.lateral) || !std::isfinite(reference.heading))
  {
    return std::numeric_limits<float>::infinity();
  }

  const float position_bearing = std::atan2(
    reference.lateral, reference.longitudinal);
  return std::max(
    std::abs(position_bearing), std::abs(wrapAngle(reference.heading)));
}

inline float secondDerivative(const LaneModel & model)
{
  const float slope = std::tan(model.heading_error);
  return model.curvature * std::pow(1.0f + slope * slope, 1.5f);
}

inline float lateralTargetAt(float longitudinal, const LaneModel & model)
{
  const float slope = std::tan(model.heading_error);
  const float delta = longitudinal - model.reference_distance;
  return model.center_offset + slope * delta +
         0.5f * secondDerivative(model) * delta * delta;
}

inline float headingTargetAt(float longitudinal, const LaneModel & model)
{
  const float slope = std::tan(model.heading_error);
  const float delta = longitudinal - model.reference_distance;
  return std::atan(slope + secondDerivative(model) * delta);
}

inline float modelWeightScale(
  unsigned int fit_degree, float confidence, float linear_fit_weight_scale)
{
  if (fit_degree < 1U || !std::isfinite(confidence) ||
    !std::isfinite(linear_fit_weight_scale))
  {
    return 0.0f;
  }
  const float bounded_confidence = std::clamp(confidence, 0.0f, 1.0f);
  if (fit_degree == 1U) {
    return bounded_confidence * std::max(0.0f, linear_fit_weight_scale);
  }
  return bounded_confidence;
}

template<typename LongitudinalExpression>
auto observationMask(
  const LongitudinalExpression & longitudinal,
  float observed_min_distance,
  float observed_max_distance,
  float extrapolation_margin)
{
  const float margin = std::max(0.0f, extrapolation_margin);
  const float lower = std::min(observed_min_distance, observed_max_distance) - margin;
  const float upper = std::max(observed_min_distance, observed_max_distance) + margin;
  auto observed = (longitudinal >= lower) && (longitudinal <= upper);
  return xt::eval(xt::where(observed, 1.0f, 0.0f));
}

template<typename XExpression, typename YExpression, typename YawExpression>
std::optional<RouteReference> routeReference(
  const XExpression & path_x,
  const YExpression & path_y,
  const YawExpression & path_yaws,
  float pose_x,
  float pose_y,
  float pose_yaw,
  float lookahead_distance)
{
  const std::size_t point_count = std::min(
    {path_x.size(), path_y.size(), path_yaws.size()});
  if (point_count < 2 || !std::isfinite(pose_x) || !std::isfinite(pose_y) ||
    !std::isfinite(pose_yaw) || !std::isfinite(lookahead_distance) ||
    lookahead_distance < 0.0f)
  {
    return std::nullopt;
  }

  constexpr float segment_epsilon = 1e-6f;
  float best_distance_sq = std::numeric_limits<float>::infinity();
  std::size_t nearest_segment = 0;
  float nearest_fraction = 0.0f;
  bool found_segment = false;

  // Budanmış planın ilk noktası her zaman aracın izdüşümü değildir. En yakın segmentten
  // başlamak, örnekleme yoğunluğu değişse de sabit ileri mesafenin aynı fiziksel anlamı
  // korumasını sağlar.
  for (std::size_t index = 0; index + 1 < point_count; ++index) {
    const float x_a = static_cast<float>(path_x(index));
    const float y_a = static_cast<float>(path_y(index));
    const float x_b = static_cast<float>(path_x(index + 1));
    const float y_b = static_cast<float>(path_y(index + 1));
    if (!std::isfinite(x_a) || !std::isfinite(y_a) ||
      !std::isfinite(x_b) || !std::isfinite(y_b))
    {
      continue;
    }

    const float segment_x = x_b - x_a;
    const float segment_y = y_b - y_a;
    const float segment_length_sq = segment_x * segment_x + segment_y * segment_y;
    if (segment_length_sq <= segment_epsilon) {
      continue;
    }

    const float fraction = std::clamp(
      ((pose_x - x_a) * segment_x + (pose_y - y_a) * segment_y) /
      segment_length_sq,
      0.0f, 1.0f);
    const float projected_x = x_a + fraction * segment_x;
    const float projected_y = y_a + fraction * segment_y;
    const float dx = pose_x - projected_x;
    const float dy = pose_y - projected_y;
    const float distance_sq = dx * dx + dy * dy;
    if (distance_sq < best_distance_sq) {
      best_distance_sq = distance_sq;
      nearest_segment = index;
      nearest_fraction = fraction;
      found_segment = true;
    }
  }

  if (!found_segment) {
    return std::nullopt;
  }

  float remaining = lookahead_distance;
  for (std::size_t index = nearest_segment; index + 1 < point_count; ++index) {
    const float x_a = static_cast<float>(path_x(index));
    const float y_a = static_cast<float>(path_y(index));
    const float x_b = static_cast<float>(path_x(index + 1));
    const float y_b = static_cast<float>(path_y(index + 1));
    const float segment_x = x_b - x_a;
    const float segment_y = y_b - y_a;
    const float segment_length = std::hypot(segment_x, segment_y);
    if (!std::isfinite(segment_length) || segment_length <= segment_epsilon) {
      continue;
    }

    const float start_fraction = index == nearest_segment ? nearest_fraction : 0.0f;
    const float available = (1.0f - start_fraction) * segment_length;
    if (remaining > available + segment_epsilon) {
      remaining -= available;
      continue;
    }

    const float target_fraction = std::clamp(
      start_fraction + remaining / segment_length, 0.0f, 1.0f);
    const float target_x = x_a + target_fraction * segment_x;
    const float target_y = y_a + target_fraction * segment_y;
    const float yaw_a = static_cast<float>(path_yaws(index));
    const float yaw_b = static_cast<float>(path_yaws(index + 1));
    const float target_yaw =
      std::isfinite(yaw_a) && std::isfinite(yaw_b) ?
      wrapAngle(yaw_a + target_fraction * wrapAngle(yaw_b - yaw_a)) :
      std::atan2(segment_y, segment_x);

    const float dx = target_x - pose_x;
    const float dy = target_y - pose_y;
    const float cos_yaw = std::cos(pose_yaw);
    const float sin_yaw = std::sin(pose_yaw);
    return RouteReference{
      dx * cos_yaw + dy * sin_yaw,
      -dx * sin_yaw + dy * cos_yaw,
      wrapAngle(target_yaw - pose_yaw)};
  }

  return std::nullopt;
}

inline LaneAlignment alignToRoute(
  const LaneModel & measured_model,
  const RouteReference & route_reference,
  const std::optional<RouteReference> & future_route_reference,
  float max_lateral_distance,
  float max_heading_difference)
{
  LaneAlignment result;
  result.model = measured_model;
  const bool finite_model =
    std::isfinite(measured_model.center_offset) &&
    std::isfinite(measured_model.heading_error) &&
    std::isfinite(measured_model.curvature) &&
    std::isfinite(measured_model.reference_distance);
  const bool finite_route =
    std::isfinite(route_reference.longitudinal) &&
    std::isfinite(route_reference.lateral) &&
    std::isfinite(route_reference.heading);
  if (!finite_model || !finite_route || max_lateral_distance < 0.0f ||
    max_heading_difference < 0.0f)
  {
    return result;
  }

  const float measured_lateral = lateralTargetAt(
    route_reference.longitudinal, measured_model);
  const float measured_heading = headingTargetAt(
    route_reference.longitudinal, measured_model);
  result.lateral_distance = std::abs(route_reference.lateral - measured_lateral);
  result.heading_difference = std::abs(wrapAngle(
    route_reference.heading - measured_heading));
  if (result.lateral_distance > max_lateral_distance ||
    result.heading_difference > max_heading_difference)
  {
    return result;
  }

  if (future_route_reference &&
    future_route_reference->longitudinal > route_reference.longitudinal + 1e-3f)
  {
    const float route_heading_change = wrapAngle(
      future_route_reference->heading - route_reference.heading);
    const float model_heading_change = wrapAngle(
      headingTargetAt(future_route_reference->longitudinal, measured_model) -
      measured_heading);

    // Yerel model ile rota ters yöne kıvrılıyorsa eğrilik terimi güvenilir değildir. Merkez ve
    // anlık teğet korunur; yalnızca hatalı ikinci türev sıfırlanır. Böylece tek bir gürültülü
    // eğrilik ölçümü tüm şerit desteğini gereksiz yere kapatmaz.
    if (std::abs(route_heading_change) > 1e-3f &&
      std::abs(model_heading_change) > 1e-3f &&
      route_heading_change * model_heading_change < 0.0f)
    {
      result.model.reference_distance = route_reference.longitudinal;
      result.model.center_offset = measured_lateral;
      result.model.heading_error = measured_heading;
      result.model.curvature = 0.0f;
      result.curvature_sanitized = true;
    }

    result.future_heading_difference = std::abs(wrapAngle(
      future_route_reference->heading - headingTargetAt(
        future_route_reference->longitudinal, result.model)));
    if (result.future_heading_difference > max_heading_difference) {
      return result;
    }
  }

  result.lateral_shift = route_reference.lateral - lateralTargetAt(
    route_reference.longitudinal, result.model);
  result.model.center_offset += result.lateral_shift;
  result.valid = true;
  return result;
}

template<typename LongitudinalExpression>
auto lateralTarget(
  const LongitudinalExpression & longitudinal, const LaneModel & model)
{
  const float slope = std::tan(model.heading_error);
  const float second_derivative = secondDerivative(model);
  auto delta = xt::eval(longitudinal - model.reference_distance);
  return xt::eval(
    model.center_offset + slope * delta +
    0.5f * second_derivative * xt::square(delta));
}

template<typename LongitudinalExpression>
auto headingTarget(
  const LongitudinalExpression & longitudinal, const LaneModel & model)
{
  const float slope = std::tan(model.heading_error);
  const float second_derivative = secondDerivative(model);
  auto delta = xt::eval(longitudinal - model.reference_distance);
  return xt::eval(xt::atan(slope + second_derivative * delta));
}

template<typename ActualExpression, typename TargetExpression>
auto wrappedHeadingError(
  const ActualExpression & actual, const TargetExpression & target)
{
  auto delta = xt::eval(actual - target);
  return xt::eval(xt::abs(xt::atan2(xt::sin(delta), xt::cos(delta))));
}

template<typename LongitudinalExpression, typename LateralExpression>
auto lateralError(
  const LongitudinalExpression & longitudinal,
  const LateralExpression & lateral,
  const LaneModel & model)
{
  return xt::eval(xt::abs(lateral - lateralTarget(longitudinal, model)));
}

template<typename LongitudinalExpression, typename HeadingExpression>
auto headingError(
  const LongitudinalExpression & longitudinal,
  const HeadingExpression & relative_heading,
  const LaneModel & model)
{
  return wrappedHeadingError(relative_heading, headingTarget(longitudinal, model));
}

}  // namespace mppi::critics::lane_model

#endif  // RT_PLANNING__LANE_MODEL_HPP_
