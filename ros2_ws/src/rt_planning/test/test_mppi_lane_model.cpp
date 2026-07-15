#include <cmath>

#include "gtest/gtest.h"
#include "rt_planning/lane_model.hpp"
#include "xtensor/xtensor.hpp"

namespace lane_model = mppi::critics::lane_model;

TEST(LaneModel, PositiveLeftTargetRewardsLeftRollout)
{
  const lane_model::LaneModel model{1.0f, 0.2f, 0.0f, 6.0f};
  const xt::xtensor<float, 2> longitudinal{{6.0f}};
  const xt::xtensor<float, 2> correct_lateral{{1.0f}};
  const xt::xtensor<float, 2> wrong_lateral{{-1.0f}};
  const xt::xtensor<float, 2> correct_heading{{0.2f}};
  const xt::xtensor<float, 2> wrong_heading{{-0.2f}};

  const auto correct_lateral_error = lane_model::lateralError(
    longitudinal, correct_lateral, model);
  const auto wrong_lateral_error = lane_model::lateralError(
    longitudinal, wrong_lateral, model);
  const auto correct_heading_error = lane_model::headingError(
    longitudinal, correct_heading, model);
  const auto wrong_heading_error = lane_model::headingError(
    longitudinal, wrong_heading, model);

  EXPECT_NEAR(correct_lateral_error(0, 0), 0.0f, 1e-6f);
  EXPECT_GT(wrong_lateral_error(0, 0), 1.9f);
  EXPECT_NEAR(correct_heading_error(0, 0), 0.0f, 1e-6f);
  EXPECT_GT(wrong_heading_error(0, 0), 0.39f);
}

TEST(LaneModel, CurvatureChangesLateralAndHeadingTargetsAcrossHorizon)
{
  const lane_model::LaneModel model{0.0f, 0.0f, 0.2f, 0.0f};
  const xt::xtensor<float, 2> longitudinal{{0.0f, 2.0f}};

  const auto lateral = lane_model::lateralTarget(longitudinal, model);
  const auto heading = lane_model::headingTarget(longitudinal, model);

  EXPECT_NEAR(lateral(0, 0), 0.0f, 1e-6f);
  EXPECT_NEAR(lateral(0, 1), 0.4f, 1e-6f);
  EXPECT_NEAR(heading(0, 0), 0.0f, 1e-6f);
  EXPECT_NEAR(heading(0, 1), std::atan(0.4f), 1e-6f);
}

TEST(LaneModel, ReferenceTupleReconstructsQuadraticAtEveryRolloutDistance)
{
  constexpr float a = 0.05f;
  constexpr float b = -0.1f;
  constexpr float c = 0.2f;
  constexpr float reference = 6.0f;
  const float slope = 2.0f * a * reference + b;
  const lane_model::LaneModel model{
    a * reference * reference + b * reference + c,
    std::atan(slope),
    2.0f * a / std::pow(1.0f + slope * slope, 1.5f),
    reference};
  const xt::xtensor<float, 2> longitudinal{{1.0f, 3.0f, 6.0f}};

  const auto target = lane_model::lateralTarget(longitudinal, model);

  EXPECT_NEAR(target(0, 0), a + b + c, 1e-5f);
  EXPECT_NEAR(target(0, 1), 9.0f * a + 3.0f * b + c, 1e-5f);
  EXPECT_NEAR(target(0, 2), 36.0f * a + 6.0f * b + c, 1e-5f);
}

TEST(LaneModel, ConfidenceAndFitDegreeScaleLaneInfluence)
{
  EXPECT_NEAR(lane_model::modelWeightScale(0U, 1.0f, 0.5f), 0.0f, 1e-6f);
  EXPECT_NEAR(lane_model::modelWeightScale(1U, 0.8f, 0.5f), 0.4f, 1e-6f);
  EXPECT_NEAR(lane_model::modelWeightScale(2U, 0.8f, 0.5f), 0.8f, 1e-6f);
  EXPECT_NEAR(lane_model::modelWeightScale(2U, 2.0f, 0.5f), 1.0f, 1e-6f);
}

TEST(LaneModel, ObservationMaskLimitsPolynomialExtrapolation)
{
  const xt::xtensor<float, 2> longitudinal{{1.0f, 3.0f, 4.5f, 7.5f, 9.1f}};

  const auto mask = lane_model::observationMask(longitudinal, 4.5f, 7.5f, 1.0f);

  EXPECT_NEAR(mask(0, 0), 0.0f, 1e-6f);
  EXPECT_NEAR(mask(0, 1), 0.0f, 1e-6f);
  EXPECT_NEAR(mask(0, 2), 1.0f, 1e-6f);
  EXPECT_NEAR(mask(0, 3), 1.0f, 1e-6f);
  EXPECT_NEAR(mask(0, 4), 0.0f, 1e-6f);
}

TEST(LaneModel, HeadingErrorWrapsAtPiBoundary)
{
  const float pi = static_cast<float>(std::acos(-1.0));
  const xt::xtensor<float, 2> actual{{-pi + 0.05f}};
  const xt::xtensor<float, 2> target{{pi - 0.05f}};

  const auto error = lane_model::wrappedHeadingError(actual, target);

  EXPECT_NEAR(error(0, 0), 0.1f, 1e-5f);
}

TEST(RouteAlignment, SelectedRouteLaneRewardsRouteRollout)
{
  const xt::xtensor<float, 1> path_x{-2.0f, 4.0f, 10.0f};
  const xt::xtensor<float, 1> path_y{-1.75f, -1.75f, -1.75f};
  const xt::xtensor<float, 1> path_yaws{0.0f, 0.0f, 0.0f};
  const auto route = lane_model::routeReference(
    path_x, path_y, path_yaws, 0.0f, 0.0f, 0.0f, 6.0f);
  ASSERT_TRUE(route.has_value());
  EXPECT_NEAR(route->longitudinal, 6.0f, 1e-6f);
  EXPECT_NEAR(route->lateral, -1.75f, 1e-6f);

  const lane_model::LaneModel visible_corridor{0.0f, 0.0f, 0.0f, 6.0f};
  const auto alignment = lane_model::alignToRoute(
    visible_corridor, *route, std::nullopt, 2.25f, 0.52f);
  ASSERT_TRUE(alignment.valid);
  EXPECT_NEAR(alignment.lateral_shift, -1.75f, 1e-6f);

  const xt::xtensor<float, 2> longitudinal{{6.0f}};
  const xt::xtensor<float, 2> route_rollout{{-1.75f}};
  const xt::xtensor<float, 2> visible_corridor_rollout{{0.0f}};
  const auto route_error = lane_model::lateralError(
    longitudinal, route_rollout, alignment.model);
  const auto visible_corridor_error = lane_model::lateralError(
    longitudinal, visible_corridor_rollout, alignment.model);

  EXPECT_NEAR(route_error(0, 0), 0.0f, 1e-6f);
  EXPECT_GT(visible_corridor_error(0, 0), 1.7f);
}

TEST(RouteAlignment, ExcessiveRouteConflictGatesLaneModel)
{
  const lane_model::LaneModel measured{0.0f, 0.0f, 0.0f, 6.0f};
  const lane_model::RouteReference unrelated_route{6.0f, -3.5f, 0.0f};

  const auto alignment = lane_model::alignToRoute(
    measured, unrelated_route, std::nullopt, 2.25f, 0.52f);

  EXPECT_FALSE(alignment.valid);
  EXPECT_NEAR(alignment.lateral_distance, 3.5f, 1e-6f);
}

TEST(RouteAlignment, OppositeCurvatureDirectionIsSanitized)
{
  const lane_model::LaneModel measured{0.0f, -0.2f, 0.15f, 6.0f};
  const lane_model::RouteReference route_reference{6.0f, 0.0f, -0.2f};
  const lane_model::RouteReference future_route_reference{8.0f, -0.6f, -0.4f};

  const auto alignment = lane_model::alignToRoute(
    measured, route_reference, future_route_reference, 2.25f, 0.52f);

  ASSERT_TRUE(alignment.valid);
  EXPECT_TRUE(alignment.curvature_sanitized);
  EXPECT_NEAR(alignment.model.curvature, 0.0f, 1e-6f);
  EXPECT_NEAR(
    lane_model::headingTargetAt(8.0f, alignment.model), -0.2f, 1e-6f);
}

TEST(RouteReference, DirectionErrorUsesPositionAndHeading)
{
  const lane_model::RouteReference straight{6.0f, 0.0f, 0.0f};
  const lane_model::RouteReference lateral_bend{6.0f, 2.0f, 0.1f};
  const lane_model::RouteReference heading_bend{6.0f, 0.0f, -0.5f};

  EXPECT_NEAR(lane_model::routeDirectionError(straight), 0.0f, 1e-6f);
  EXPECT_NEAR(
    lane_model::routeDirectionError(lateral_bend), std::atan2(2.0f, 6.0f),
    1e-6f);
  EXPECT_NEAR(lane_model::routeDirectionError(heading_bend), 0.5f, 1e-6f);
}
