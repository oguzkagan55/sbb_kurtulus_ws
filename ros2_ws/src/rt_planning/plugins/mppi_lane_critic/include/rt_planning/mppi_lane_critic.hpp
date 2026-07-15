// MPPI serit-takip kritigi: rollout'lari /perception/lane'e (center_offset, heading_error) gore
// govde cercevesinde puanlar - costmap'e yeniden izdusum gerekmez (NAV2_AUTONOMY_PLAN Feature 4).
#ifndef RT_PLANNING__MPPI_LANE_CRITIC_HPP_
#define RT_PLANNING__MPPI_LANE_CRITIC_HPP_

#include <cstdint>
#include <mutex>
#include <string>

#include "nav2_mppi_controller/critic_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rt_msgs/msg/lane_info.hpp"

// Nav2'nin MPPI kritik yukleyicisi nav2_params.yaml'daki "critics:" listesindeki cıplak isimleri
// zorunlu olarak "mppi::critics::" ile onekleyerek yukluyor (canli testle dogrulandi - hangi
// paketten geldigine bakmaksizin TUM ozel kritiklerin bu ad alaninda olmasi gerekiyor, rt_planning
// degil). Bu, plan'in "custom critic (C++ pluginlib plugin)" tasarimindaki tek gercek surpriz.
namespace mppi::critics
{

class LaneKeepingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(mppi::CriticData & data) override;

private:
  void laneCallback(const rt_msgs::msg::LaneInfo::SharedPtr msg);

  rclcpp::Subscription<rt_msgs::msg::LaneInfo>::SharedPtr lane_sub_;

  std::mutex mutex_;
  float center_offset_{0.0f};
  float heading_error_{0.0f};
  float curvature_{0.0f};
  float reference_distance_{0.0f};
  std::uint8_t fit_degree_{0U};
  std::uint16_t sample_count_{0U};
  float observed_min_distance_{0.0f};
  float observed_max_distance_{0.0f};
  float model_confidence_{0.0f};
  bool lane_valid_{false};
  float right_lane_offset_{0.0f};
  bool right_lane_valid_{false};
  float left_lane_offset_{0.0f};
  bool left_lane_valid_{false};
  rclcpp::Time last_lane_stamp_;

  float lateral_weight_{5.0f};
  float heading_weight_{3.0f};
  double lane_timeout_sec_{0.5};
  unsigned int power_{1};
  float route_match_max_distance_{2.25f};
  float route_match_max_heading_error_{0.52f};
  float route_curvature_check_distance_{2.0f};
  float linear_fit_weight_scale_{0.5f};
  float min_model_confidence_{0.25f};
  float max_model_extrapolation_{1.5f};

  // Serit tercihi opsiyoneldir, INTRINSIK VARSAYILAN KAPALI (2026-07-14 tasarim karari):
  // aracin varsayilan davranisi hicbir yone kendiliginden serit degistirmemek, yalnizca mevcut
  // seridinde kalmaktir - bunu lateral_weight_/center_offset_ (HER ZAMAN aktif) tek basina
  // sagliyor. lane_preference_weight_'in kod-seviyesi varsayilani da 0.0f - bu sadece
  // nav2_params.yaml'daki bir override degil, kendi basina (yaml'siz) da guvenli varsayilan
  // olsun diye. Sifirdan buyuk bir deger yalnizca ACIKCA istenen bir manevrada (or. sollama)
  // gecici olarak set edilmeli; ambient/varsayilan davranis OLMAMALI. Aktif edildiginde de
  // tercih edilen serit gecerli degilse (yok veya bu karede tespit edilemedi) hicbir etkisi
  // olmaz, ve lateral_weight_'ten kucuk tutulmalidir ki CostCritic'in (nav2_params.yaml,
  // collision_cost_ agirliktan bagimsiz sabit) engel onleme davranisina karismasin.
  bool prefer_right_lane_{true};
  float lane_preference_weight_{0.0f};
};

class CruiseSpeedCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(mppi::CriticData & data) override;

private:
  float target_speed_{2.0f};
  float cost_weight_{120.0f};
  float threshold_to_consider_{2.5f};
  float min_approach_speed_{0.3f};
  float path_bend_lookahead_{6.0f};
  float path_bend_heading_threshold_{0.22f};
  float path_bend_max_speed_{1.2f};
};

}  // namespace mppi::critics

#endif  // RT_PLANNING__MPPI_LANE_CRITIC_HPP_
