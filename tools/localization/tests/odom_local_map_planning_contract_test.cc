// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "modules/common/configs/config_gflags.h"
#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/local_planning/lane_follow_planner.h"
#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"
#include "modules/localization/odom/local_map_planning_adapter.h"
#include "modules/localization/odom/odom_client.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"
#include "modules/world_model/local_map/local_scene_builder.h"

namespace apollo::localization::local_odom {
namespace {

TEST(OdomLocalMapPlanningContractTest,
     DrivesLocalSceneBuilderLocalPlanningAndVehicleStateEndToEnd) {
  // 1. Initialize in-process L1 estimator + 10s SlidingWindowOdomBuffer +
  // OdomClient.
  fast_lio2::FastLio2EstimatorConfig est_cfg;
  est_cfg.imu_init_samples = 10;
  est_cfg.zupt_required_samples = 10;
  est_cfg.zupt_dwell_s = 0.08;
  fast_lio2::FastLio2WheelEstimator estimator;
  std::string error;
  ASSERT_TRUE(estimator.Init(est_cfg, &error)) << error;

  SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 100'000'000ULL;
  SlidingWindowOdomBuffer buffer(buf_opts);
  OdomClient client(10'000'000'000LL, 100'000'000ULL);

  const std::string session = "odom-epoch-1";
  const uint64_t generation = 1;
  const int64_t t0_ns = 10'000'000'000LL;  // 10.0s
  OdomSample initial_sample;

  // Stationary IMU + Wheel warmup -> ZUPT locks initial epoch cleanly.
  for (int i = 1; i <= 20; ++i) {
    const int64_t t_ns = t0_ns + i * 10'000'000LL;
    fast_lio2::WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = 0.0;
    w.variance = 0.01;
    w.all_four_wheels_zero = true;
    w.brake_engaged = true;
    w.valid = true;
    ASSERT_TRUE(estimator.AddWheel(w, &error)) << error;

    fast_lio2::FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    fast_lio2::L1OdomEstimate l1;
    ASSERT_TRUE(estimator.AddImu(imu, &l1, &error)) << error;
    if (l1.initialized) {
      ASSERT_TRUE(buffer.AddL1Estimate(l1, Eigen::Isometry3d::Identity(),
                                       session, generation, true,
                                       &initial_sample, &error))
          << error;
      client.IngestState(EncodeLocalOdometryState(initial_sample, "odom_2d",
                                                  "base_link", "unix", t_ns,
                                                  t_ns, 200'000'000LL));
    }
  }
  ASSERT_TRUE(estimator.initialized());
  ASSERT_TRUE(initial_sample.stationary);

  LocalOdometryState init_wire;
  ASSERT_TRUE(client.LatestState(&init_wire));

  // 2. Arm world_model::LocalSceneBuilder &
  // local_planning::PlanningInputBuilder directly from the published
  // LocalOdometryState!
  world_model::TemporalLanePolicy wm_policy{0.5, 2.0, 0.2, 0.6, 1.0, 0.22,
                                            0.3, 2.0, 3.0, 6.0, 0.2, 0.3};
  world_model::LocalSceneBuilder scene_builder(wm_policy, "odom_2d",
                                               "base_link", "unix");
  world_model::SceneSource wm_src;
  world_model::RelativePose wm_pose;
  ASSERT_TRUE(
      (ToWorldModelSceneSource<world_model::SceneSource,
                               world_model::SceneHealth>(init_wire, &wm_src)));
  ASSERT_TRUE(ToWorldModelRelativePose(init_wire, &wm_pose));
  const double t_init = wm_src.publication_time;
  auto begin_status =
      scene_builder.BeginEpoch(wm_src, wm_pose, t_init, init_wire.stationary());
  ASSERT_TRUE(begin_status.ok()) << begin_status.error_message();

  local_planning::InputPolicy plan_policy{"odom_2d", "unix", 0.5,
                                          0.5,       0.5,    0.05};
  local_planning::PlanningInputConfig plan_cfg;
  plan_cfg.vehicle = {1.5, 0.4, 0.6, 0.1};
  plan_cfg.reference_rear = 1.0;
  plan_cfg.reference_front = 8.0;
  plan_cfg.continuity_tolerance = 0.2;
  plan_cfg.minimum_prediction_horizon = 2.0;
  local_planning::PlanningInputBuilder plan_builder(plan_policy, plan_cfg);

  local_planning::OdometryInput plan_odom;
  ASSERT_TRUE((ToPlanningOdometryInput<local_planning::OdometryInput,
                                       local_planning::InputHealth>(
      init_wire, &plan_odom)));
  auto plan_begin = plan_builder.BeginEpoch(plan_odom, t_init);
  ASSERT_TRUE(plan_begin.ok()) << plan_begin.error_message();

  // 3. Drive forward smoothly (a = 2.0 m/s^2 -> 0.6 m/s over 300ms) while
  // feeding lane + free-space observations into LocalSceneBuilder and
  // validating PlanningInputBuilder.
  LocalOdometryState latest_wire = init_wire;
  for (int i = 21; i <= 50; ++i) {
    const int64_t t_ns = t0_ns + i * 10'000'000LL;
    const double t_move = static_cast<double>(i - 20) * 0.01;
    const double speed = 2.0 * t_move;
    fast_lio2::WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = speed;
    w.variance = 0.01;
    w.valid = true;
    ASSERT_TRUE(estimator.AddWheel(w, &error)) << error;

    fast_lio2::FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(2.0, 0.0, 9.81);
    fast_lio2::L1OdomEstimate l1;
    ASSERT_TRUE(estimator.AddImu(imu, &l1, &error)) << error;

    OdomSample sample;
    ASSERT_TRUE(buffer.AddL1Estimate(l1, Eigen::Isometry3d::Identity(), session,
                                     generation, true, &sample, &error))
        << error;
    latest_wire = EncodeLocalOdometryState(sample, "odom_2d", "base_link",
                                           "unix", t_ns, t_ns, 200'000'000LL);
    client.IngestState(latest_wire);

    ASSERT_TRUE((ToWorldModelSceneSource<world_model::SceneSource,
                                         world_model::SceneHealth>(latest_wire,
                                                                   &wm_src)))
        << "health=" << latest_wire.health();
    ASSERT_TRUE(ToWorldModelRelativePose(latest_wire, &wm_pose));
    ASSERT_TRUE(
        scene_builder.AddOdometry(wm_src, wm_pose, wm_src.publication_time)
            .ok());
  }

  // Feed a camera-exposure-time observation 15ms before the latest sample using
  // OdomClient exposure-time interpolation!
  const int64_t t_cam_ns =
      latest_wire.measurement_time_unix_ns() - 15'000'000LL;
  QueryOdom2dPoseResponse cam_query;
  ASSERT_TRUE(client.QueryOdom2dPoseLatestEpoch(t_cam_ns, &cam_query));
  EXPECT_EQ(cam_query.status(), RELATIVE_POSE_OK);

  const double t_obs = static_cast<double>(t_cam_ns) * 1e-9;
  const double t_now =
      static_cast<double>(latest_wire.publish_time_unix_ns()) * 1e-9;
  world_model::SceneSource obs_src{
      "base_link", "unix",      session,
      generation,  1,           t_obs,
      t_now,       t_now + 0.5, world_model::SceneHealth::HEALTHY};
  world_model::LaneObservation lane;
  lane.session = session;
  lane.generation = generation;
  lane.sequence = 1;
  lane.measurement_time = t_obs;
  lane.position_error = 0.02;
  lane.forward_confirmed = true;
  for (double x = -8.0; x <= 25.0; x += 0.5) {
    lane.left.push_back({x, 2.0});
    lane.right.push_back({x, -2.0});
  }
  ASSERT_TRUE(scene_builder.Observe(obs_src, lane, t_now).ok());

  world_model::EnvironmentObservation env;
  env.session = session;
  env.generation = generation;
  env.sequence = 1;
  env.measurement_time = t_obs;
  env.position_error = 0.02;
  env.free_space = {{-10.0, -4.0}, {30.0, -4.0}, {30.0, 4.0}, {-10.0, 4.0}};
  ASSERT_TRUE(scene_builder.ObserveEnvironment(obs_src, env, t_now).ok());

  world_model::LocalScene scene;
  ASSERT_TRUE(scene_builder.Build(t_now, &scene).ok());
  EXPECT_EQ(scene.mode, world_model::SceneMode::LANE);

  ASSERT_TRUE((ToPlanningOdometryInput<local_planning::OdometryInput,
                                       local_planning::InputHealth>(
      latest_wire, &plan_odom)));
  local_planning::PredictionInput pred;
  pred.stamp = plan_odom.stamp;
  pred.graph_sequence = scene.source.sequence;
  local_planning::LocalOccupancy occ;
  occ.corridor_fully_observed = true;
  occ.drivable_region_fully_observed = true;
  occ.horizon = 5.0;
  ASSERT_TRUE(plan_builder.Build(scene, plan_odom, pred, occ, t_now).ok());
  ASSERT_NE(plan_builder.conditions(), nullptr);
  EXPECT_TRUE(plan_builder.conditions()->executable_conditions);

  // 4. Verify Control VehicleStateProvider compatibility.
  OdomSample final_sample;
  ASSERT_TRUE(buffer.Latest(&final_sample));
  FLAGS_enable_map_reference_unify = true;
  FLAGS_vehicle_state_reference_point = common::REAR_AXLE_CENTER;
  FLAGS_vehicle_state_localization_reference_point = common::REAR_AXLE_CENTER;
  const auto est =
      EncodeLocalizationEstimate(final_sample, "odom_2d", 1, t_now);
  canbus::Chassis chassis;
  chassis.set_speed_mps(2.0);
  chassis.set_gear_location(canbus::Chassis::GEAR_DRIVE);
  common::VehicleStateProvider vsp;
  ASSERT_TRUE(vsp.Update(est, chassis).ok());
  EXPECT_NEAR(vsp.state().x(), final_sample.odom_2d.x, 1e-6);
}

}  // namespace
}  // namespace apollo::localization::local_odom
