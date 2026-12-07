// Copyright (c) 2026 Nisarg
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>

#include "gtest/gtest.h"
#include "nav2_mppi_controller/critics/route_deviation_critic.hpp"
#include "nav2_mppi_controller/motion_models.hpp"

using namespace mppi;  // NOLINT
using namespace mppi::critics;  // NOLINT

TEST(RouteDeviationBenchmark, ScoreTime)
{
  auto node = std::make_shared<nav2::LifecycleNode>("route_deviation_benchmark");
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("dummy_costmap", "", true);
  std::string name = "test";
  ParametersHandler param_handler(node, name);
  rclcpp_lifecycle::State lstate;
  costmap_ros->on_configure(lstate);
  node->declare_parameter("critic.max_route_deviation", 0.6);

  RouteDeviationCritic critic;
  critic.on_configure(node, "mppi", "critic", costmap_ros, &param_handler);

  const int batch_size = 2000;
  const int time_steps = 56;
  models::State state;
  state.reset(batch_size, time_steps);
  models::Trajectories trajectories;
  trajectories.reset(batch_size, time_steps);
  std::mt19937 engine(1);
  std::normal_distribution<float> noise(0.0f, 0.15f);
  for (int i = 0; i < batch_size; i++) {
    float y = 0.0f;
    for (int t = 0; t < time_steps; t++) {
      y += 0.03f * noise(engine);
      trajectories.x(i, t) = 0.025f * t;
      trajectories.y(i, t) = y;
    }
  }

  for (bool u_turn : {false, true}) {
    models::Path path;
    path.reset(81);
    for (int i = 0; i < 81; i++) {
      float s = 0.05f * i;
      if (!u_turn) {
        path.x(i) = s;
        path.y(i) = 0.2f * std::sin(s);
      } else if (s <= 1.0f) {
        path.x(i) = s;
        path.y(i) = 0.0f;
      } else if (s <= 1.0f + M_PI * 0.3f) {
        float angle = (s - 1.0f) / 0.3f;
        path.x(i) = 1.0f + 0.3f * std::sin(angle);
        path.y(i) = 0.3f - 0.3f * std::cos(angle);
      } else {
        path.x(i) = 1.0f - (s - 1.0f - M_PI * 0.3f);
        path.y(i) = 0.6f;
      }
    }

    geometry_msgs::msg::Pose goal;
    Eigen::ArrayXf costs = Eigen::ArrayXf::Zero(batch_size);
    float model_dt = 0.05f;
    CriticData data =
    {state, trajectories, path, goal, costs, model_dt,
      false, nullptr, nullptr, std::nullopt, std::nullopt, {}};

    const int runs = 50;
    auto start = std::chrono::steady_clock::now();
    for (int k = 0; k < runs; k++) {
      critic.score(data);
    }
    auto end = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(end - start).count() / runs;
    std::printf(
      "%s path: %.2f ms per score() for %d x %d poses\n",
      u_turn ? "U-turn" : "Straight", ms, batch_size, time_steps);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
