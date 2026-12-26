#include "planner.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
int main(int argc, char** argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 1000; int ok = 0, changes = 0; long steps = 0; double speed = 0, worst = 0;
  auto t0 = std::chrono::steady_clock::now();
  for (int s = 0; s < n; s++) { auto r = hw::simulate(1000 + s); ok += !r.collided; changes += r.lane_changes; steps += r.steps; speed += r.mean_speed; worst = std::max(worst, r.max_lat_err); }
  double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / steps;
  std::printf("{\"scenarios\": %d, \"collision_free\": %d, \"collision_free_pct\": %.2f, \"control_rate_hz\": %.0f, \"sim_seconds_each\": 60, \"steps\": %ld, \"microseconds_per_step\": %.2f, \"mean_speed_mps\": %.2f, \"lane_changes\": %d, \"worst_lane_keep_error_m\": %.3f}\n",
              n, ok, 100.0 * ok / n, 1 / hw::DT, steps, us, speed / n, changes, worst);
}
