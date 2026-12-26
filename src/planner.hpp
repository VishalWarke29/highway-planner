// Highway planner + controller, header-only. C++17, no external libraries.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <vector>
namespace hw {
constexpr double DT = 0.05, LANE_W = 3.7, WHEELBASE = 2.8, CAR_LEN = 4.8, CAR_WID = 1.9, V_MAX = 31.0;
struct Quintic {                       // s(t) with position, speed, acceleration fixed at both ends
  std::array<double, 6> c{}; double T = 1;
  Quintic() = default;
  Quintic(double s0, double v0, double a0, double s1, double v1, double a1, double T_) : T(T_) {
    c[0] = s0; c[1] = v0; c[2] = a0 / 2;
    double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    double b0 = s1 - (c[0] + c[1] * T + c[2] * T2), b1 = v1 - (c[1] + 2 * c[2] * T), b2 = a1 - 2 * c[2];
    c[3] = (10 * b0 - 4 * b1 * T + 0.5 * b2 * T2) / T3;
    c[4] = (-15 * b0 + 7 * b1 * T - b2 * T2) / T4;
    c[5] = (6 * b0 - 3 * b1 * T + 0.5 * b2 * T2) / T5;
  }
  double pos(double t) const { t = std::min(t, T); return c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5])))); }
  double vel(double t) const { t = std::min(t, T); return c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5]))); }
};
struct Pid { double kp, ki, kd, i = 0, prev = 0; bool first = true;
  double step(double e) { i += e * DT; double d = first ? 0 : (e - prev) / DT; prev = e; first = false; return kp * e + ki * i + kd * d; } };
struct Car { double x = 0, y = 0, yaw = 0, v = 0; };
inline void bicycle(Car& c, double accel, double steer) {      // kinematic bicycle model
  steer = std::clamp(steer, -0.5, 0.5); accel = std::clamp(accel, -6.0, 3.0);
  c.x += c.v * std::cos(c.yaw) * DT; c.y += c.v * std::sin(c.yaw) * DT;
  c.yaw += c.v / WHEELBASE * std::tan(steer) * DT; c.v = std::clamp(c.v + accel * DT, 0.0, V_MAX);
}
enum class Mode { Keep, ChangeLeft, ChangeRight };
struct Other { double x, v; int lane; };
struct Gap { double ahead = 1e9, behind = 1e9, v_ahead = V_MAX, v_behind = 0; };
inline Gap gap(const std::vector<Other>& o, int lane, double x) {
  Gap g; for (auto& c : o) if (c.lane == lane) { double d = c.x - x;
    if (d >= 0 && d < g.ahead) { g.ahead = d; g.v_ahead = c.v; }
    if (d < 0 && -d < g.behind) { g.behind = -d; g.v_behind = c.v; } }
  return g;
}
struct Planner {
  Mode mode = Mode::Keep; int lane = 1, target = 1; double t = 0; Quintic lat; Pid steer{0.35, 0.0, 0.25}, speed{0.9, 0.05, 0.0};
  static bool safe(const Gap& g, double v) { return g.ahead > 12 + 1.2 * v && g.behind > 10 + std::max(0.0, g.v_behind - v) * 3.0; }
  // one planning + control step; returns {accel, steer}
  std::array<double, 2> step(const Car& ego, const std::vector<Other>& o, int lanes) {
    Gap g = gap(o, lane, ego.x); double v_ref = V_MAX;
    if (mode == Mode::Keep) {
      if (g.ahead < 15 + 2.0 * ego.v && g.v_ahead < ego.v + 1) {            // blocked: look for a better lane
        int best = -1; double bestv = g.v_ahead + 1.5;
        for (int d : {-1, 1}) { int l = lane + d; if (l < 0 || l >= lanes) continue; Gap n = gap(o, l, ego.x);
          if (safe(n, ego.v) && n.v_ahead > bestv) { bestv = n.v_ahead; best = l; } }
        if (best >= 0) { target = best; mode = best > lane ? Mode::ChangeLeft : Mode::ChangeRight; t = 0;
          lat = Quintic(ego.y, ego.v * std::sin(ego.yaw), 0, target * LANE_W, 0, 0, 4.0); steer = Pid{0.35, 0.0, 0.25}; }
      }
    } else {
      t += DT; Gap n = gap(o, target, ego.x);
      if (n.ahead < g.ahead) { g.ahead = n.ahead; g.v_ahead = n.v_ahead; }
      if (t >= lat.T && std::fabs(ego.y - target * LANE_W) < 0.25) { lane = target; mode = Mode::Keep; }
    }
    double safe_gap = 6 + 1.5 * ego.v;                                        // speed planning: follow the car ahead
    if (g.ahead < 1e8) v_ref = std::min(V_MAX, std::max(0.0, g.v_ahead + 0.45 * (g.ahead - safe_gap)));
    double y_ref = mode == Mode::Keep ? lane * LANE_W : lat.pos(t), yd_ref = mode == Mode::Keep ? 0 : lat.vel(t);
    double yaw_ref = std::atan2(yd_ref, std::max(ego.v, 1.0));
    double st = steer.step(y_ref - ego.y) / std::max(ego.v, 5.0) * 4.0 + 1.6 * (yaw_ref - ego.yaw);
    double ac = speed.step(v_ref - ego.v);
    if (g.ahead < CAR_LEN + 6) ac = -6.0;                                    // emergency brake
    return {ac, st};
  }
};
struct Result { bool collided = false; double mean_speed = 0, max_lat_err = 0; int lane_changes = 0, steps = 0; };
inline Result simulate(unsigned seed, double seconds = 60, int lanes = 3) {
  std::mt19937 r(seed); std::uniform_real_distribution<double> u(0, 1);
  std::vector<Other> o; for (int l = 0; l < lanes; l++) { double x = -60 + 40 * u(r);
    for (int k = 0; k < 14; k++) { x += 28 + 70 * u(r); if (l == 1 && std::fabs(x) < 30) x = 35; o.push_back({x, 17 + 10 * u(r), l}); } }
  Car ego{0, LANE_W, 0, 22 + 6 * u(r)}; Planner p; Result res; Mode last = Mode::Keep; double vs = 0;
  int n = int(seconds / DT);
  for (int i = 0; i < n; i++) {
    auto a = p.step(ego, o, lanes); bicycle(ego, a[0], a[1]);
    for (auto& c : o) { Gap g = gap(o, c.lane, c.x + 0.01); double vr = c.v;        // others keep a gap to the car ahead
      double de = ego.x - c.x;                                                      // ... and they see the ego car too
      if (de > 0 && de < g.ahead && std::fabs(ego.y - c.lane * LANE_W) < LANE_W * 0.75) { g.ahead = de; g.v_ahead = ego.v; }
      if (g.ahead < 8 + 1.2 * c.v) vr = std::min(c.v, g.v_ahead);
      if (g.ahead < CAR_LEN + 4) vr = 0;
      c.v += std::clamp(vr - c.v, -3.0 * DT, 1.0 * DT); c.x += c.v * DT; }
    for (auto& c : o) if (std::fabs(c.x - ego.x) < CAR_LEN && std::fabs(c.lane * LANE_W - ego.y) < CAR_WID) res.collided = true;
    if (p.mode != last && p.mode != Mode::Keep) res.lane_changes++;
    last = p.mode;
    if (p.mode == Mode::Keep) res.max_lat_err = std::max(res.max_lat_err, std::fabs(ego.y - p.lane * LANE_W));
    if (ego.y < -LANE_W / 2 || ego.y > (lanes - 0.5) * LANE_W) res.collided = true;  // left the road
    vs += ego.v; res.steps++;
  }
  res.mean_speed = vs / n; return res;
}
}  // namespace hw
