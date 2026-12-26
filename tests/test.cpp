#include "../src/planner.hpp"
#include <cstdio>
static int fails = 0, total = 0;
#define CHECK(name, cond) do { total++; if (!(cond)) { fails++; std::printf("FAIL %s\n", name); } } while (0)
int main() {
  using namespace hw;
  Quintic q(1, 2, 0.5, 7, -1, 0.2, 3.0);
  CHECK("quintic start position", std::fabs(q.pos(0) - 1) < 1e-9);
  CHECK("quintic start speed", std::fabs(q.vel(0) - 2) < 1e-9);
  CHECK("quintic end position", std::fabs(q.pos(3) - 7) < 1e-9);
  CHECK("quintic end speed", std::fabs(q.vel(3) + 1) < 1e-9);
  CHECK("quintic holds after the end", std::fabs(q.pos(9) - 7) < 1e-9);
  Car c{0, 0, 0, 10}; bicycle(c, 0, 0);
  CHECK("bicycle straight line", std::fabs(c.x - 0.5) < 1e-9 && std::fabs(c.y) < 1e-12);
  Car d{0, 0, 0, 10}; for (int i = 0; i < 20; i++) bicycle(d, 0, 0.1);
  CHECK("bicycle turns left on positive steer", d.y > 0 && d.yaw > 0);
  Car e{0, 0, 0, 30.9}; for (int i = 0; i < 100; i++) bicycle(e, 3, 0);
  CHECK("speed is capped", e.v <= V_MAX + 1e-9);
  Pid p{1, 0, 0}; CHECK("pid sign", p.step(2.0) > 0 && p.step(-2.0) < 0);
  std::vector<Other> o{{20, 15, 1}, {-8, 25, 1}, {50, 20, 0}};
  Gap g = gap(o, 1, 0); CHECK("gap ahead and behind", std::fabs(g.ahead - 20) < 1e-9 && std::fabs(g.behind - 8) < 1e-9);
  CHECK("unsafe when a fast car is close behind", !Planner::safe(gap(o, 1, 0), 20));
  CHECK("empty lane is safe", Planner::safe(gap(o, 2, 0), 20));
  Planner pl; Car ego{0, LANE_W, 0, 25}; std::vector<Other> slow{{25, 12, 1}};
  for (int i = 0; i < 200; i++) { auto a = pl.step(ego, slow, 3); bicycle(ego, a[0], a[1]); slow[0].x += slow[0].v * DT; }
  CHECK("changes lane around a slow car", pl.lane != 1 || pl.mode != Mode::Keep);
  Result r = simulate(42, 20); CHECK("simulation runs the asked number of steps", r.steps == 400);
  CHECK("same seed gives the same run", simulate(7, 10).mean_speed == simulate(7, 10).mean_speed);
  std::printf("%d of %d checks passed\n", total - fails, total); return fails ? 1 : 0;
}
