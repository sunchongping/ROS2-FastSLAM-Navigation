#include "mapping_cpp_core/fastslam_core.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

using mapping_cpp_core::GridParticle;

void require(bool condition) {
  if (!condition) throw std::runtime_error("motion noise regression failed");
}

int main() {
  GridParticle p({}, {10, 1., -5., -5.}, {}, {});
  const std::array<double, 4> noise{0.2, 0.2, 0.02, 0.02};
  for (int i = 0; i < 100; ++i) p.move_odom(0., 0., 0., noise);
  require(p.pose.x == 0. && p.pose.y == 0. && p.pose.theta == 0.);
  p.move_odom(0., 2., 0., {0., 0., 0., 0.});
  require(p.pose.x == 2. && p.pose.y == 0. && p.pose.theta == 0.);
  // Pure rotations leave one of the rotational noise scales at zero.
  p.move_odom(0., 0., 0.1, noise);
  p.move_odom(0.1, 0., 0., noise);
  p.move_odom(-0.1, -0.2, -0.1, noise);
  require(std::isfinite(p.pose.x) && std::isfinite(p.pose.y) && std::isfinite(p.pose.theta));
  const auto before = p.pose;
  const auto rejects = [&](double r1, double t, double r2, std::array<double, 4> n) {
    bool rejected = false;
    try { p.move_odom(r1, t, r2, n); }
    catch (const std::invalid_argument &) { rejected = true; }
    require(rejected);
    require(p.pose.x == before.x && p.pose.y == before.y && p.pose.theta == before.theta);
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : {nan, inf, -inf}) {
    rejects(bad, 0., 0., noise);
    rejects(0., bad, 0., noise);
    rejects(0., 0., bad, noise);
  }
  for (int i = 0; i < 4; ++i) {
    for (double bad : {-0.1, nan, inf}) {
      auto n = noise;
      n[i] = bad;
      rejects(0., 0., 0., n);
    }
  }
  rejects(0., std::numeric_limits<double>::max(), 0., {2., 2., 2., 2.});
}
