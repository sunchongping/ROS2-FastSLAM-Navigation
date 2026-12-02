#include "mapping_cpp_core/fastslam_core.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using mapping_cpp_core::GridSpec;
using mapping_cpp_core::Pose2D;

inline double normalize_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline bool in_bounds(int gx, int gy, int size) {
  return gx >= 0 && gx < size && gy >= 0 && gy < size;
}

inline std::pair<int, int> world_to_grid(double wx, double wy,
                                         const GridSpec &spec) {
  int gx = static_cast<int>(std::floor((wx - spec.origin_x) / spec.resolution));
  int gy = static_cast<int>(std::floor((wy - spec.origin_y) / spec.resolution));
  return {gx, gy};
}

Pose2D apply_odom_delta(const Pose2D &pose, double dr1, double dt, double dr2) {
  Pose2D updated{};
  updated.x = pose.x + dt * std::cos(pose.theta + dr1);
  updated.y = pose.y + dt * std::sin(pose.theta + dr1);
  updated.theta = normalize_angle(pose.theta + dr1 + dr2);
  return updated;
}

} // namespace

namespace mapping_cpp_core {

double log_odds_to_prob(double l) {
  return 1.0 / (1.0 + std::exp(-l));
}

GridParticle::GridParticle(const Pose2D &pose, const GridSpec &grid_spec,
                           const SensorModel &sensor_model,
                           const ScanParams &scan_params)
    : pose(pose), grid_spec_(grid_spec), sensor_model_(sensor_model),
      scan_params_(scan_params) {
  grid.resize(static_cast<std::size_t>(grid_spec.size * grid_spec.size), 0.0f);
}

void GridParticle::move_odom(double dr1, double dt, double dr2,
                             const std::array<double, 4> &noise) {
  if (!std::isfinite(dr1) || !std::isfinite(dt) || !std::isfinite(dr2)) {
    throw std::invalid_argument("move_odom: dr1, dt and dr2 must be finite");
  }
  for (std::size_t i = 0; i < noise.size(); ++i) {
    if (!std::isfinite(noise[i]) || noise[i] < 0.0) {
      throw std::invalid_argument("move_odom: noise[" + std::to_string(i) +
                                  "] must be finite and non-negative");
    }
  }
  static thread_local std::mt19937 rng{std::random_device{}()};

  const double a1 = noise[0];
  const double a2 = noise[1];
  const double a3 = noise[2];
  const double a4 = noise[3];

  const double std_r1 = a1 * std::abs(dr1) + a2 * std::abs(dt);
  const double std_t = a3 * std::abs(dt) + a4 * (std::abs(dr1) + std::abs(dr2));
  const double std_r2 = a1 * std::abs(dr2) + a2 * std::abs(dt);

  // Check all scales before sampling or changing the particle pose.
  if (!std::isfinite(std_r1) || !std::isfinite(std_t) ||
      !std::isfinite(std_r2)) {
    throw std::invalid_argument("move_odom: computed noise standard deviation is not finite");
  }
  const auto sample_noise = [](double stddev) {
    // Zero variance is deterministic; normal_distribution requires stddev > 0.
    if (stddev == 0.0) {
      return 0.0;
    }
    return std::normal_distribution<double>(0.0, stddev)(rng);
  };

  const double delta_r1_hat = dr1 + sample_noise(std_r1);
  const double delta_t_hat = dt + sample_noise(std_t);
  const double delta_r2_hat = dr2 + sample_noise(std_r2);

  pose = apply_odom_delta(pose, delta_r1_hat, delta_t_hat, delta_r2_hat);
}

double GridParticle::update_grid_and_weight(const std::vector<float> &ranges,
                                            double angle_min,
                                            double angle_increment,
                                            double range_min, double range_max) {
  if (ranges.empty()) {
    weight = 1e-9;
    return weight;
  }

  const auto [robot_gx, robot_gy] = world_to_grid(pose.x, pose.y, grid_spec_);
  if (!in_bounds(robot_gx, robot_gy, grid_spec_.size)) {
    weight = 1e-9;
    return weight;
  }

  const double l_occ = sensor_model_.l_occ;
  const double l_free = sensor_model_.l_free;
  const double l_min = sensor_model_.l_min;
  const double l_max = sensor_model_.l_max;
  const double z_rand_term =
      sensor_model_.z_rand / std::max(range_max, 1e-3);

  const int max_skip = std::max(scan_params_.ray_skip, 1);
  const int min_skip_base = std::max(scan_params_.center_ray_skip_min, 1);

  double log_sum = 0.0;
  int likelihood_count = 0;

  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double rel_angle = angle_min + static_cast<double>(i) * angle_increment;
    const double rel_centered =
        normalize_angle(rel_angle - scan_params_.front_view_center);

    if (std::abs(rel_centered) >= scan_params_.front_view_half_angle) {
      continue;
    }

    const double alpha = std::abs(rel_centered) /
                         std::max(scan_params_.front_view_half_angle, 1e-9);
    const double alpha_weighted = std::pow(alpha, scan_params_.ray_density_decay_power);
    const int local_skip =
        min_skip_base +
        static_cast<int>(alpha_weighted * static_cast<double>(max_skip - min_skip_base));
    if (local_skip > 1 && (static_cast<int>(i) % local_skip != 0)) {
      continue;
    }

    const double r = static_cast<double>(ranges[i]);
    if (!std::isfinite(r)) {
      continue;
    }
    if (r < range_min || r > range_max) {
      continue;
    }

    const double rel_angle_with_offset = rel_angle + scan_params_.sensor_yaw_offset;
    const double absolute_angle = pose.theta + rel_angle_with_offset;
    const double end_x = pose.x + r * std::cos(absolute_angle);
    const double end_y = pose.y + r * std::sin(absolute_angle);

    const auto [end_gx, end_gy] = world_to_grid(end_x, end_y, grid_spec_);
    if (!in_bounds(end_gx, end_gy, grid_spec_.size)) {
      continue;
    }

    const int end_idx = end_gy * grid_spec_.size + end_gx;
    const float log_odds_val = grid[end_idx];
    const double p_occ =
        (std::abs(log_odds_val) < 0.5) ? 0.3 : log_odds_to_prob(log_odds_val);
    const double p_hit = sensor_model_.z_hit * p_occ + z_rand_term;
    log_sum += std::log(std::max(p_hit, 1e-12));
    ++likelihood_count;

    int x0 = robot_gx;
    int y0 = robot_gy;
    int x1 = end_gx;
    int y1 = end_gy;

    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int sx = (x0 < x1) ? 1 : -1;
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    int x = x0;
    int y = y0;

    while (true) {
      if (x == x1 && y == y1) {
        break;
      }
      if (in_bounds(x, y, grid_spec_.size)) {
        const int idx = y * grid_spec_.size + x;
        grid[idx] = std::clamp(grid[idx] + static_cast<float>(l_free),
                               static_cast<float>(l_min),
                               static_cast<float>(l_max));
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x += sx;
      }
      if (e2 <= dx) {
        err += dx;
        y += sy;
      }
    }

    if (in_bounds(end_gx, end_gy, grid_spec_.size)) {
      grid[end_idx] = std::clamp(grid[end_idx] + static_cast<float>(l_occ),
                                 static_cast<float>(l_min),
                                 static_cast<float>(l_max));
    }
  }

  if (likelihood_count == 0) {
    weight = 1e-6;
  } else {
    const double avg_log = log_sum / static_cast<double>(likelihood_count);
    weight = std::exp(avg_log);
  }
  return weight;
}

FastSlamCore::FastSlamCore(int num_particles, const GridSpec &grid_spec,
                           const SensorModel &sensor_model,
                           const ScanParams &scan_params,
                           const Pose2D &initial_pose)
    : num_particles_(num_particles), grid_spec_(grid_spec),
      sensor_model_(sensor_model), scan_params_(scan_params),
      best_fused_(initial_pose, grid_spec, sensor_model, scan_params) {
  if (num_particles_ <= 0) {
    throw std::invalid_argument("num_particles must be positive");
  }

  particles_.reserve(static_cast<std::size_t>(num_particles_));
  for (int i = 0; i < num_particles_; ++i) {
    particles_.emplace_back(initial_pose, grid_spec_, sensor_model_, scan_params_);
  }

  weights_.assign(static_cast<std::size_t>(num_particles_),
                  1.0 / static_cast<double>(num_particles_));
  has_best_ = true;
}

void FastSlamCore::predict(double dr1, double dt, double dr2,
                           const std::array<double, 4> &noise) {
  for (auto &p : particles_) {
    p.move_odom(dr1, dt, dr2, noise);
  }
}

void FastSlamCore::propagate_best_pose(double dr1, double dt, double dr2) {
  best_fused_.pose = apply_odom_delta(best_fused_.pose, dr1, dt, dr2);
}

void FastSlamCore::process_scan(const std::vector<float> &ranges,
                                double angle_min, double angle_increment,
                                double range_min, double range_max) {
  std::vector<double> new_weights;
  new_weights.reserve(particles_.size());

  for (auto &p : particles_) {
    new_weights.push_back(
        p.update_grid_and_weight(ranges, angle_min, angle_increment, range_min,
                                 range_max));
  }

  double total = std::accumulate(new_weights.begin(), new_weights.end(), 0.0);
  if (total <= 1e-20 || !std::isfinite(total)) {
    const double uniform_w = 1.0 / static_cast<double>(particles_.size());
    weights_.assign(particles_.size(), uniform_w);
  } else {
    weights_.resize(new_weights.size());
    for (std::size_t i = 0; i < new_weights.size(); ++i) {
      weights_[i] = new_weights[i] / total;
    }
  }

  // Fuse best estimate
  const std::size_t grid_len =
      static_cast<std::size_t>(grid_spec_.size * grid_spec_.size);
  std::vector<float> fused_grid(grid_len, 0.0f);

  double mean_x = 0.0;
  double mean_y = 0.0;
  double sin_sum = 0.0;
  double cos_sum = 0.0;

  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const double w = weights_[i];
    const auto &p = particles_[i];
    mean_x += w * p.pose.x;
    mean_y += w * p.pose.y;
    sin_sum += w * std::sin(p.pose.theta);
    cos_sum += w * std::cos(p.pose.theta);

    for (std::size_t idx = 0; idx < grid_len; ++idx) {
      fused_grid[idx] += static_cast<float>(w * static_cast<double>(p.grid[idx]));
    }
  }

  const double mean_theta = std::atan2(sin_sum, cos_sum);

  best_fused_.pose = Pose2D{mean_x, mean_y, mean_theta};
  best_fused_.grid.swap(fused_grid);
  best_fused_.weight = 1.0;
  has_best_ = true;
}

void FastSlamCore::resample() {
  static thread_local std::mt19937 rng{std::random_device{}()};

  if (weights_.size() != particles_.size()) {
    return;
  }

  std::vector<int> idxs(particles_.size());
  const double step = 1.0 / static_cast<double>(particles_.size());
  std::uniform_real_distribution<double> uni(0.0, step);
  const double r = uni(rng);

  double c = weights_[0];
  std::size_t i = 0;
  for (std::size_t m = 0; m < particles_.size(); ++m) {
    const double u = r + static_cast<double>(m) * step;
    while (u > c && i + 1 < weights_.size()) {
      ++i;
      c += weights_[i];
    }
    idxs[m] = static_cast<int>(i);
  }

  std::vector<GridParticle> new_particles;
  new_particles.reserve(particles_.size());
  for (int idx : idxs) {
    new_particles.push_back(particles_[static_cast<std::size_t>(idx)]);
  }

  particles_.swap(new_particles);
  const double uniform_w = 1.0 / static_cast<double>(particles_.size());
  weights_.assign(particles_.size(), uniform_w);
}

Pose2D FastSlamCore::last_best_pose() const {
  if (!has_best_ || best_fused_.grid.empty()) {
    if (!particles_.empty()) {
      return particles_.front().pose;
    }
    return Pose2D{};
  }
  return best_fused_.pose;
}

const std::vector<float> &FastSlamCore::last_best_grid() const {
  if (!has_best_ || best_fused_.grid.empty()) {
    return particles_.front().grid;
  }
  return best_fused_.grid;
}

std::vector<int8_t> FastSlamCore::occupancy_grid_data() const {
  const auto &grid_ref = last_best_grid();
  std::vector<int8_t> data(grid_ref.size(), -1);

  for (std::size_t idx = 0; idx < grid_ref.size(); ++idx) {
    const float l = grid_ref[idx];
    if (std::abs(l) < 1e-3f) {
      data[idx] = -1;
    } else {
      const double p = log_odds_to_prob(l);
      const int8_t val =
          static_cast<int8_t>(std::lround(std::clamp(p, 0.0, 1.0) * 100.0));
      data[idx] = val;
    }
  }
  return data;
}

} // namespace mapping_cpp_core
