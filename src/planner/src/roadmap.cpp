#include "roadmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace
{

constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr float kComfort = 0.3f;  // paths keep this distance in addition to the radius, if possible

}  // namespace

int Roadmap::nearest(const Vec & position, float max_distance) const
{
  int best = -1;
  float distance = max_distance;
  for (size_t i = 0; i < nodes.size(); ++i) {
    const float d = (nodes[i] - position).norm();
    if (d < distance) {
      distance = d;
      best = i;
    }
  }
  return best;
}

Roadmap::Tree Roadmap::shortest_paths(int from) const
{
  Tree tree{std::vector<float>(nodes.size(), kInfinity), std::vector<int>(nodes.size(), -1)};
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  tree.time[from] = 0.0f;
  queue.emplace(0.0f, from);
  while (!queue.empty()) {
    const auto [time, node] = queue.top();
    queue.pop();
    if (time > tree.time[node]) {
      continue;
    }
    for (const Edge & e : edges[node]) {
      if (time + e.time < tree.time[e.to]) {
        tree.time[e.to] = time + e.time;
        tree.parent[e.to] = node;
        queue.emplace(tree.time[e.to], e.to);
      }
    }
  }
  return tree;
}

int Roadmap::find(float x, float y, float z, float tolerance) const
{
  const int cx = std::floor((x - origin_.x()) / spacing_);
  const int cy = std::floor((y - origin_.y()) / spacing_);
  if (cx < 0 || cy < 0 || cx >= size_x_ || cy >= size_y_) {
    return -1;
  }
  int best = -1;
  for (int i : columns_[cx * size_y_ + cy]) {
    if (std::abs(nodes[i].z() - z) <= tolerance) {
      tolerance = std::abs(nodes[i].z() - z);
      best = i;
    }
  }
  return best;
}

bool Roadmap::straight(int from, int to) const
{
  const Vec d = nodes[to] - nodes[from];
  const int steps = std::ceil(d.norm() / (0.5f * spacing_));
  const float allowed = std::max(penalty_[from], penalty_[to]) + 0.1f;
  for (int i = 1; i < steps; ++i) {
    const Vec p = nodes[from] + d * (static_cast<float>(i) / steps);
    const int node = find(p.x(), p.y(), p.z(), 0.15f);
    if (node < 0 || penalty_[node] > allowed) {
      return false;
    }
  }
  return true;
}

std::vector<Vec> Roadmap::path(const Tree & tree, int to) const
{
  std::vector<int> all;
  for (int i = to; i >= 0; i = tree.parent[i]) {
    all.push_back(i);
  }
  std::reverse(all.begin(), all.end());
  std::vector<Vec> out{nodes[all[0]]};
  for (size_t i = 0; i + 1 < all.size(); ) {
    size_t next = i + 1;
    while (next + 1 < all.size() && (nodes[all[next + 1]] - nodes[all[i]]).norm() < 4.0f &&
      straight(all[i], all[next + 1]))
    {
      ++next;
    }
    out.push_back(nodes[all[next]]);
    i = next;
  }
  return out;
}

namespace
{

// Distance in voxels to the nearest obstacle, up to a limit, at the height of a ground robot
class Clearance
{
public:
  Clearance(const Grid & grid, float distance)
  : grid_(grid), size_(grid.size.z() + 1), occupied_(
      static_cast<size_t>(grid.size.x()) * grid.size.y() * size_, 0)
  {
#pragma omp parallel for
    for (int x = 0; x < grid.size.x(); ++x) {
      for (int y = 0; y < grid.size.y(); ++y) {
        for (int z = 0; z < grid.size.z(); ++z) {
          occupied_[at(x, y) + z + 1] =
            occupied_[at(x, y) + z] + (grid.voxels[grid.index({x, y, z})] == Voxel::Occupied);
        }
      }
    }
    const int reach = std::ceil(distance / grid.resolution);
    for (int dx = -reach; dx <= reach; ++dx) {
      for (int dy = -reach; dy <= reach; ++dy) {
        disc_.push_back({dx, dy, grid.resolution * std::sqrt(float(dx * dx + dy * dy))});
      }
    }
    std::sort(disc_.begin(), disc_.end(), [](auto & a, auto & b) {return a.distance < b.distance;});
  }

  float operator()(const Surface & s, float low, float high) const
  {
    const int a = std::clamp<int>(
      std::ceil((s.z + low - grid_.origin.z()) / grid_.resolution), 0, size_ - 1);
    const int b = std::clamp<int>(
      std::ceil((s.z + high - grid_.origin.z()) / grid_.resolution), a, size_ - 1);
    for (const auto & o : disc_) {
      const int x = s.x + o.dx, y = s.y + o.dy;
      if (x >= 0 && y >= 0 && x < grid_.size.x() && y < grid_.size.y() &&
        occupied_[at(x, y) + b] > occupied_[at(x, y) + a])
      {
        return o.distance;
      }
    }
    return kInfinity;
  }

private:
  size_t at(int x, int y) const {return (static_cast<size_t>(x) * grid_.size.y() + y) * size_;}

  struct Offset {int dx, dy; float distance;};
  const Grid & grid_;
  const int size_;
  std::vector<int> occupied_;  // in the column, below each voxel
  std::vector<Offset> disc_;
};

}  // namespace

Roadmap make_roadmap(const Robot & robot, const Grid & grid, const Terrain & terrain)
{
  Roadmap map;
  map.origin_ = grid.origin;
  const auto cost_factor = [&](float clearance) {
      return 1.0f + 2.0f * std::clamp((robot.radius + kComfort - clearance) / kComfort, 0.0f, 1.0f);
    };

  if (robot.aerial) {
    constexpr int kStep = 2;  // voxels between the nodes
    map.spacing_ = kStep * grid.resolution;
    map.size_x_ = grid.size.x() / kStep;
    map.size_y_ = grid.size.y() / kStep;
    const int low = std::max(0, grid.cell({0, 0, robot.min_z + robot.radius}).z());
    const int high = std::min(grid.size.z() - 1, grid.cell({0, 0, robot.max_z - robot.radius}).z());
    struct Offset {Cell d; float distance;};
    std::vector<Offset> ball;
    const int reach = std::ceil((robot.radius + kComfort) / grid.resolution);
    for (int x = -reach; x <= reach; ++x) {
      for (int y = -reach; y <= reach; ++y) {
        for (int z = -reach; z <= reach; ++z) {
          ball.push_back({{x, y, z}, grid.resolution * std::sqrt(float(x * x + y * y + z * z))});
        }
      }
    }
    std::sort(ball.begin(), ball.end(), [](auto & a, auto & b) {return a.distance < b.distance;});
    std::vector<std::vector<std::pair<Vec, float>>> found(map.size_x_ * map.size_y_);
#pragma omp parallel for schedule(dynamic, 4)
    for (int x = 0; x < map.size_x_; ++x) {
      for (int y = 0; y < map.size_y_; ++y) {
        for (int z = low; z <= high; z += kStep) {
          const Cell c(kStep * x, kStep * y, z);
          if (grid.at(c) != Voxel::Free) {
            continue;
          }
          float clearance = kInfinity;
          for (const auto & o : ball) {
            const Voxel v = grid.at(c + o.d);
            // Unknown space may be close, or the robot would never get to a frontier
            if (v == Voxel::Occupied || (v == Voxel::Unknown && o.distance < 0.15f)) {
              clearance = o.distance;
              break;
            }
          }
          if (clearance >= robot.radius) {
            found[x * map.size_y_ + y].emplace_back(grid.centre(c), cost_factor(clearance));
          }
        }
      }
    }
    map.columns_.resize(found.size());
    for (size_t c = 0; c < found.size(); ++c) {
      for (const auto & [position, penalty] : found[c]) {
        map.columns_[c].push_back(map.nodes.size());
        map.nodes.push_back(position);
        map.penalty_.push_back(penalty);
      }
    }
  } else {
    map.spacing_ = grid.resolution;
    map.size_x_ = grid.size.x();
    map.size_y_ = grid.size.y();
    map.columns_.resize(map.size_x_ * map.size_y_);
    const Clearance clearance(grid, robot.radius + kComfort);
    std::vector<float> distance(terrain.surfaces.size());
#pragma omp parallel for schedule(dynamic, 256)
    for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
      const Surface & s = terrain.surfaces[i];
      if (s.kind == Ground::Flat || (s.kind == Ground::Stairs && robot.stairs)) {
        // The next steps of the stairs are not obstacles
        const float low = robot.stairs ? 2.0f * robot.max_step : robot.max_step + 0.05f;
        distance[i] = clearance(s, low, robot.sensor_height + 0.1f);
      }
    }
    for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
      if (distance[i] >= robot.radius) {
        const Surface & s = terrain.surfaces[i];
        map.columns_[s.x * map.size_y_ + s.y].push_back(map.nodes.size());
        map.nodes.push_back(terrain.position(i));
        map.penalty_.push_back(
          cost_factor(distance[i]) * (s.kind == Ground::Stairs ? 1.5f : 1.0f));
      }
    }
  }

  // Connect the neighbours
  map.edges.resize(map.nodes.size());
#pragma omp parallel for schedule(dynamic, 256)
  for (size_t i = 0; i < map.nodes.size(); ++i) {
    const Vec & p = map.nodes[i];
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = robot.aerial ? -1 : 0; dz <= (robot.aerial ? 1 : 0); ++dz) {
          if (!dx && !dy && !dz) {
            continue;
          }
          const int j = map.find(
            p.x() + dx * map.spacing_, p.y() + dy * map.spacing_, p.z() + dz * map.spacing_,
            robot.aerial ? 0.01f : robot.max_step);
          if (j >= 0) {
            const float factor = 0.5f * (map.penalty_[i] + map.penalty_[j]);
            map.edges[i].push_back({j, factor * (map.nodes[j] - p).norm() / robot.speed});
          }
        }
      }
    }
  }
  return map;
}
