#include "frontiers.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

namespace
{

// Split a cluster across its longest direction until it is small enough
void split(std::vector<Vec> cells, const FrontierParameters & p, std::vector<Frontier> & out)
{
  if (static_cast<int>(cells.size()) < p.min_cells) {
    return;
  }
  Vec mean = Vec::Zero();
  for (const Vec & c : cells) {
    mean += c / cells.size();
  }
  Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
  for (const Vec & c : cells) {
    covariance += (c - mean) * (c - mean).transpose();
  }
  const Eigen::JacobiSVD<Eigen::Matrix3f> svd(covariance, Eigen::ComputeFullU);
  const Vec axis = svd.matrixU().col(0);
  float low = 0.0f, high = 0.0f;
  for (const Vec & c : cells) {
    low = std::min(low, axis.dot(c - mean));
    high = std::max(high, axis.dot(c - mean));
  }
  if (high - low > p.max_size) {
    const float middle = 0.5f * (low + high);
    const auto second = std::partition(
      cells.begin(), cells.end(), [&](const Vec & c) {return axis.dot(c - mean) < middle;});
    split({cells.begin(), second}, p, out);
    split({second, cells.end()}, p, out);
    return;
  }
  const Vec centre = *std::min_element(
    cells.begin(), cells.end(), [&](const Vec & a, const Vec & b) {
      return (a - mean).squaredNorm() < (b - mean).squaredNorm();
    });
  out.push_back({std::move(cells), centre});
}

}  // namespace

std::vector<Frontier> find_frontiers(const Grid & grid, const FrontierParameters & p)
{
  // Coarser cells, without the single unknown voxels between the rays of a lidar
  Grid coarse;
  coarse.origin = grid.origin;
  coarse.resolution = p.coarse * grid.resolution;
  coarse.size = grid.size / p.coarse;
  coarse.voxels.resize(
    static_cast<size_t>(coarse.size.x()) * coarse.size.y() * coarse.size.z());
#pragma omp parallel for
  for (int x = 0; x < coarse.size.x(); ++x) {
    for (int y = 0; y < coarse.size.y(); ++y) {
      for (int z = 0; z < coarse.size.z(); ++z) {
        int free = 0;
        bool occupied = false;
        for (int i = 0; i < p.coarse * p.coarse * p.coarse; ++i) {
          const Cell d(i / (p.coarse * p.coarse), i / p.coarse % p.coarse, i % p.coarse);
          const Voxel v = grid.at(p.coarse * Cell(x, y, z) + d);
          free += v == Voxel::Free;
          occupied |= v == Voxel::Occupied;
        }
        coarse.voxels[coarse.index({x, y, z})] = occupied ? Voxel::Occupied :
          2 * free >= p.coarse * p.coarse * p.coarse ? Voxel::Free : Voxel::Unknown;
      }
    }
  }

  // Only to the sides, and only if there is more unknown space behind: gaps between the rays on the
  // floor and the ceiling, and small shadows, are not worth a visit
  static const Cell kSides[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};
  const auto wide = [&](const Cell & c) {
      int unknown = 0, all = 0;
      for (int j = 0; j < 27; ++j) {
        const Cell d = c + Cell(j / 9 - 1, j / 3 % 3 - 1, j % 3 - 1);
        if (coarse.inside(d)) {
          ++all;
          unknown += coarse.at(d) == Voxel::Unknown;
        }
      }
      return unknown >= p.min_unknown * all;
    };
  std::vector<char> frontier(coarse.voxels.size());
#pragma omp parallel for
  for (int x = 0; x < coarse.size.x(); ++x) {
    for (int y = 0; y < coarse.size.y(); ++y) {
      for (int z = 0; z < coarse.size.z(); ++z) {
        const Cell c(x, y, z);
        for (const Cell & d : kSides) {
          frontier[coarse.index(c)] |= coarse.at(c) == Voxel::Free && coarse.inside(c + d) &&
            coarse.at(c + d) == Voxel::Unknown && wide(c + d);
        }
      }
    }
  }

  std::vector<Frontier> out;
  for (int i = 0; i < static_cast<int>(frontier.size()); ++i) {
    if (!frontier[i]) {
      continue;
    }
    frontier[i] = false;
    const int yz = coarse.size.y() * coarse.size.z();
    std::vector<Cell> cells{{i / yz, i % yz / coarse.size.z(), i % coarse.size.z()}};
    for (size_t k = 0; k < cells.size(); ++k) {
      for (int j = 0; j < 27; ++j) {
        const Cell next = cells[k] + Cell(j / 9 - 1, j / 3 % 3 - 1, j % 3 - 1);
        if (coarse.inside(next) && frontier[coarse.index(next)]) {
          frontier[coarse.index(next)] = false;
          cells.push_back(next);
        }
      }
    }
    std::vector<Vec> positions;
    for (const Cell & c : cells) {
      positions.push_back(coarse.centre(c));
    }
    split(std::move(positions), p, out);
  }
  return out;
}

std::vector<Candidate> find_candidates(
  const Robot & robot, const Roadmap & roadmap, const Roadmap::Tree & from_robot, float yaw,
  float min_distance)
{
  constexpr float kSpacing = 0.4f, kApproach = 0.6f;
  const size_t root = std::min_element(from_robot.time.begin(), from_robot.time.end()) -
    from_robot.time.begin();
  std::map<std::tuple<int, int, int>, int> cubes;  // the node of each cube that is reached first
  for (size_t i = 0; i < roadmap.nodes.size(); ++i) {
    if (std::isfinite(from_robot.time[i]) &&
      (roadmap.nodes[i] - roadmap.nodes[root]).norm() > min_distance)
    {
      const Cell c = (roadmap.nodes[i] / kSpacing).array().floor().cast<int>();
      const auto [it, added] = cubes.try_emplace({c.x(), c.y(), c.z()}, i);
      if (!added && from_robot.time[i] < from_robot.time[it->second]) {
        it->second = i;
      }
    }
  }
  std::vector<Candidate> out;
  for (const auto & [cube, node] : cubes) {
    int before = node;
    while (from_robot.parent[before] >= 0 &&
      (roadmap.nodes[before] - roadmap.nodes[node]).norm() < kApproach)
    {
      before = from_robot.parent[before];
    }
    const Vec d = roadmap.nodes[node] - roadmap.nodes[before];
    const float heading = d.head<2>().norm() > 0.5f * kApproach ? std::atan2(d.y(), d.x()) : yaw;
    const float tilt = std::sin(robot.lidar_pitch);
    out.push_back({node, roadmap.nodes[node] + Vec(0, 0, robot.sensor_height),
        Vec(tilt * std::cos(heading), tilt * std::sin(heading), std::cos(robot.lidar_pitch))});
  }
  return out;
}

namespace
{

bool is_excluded(const Vec & eye, const std::vector<Vec> & excluded)
{
  return std::any_of(excluded.begin(), excluded.end(), [&](const Vec & p) {
             return (p - eye).norm() < 0.8f;
           });
}

}  // namespace

std::vector<Candidate> find_edges(
  const std::vector<Candidate> & candidates, const Roadmap & roadmap, const Grid & grid,
  const Terrain & terrain)
{
  constexpr int kDirections = 8;
  constexpr float kAhead = 0.6f, kHeight = 0.4f;
  std::vector<Candidate> out;
  for (const Candidate & c : candidates) {
    const Vec & ground = roadmap.nodes[c.node];
    for (int i = 0; i < kDirections; ++i) {
      const float angle = 2.0f * static_cast<float>(M_PI) * i / kDirections;
      const Vec p = ground + kAhead * Vec(std::cos(angle), std::sin(angle), 0.0f);
      const Cell cell = grid.cell(p);
      const Vec up(0.0f, 0.0f, kHeight);
      // The next ground may be higher, with known space below
      bool unknown = false;
      for (float h = 0.0f; h < kHeight; h += grid.resolution) {
        const Cell above = grid.cell(p + Vec(0.0f, 0.0f, h));
        unknown |= grid.inside(above) && grid.at(above) == Voxel::Unknown;
      }
      if (unknown && terrain.find(cell.x(), cell.y(), p.z(), kHeight) < 0 &&
        grid.visible(ground + up, p + up))
      {
        out.push_back(c);
        break;
      }
    }
  }
  return out;
}

int find_edge(
  const Frontier & frontier, const std::vector<Candidate> & edges,
  const std::vector<Vec> & excluded)
{
  int best = -1;
  float closest = 3.0f;
  for (const Candidate & c : edges) {
    const float distance = (c.eye - frontier.centre).norm();
    const bool below = frontier.centre.z() < c.eye.z() - 0.6f;  // on another floor
    if (distance < closest && !below && !is_excluded(c.eye, excluded)) {
      closest = distance;
      best = c.node;
    }
  }
  return best;
}

int find_viewpoint(
  const Frontier & frontier, const Robot & robot, const std::vector<Candidate> & candidates,
  const Roadmap::Tree & from_robot, const std::vector<Vec> & excluded, const Grid & grid,
  float min_share)
{
  constexpr size_t kSamples = 16;
  constexpr float kMinDistance = 0.8f;
  // Rays that go up steeply may leave the building, and without a hit they do not clear any space
  constexpr float kMaxSlope = 0.5f;
  std::vector<Vec> targets;
  const size_t stride = std::max<size_t>(1, frontier.cells.size() / kSamples);
  for (size_t i = 0; i < frontier.cells.size(); i += stride) {
    targets.push_back(frontier.cells[i]);
  }
  int best = -1;
  float best_score = 0.0f;
  for (const Candidate & c : candidates) {
    const float distance = (c.eye - frontier.centre).norm();
    const float cost = 0.01f * from_robot.time[c.node];
    if (distance < kMinDistance || distance > robot.view_range ||
      (best >= 0 && 1.0f - cost <= best_score) ||
      is_excluded(c.eye, excluded))
    {
      continue;
    }
    int seen = 0;
    for (const Vec & t : targets) {
      const Vec d = (t - c.eye).normalized();
      const float elevation = std::asin(std::clamp(c.axis.dot(d), -1.0f, 1.0f));
      seen += std::abs(d.z()) < kMaxSlope && elevation > robot.min_elevation &&
        elevation < robot.max_elevation && grid.visible(c.eye, t);
    }
    const float share = static_cast<float>(seen) / targets.size();
    if (share >= min_share && (best < 0 || share - cost > best_score)) {
      best = c.node;
      best_score = share - cost;
    }
  }
  return best;
}
