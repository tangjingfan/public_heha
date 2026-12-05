#include "frontiers.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>

namespace
{

constexpr std::pair<int, int> kSides[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};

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

// Surfaces of connected ground that is large enough. The top of a table is not.
std::vector<char> find_ground(const Terrain & terrain, const FrontierParameters & p)
{
  const float cell = terrain.columns.resolution * terrain.columns.resolution;
  std::vector<char> done(terrain.surfaces.size()), ground(terrain.surfaces.size());
  for (size_t seed = 0; seed < terrain.surfaces.size(); ++seed) {
    if (done[seed]) {
      continue;
    }
    std::vector<int> region{static_cast<int>(seed)};
    done[seed] = true;
    int walkable = 0;
    for (size_t i = 0; i < region.size(); ++i) {
      const Surface & s = terrain.surfaces[region[i]];
      walkable += s.kind != Ground::Obstacle;
      for (const auto & [dx, dy] : kSides) {
        const int next = terrain.find(s.x + dx, s.y + dy, s.z, p.max_step);
        if (next >= 0 && !done[next]) {
          done[next] = true;
          region.push_back(next);
        }
      }
    }
    if (walkable * cell >= p.min_ground) {
      for (int r : region) {
        ground[r] = true;
      }
    }
  }
  return ground;
}

constexpr float kTolerance = 0.3f;  // between a surface and a height
constexpr float kBodyLow = 0.3f, kBodyHigh = 1.0f;  // where a robot is, above the ground
constexpr int kMinFree = 2;  // voxels in a column for its space to be seen
constexpr float kBelow = 0.25f;  // space below the ground that is not seen if there is ground

// Free if the ground at this height was seen, or if a ray of the lidar went through where a robot
// would be. Not where the space just below was seen to be empty: there is no ground to stand on
// there, such as above the rooms of the floor below, or in a stairwell.
int8_t classify(const Grid & grid, int x, int y, float base, bool ground)
{
  const auto level = [&](float z) {
      return static_cast<int>(std::floor((z - grid.origin.z()) / grid.resolution));
    };
  int free = 0;
  for (int k = level(base + kBodyLow); k <= level(base + kBodyHigh); ++k) {
    const Voxel v = grid.at({x, y, k});
    if (v == Voxel::Occupied) {
      return FloorMap::kOccupied;
    }
    free += v == Voxel::Free;
  }
  if (ground) {
    return FloorMap::kFree;
  }
  bool empty_below = true;
  for (int k = level(base - kBelow); k < level(base); ++k) {
    empty_below &= grid.at({x, y, k}) == Voxel::Free;
  }
  if (empty_below) {
    return FloorMap::kOccupied;
  }
  return free >= kMinFree ? FloorMap::kFree : FloorMap::kUnknown;
}

// Heights of the floors: flat ground with a large area at about the same height
std::vector<float> find_floors(
  const Terrain & terrain, const std::vector<char> & ground, const FrontierParameters & p)
{
  constexpr float kBin = 0.1f, kMinBin = 1.0f;  // m, m2: less is a step, or a landing
  constexpr int kGap = 3;                        // bins, between the heights of one floor
  const float cell = terrain.columns.resolution * terrain.columns.resolution;
  std::map<int, float> area;
  for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
    if (ground[i] && terrain.surfaces[i].kind == Ground::Flat) {
      area[std::lround(terrain.surfaces[i].z / kBin)] += cell;
    }
  }
  std::vector<float> floors;
  float sum = 0.0f, moment = 0.0f;
  int last = 0;
  const auto flush = [&]() {
      if (sum >= p.min_floor) {
        floors.push_back(moment / sum);
      }
      sum = moment = 0.0f;
    };
  for (const auto & [bin, a] : area) {
    if (a < kMinBin) {
      continue;
    }
    if (sum > 0.0f && bin - last > kGap) {
      flush();
    }
    sum += a;
    moment += a * bin * kBin;
    last = bin;
  }
  flush();
  return floors;
}

using Cells = std::vector<std::tuple<int, int, float>>;  // column, height of the ground

// Clusters of neighbouring cells at about the same height
std::vector<Cells> cluster(const Cells & cells, const FrontierParameters & p)
{
  constexpr int kReach = 2;
  std::map<std::pair<int, int>, std::vector<int>> index;
  for (size_t i = 0; i < cells.size(); ++i) {
    index[{std::get<0>(cells[i]), std::get<1>(cells[i])}].push_back(i);
  }
  std::vector<char> done(cells.size());
  std::vector<Cells> out;
  for (size_t seed = 0; seed < cells.size(); ++seed) {
    if (done[seed]) {
      continue;
    }
    done[seed] = true;
    Cells members{cells[seed]};
    for (size_t i = 0; i < members.size(); ++i) {
      const auto [x, y, z] = members[i];
      for (int dx = -kReach; dx <= kReach; ++dx) {
        for (int dy = -kReach; dy <= kReach; ++dy) {
          const auto found = index.find({x + dx, y + dy});
          if (found == index.end()) {
            continue;
          }
          for (int next : found->second) {
            if (!done[next] && std::abs(std::get<2>(cells[next]) - z) < 2.0f * p.max_step) {
              done[next] = true;
              members.push_back(cells[next]);
            }
          }
        }
      }
    }
    out.push_back(std::move(members));
  }
  return out;
}

// The heights that belong to a floor: half way to the floors below and above
struct Slab
{
  float height, low, high;
};

// The storey height is the typical distance between two floors that were seen. Ground above the
// highest floor, such as stairs to a floor that nobody has seen yet, is on floors further up.
std::vector<Slab> find_slabs(
  const Terrain & terrain, const std::vector<char> & ground, const FrontierParameters & p)
{
  std::vector<float> floors = find_floors(terrain, ground, p);
  std::vector<Slab> slabs;
  if (floors.empty()) {
    return slabs;
  }
  float storey = 0.0f;  // unknown while only one floor was seen
  if (floors.size() >= 2) {
    std::vector<float> gaps;
    for (size_t f = 1; f < floors.size(); ++f) {
      gaps.push_back(floors[f] - floors[f - 1]);
    }
    std::nth_element(gaps.begin(), gaps.begin() + gaps.size() / 2, gaps.end());
    storey = gaps[gaps.size() / 2];
    float top = -std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
      if (ground[i] && terrain.surfaces[i].kind != Ground::Obstacle) {
        top = std::max(top, terrain.surfaces[i].z);
      }
    }
    while (top >= floors.back() + 0.5f * storey) {
      floors.push_back(floors.back() + storey);
    }
  }
  const float infinity = std::numeric_limits<float>::infinity();
  for (size_t f = 0; f < floors.size(); ++f) {
    const float low = f == 0 ? -infinity : 0.5f * (floors[f - 1] + floors[f]);
    const float high = f + 1 < floors.size() ? 0.5f * (floors[f] + floors[f + 1]) :
      storey > 0.0f ? floors[f] + 0.5f * storey : infinity;
    slabs.push_back({floors[f], low, high});
  }
  return slabs;
}

bool is_ground(const Terrain & terrain, int x, int y, float z)
{
  const int s = terrain.find(x, y, z, kTolerance);
  return s >= 0 && terrain.surfaces[s].kind != Ground::Obstacle;
}

// Is the unknown area behind a frontier large? If not, it is only a hole in the map.
bool is_worth_it(
  const Grid & grid, const Terrain & terrain, const Cells & frontier, float min_area)
{
  const float cell = terrain.columns.resolution * terrain.columns.resolution;
  const size_t enough = std::ceil(min_area / cell);
  Cells region;
  std::set<std::pair<int, int>> done;
  const auto add = [&](int x, int y, float z) {
      if (x >= 0 && y >= 0 && x < terrain.columns.size.x() && y < terrain.columns.size.y() &&
        !done.count({x, y}) && !is_ground(terrain, x, y, z) &&
        classify(grid, x, y, z, false) == FloorMap::kUnknown)
      {
        done.emplace(x, y);
        region.emplace_back(x, y, z);
      }
    };
  for (const auto & [x, y, z] : frontier) {
    for (const auto & [dx, dy] : kSides) {
      add(x + dx, y + dy, z);
    }
  }
  for (size_t i = 0; i < region.size() && region.size() < enough; ++i) {
    const auto [x, y, z] = region[i];
    for (const auto & [dx, dy] : kSides) {
      add(x + dx, y + dy, z);
    }
  }
  return region.size() >= enough;
}

// The occupancy map of a floor, flattened. A cell is free if a robot can be there: the ground was
// seen, or a ray of the lidar went through the space above it. The ground of a cell is the ground
// of the floor, or of the stairs and landings that belong to it, so the stairs are free too.
// Frontiers are free cells next to unknown cells, if the robots can get to them. Each cell is
// looked at at the height of the ground that it is reached from, and the map shows what was seen
// there, so the frontiers are on its edges.
Cells floor_frontiers(
  const Grid & grid, const Terrain & terrain, const std::vector<char> & ground, const Slab & slab,
  FloorMap & map)
{
  const int size_x = terrain.columns.size.x(), size_y = terrain.columns.size.y();
  map.height = slab.height;
  map.origin = terrain.columns.origin.head<2>();
  map.resolution = terrain.columns.resolution;
  map.size_x = size_x;
  map.size_y = size_y;
  map.cells.assign(size_x * size_y, FloorMap::kUnknown);
  // The ground of each cell, the one closest to the floor. Steep or uncertain places, as at the
  // edges of what was seen, are not ground: they are looked at like the cells without ground.
  std::vector<float> z(size_x * size_y, slab.height);
  std::vector<char> has_ground(size_x * size_y), seed(size_x * size_y), decided(size_x * size_y);
  for (int x = 0; x < size_x; ++x) {
    for (int y = 0; y < size_y; ++y) {
      const int c = terrain.column(x, y), m = map.index(x, y);
      for (int i = terrain.first[c]; i < terrain.first[c + 1]; ++i) {
        const Surface & s = terrain.surfaces[i];
        if (s.kind != Ground::Obstacle && s.z >= slab.low && s.z < slab.high &&
          (!has_ground[m] || std::abs(s.z - slab.height) < std::abs(z[m] - slab.height)))
        {
          has_ground[m] = decided[m] = true;
          seed[m] = ground[i];
          z[m] = s.z;
        }
      }
      if (has_ground[m]) {
        map.cells[m] = classify(grid, x, y, z[m], true);
      }
    }
  }

  // Where the robots can get to, from the large ground. A cell that has ground at one height can be
  // passed at another one, such as the space above a flight of stairs, at the height of the landing
  // above it; the map shows the ground of the cell.
  std::vector<std::vector<float>> reached(size_x * size_y);
  const auto reach = [&](int x, int y, float height) {
      auto & heights = reached[map.index(x, y)];
      if (std::any_of(heights.begin(), heights.end(), [&](float h) {
          return std::abs(h - height) < kTolerance;
        }))
      {
        return false;
      }
      heights.push_back(height);
      return true;
    };
  Cells queue;
  for (int x = 0; x < size_x; ++x) {
    for (int y = 0; y < size_y; ++y) {
      const int m = map.index(x, y);
      if (seed[m] && map.cells[m] == FloorMap::kFree) {
        reach(x, y, z[m]);
        queue.emplace_back(x, y, z[m]);
      }
    }
  }
  Cells frontier;
  for (size_t i = 0; i < queue.size(); ++i) {
    const auto [x, y, height] = queue[i];
    bool next_to_unknown = false;
    for (const auto & [dx, dy] : kSides) {
      const int nx = x + dx, ny = y + dy;
      if (!map.inside(nx, ny)) {
        continue;
      }
      const int n = map.index(nx, ny);
      if (!decided[n]) {  // first seen from here
        decided[n] = true;
        z[n] = height;
        map.cells[n] = classify(grid, nx, ny, height, false);
      }
      const bool same = std::abs(z[n] - height) < kTolerance;
      const int8_t state = same ? map.cells[n] :
        classify(grid, nx, ny, height, false);
      if (state == FloorMap::kFree && reach(nx, ny, same ? z[n] : height)) {
        queue.emplace_back(nx, ny, same ? z[n] : height);
      }
      next_to_unknown |= state == FloorMap::kUnknown;
    }
    if (next_to_unknown) {
      frontier.emplace_back(x, y, height);
    }
  }

  // The rest, which no robot can get to, at the height of the floor. Free cells that cannot be got
  // to have no frontiers, and are shown apart.
  for (int x = 0; x < size_x; ++x) {
    for (int y = 0; y < size_y; ++y) {
      const int m = map.index(x, y);
      if (!decided[m]) {
        map.cells[m] =
          classify(grid, x, y, slab.height, false);
      }
      if (map.cells[m] == FloorMap::kFree && reached[m].empty()) {
        map.cells[m] = FloorMap::kOutOfReach;
      }
    }
  }
  return frontier;
}

}  // namespace

std::vector<Frontier> find_frontiers(
  const Grid & grid, const Terrain & terrain, const FrontierParameters & p,
  std::vector<FloorMap> * maps)
{
  const std::vector<char> ground = find_ground(terrain, p);
  const std::vector<Slab> slabs = find_slabs(terrain, ground, p);
  std::vector<FloorMap> own;
  if (!maps) {
    maps = &own;
  }
  maps->assign(slabs.size(), FloorMap());
  std::vector<Frontier> out;
  for (size_t f = 0; f < slabs.size(); ++f) {
    const Cells cells = floor_frontiers(grid, terrain, ground, slabs[f], (*maps)[f]);
    for (const Cells & c : cluster(cells, p)) {
      if (static_cast<int>(c.size()) < p.min_cells || !is_worth_it(grid, terrain, c, p.min_area)) {
        continue;
      }
      std::vector<Vec> positions;
      for (const auto & [x, y, z] : c) {
        Vec position = terrain.columns.centre({x, y, 0});
        position.z() = z + grid.resolution;
        positions.push_back(position);
      }
      split(std::move(positions), p, out);
    }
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

int find_closest(
  const Frontier & frontier, const Robot & robot, const std::vector<Candidate> & candidates,
  const std::vector<Vec> & excluded)
{
  int best = -1;
  float closest = 1.5f;
  for (const Candidate & c : candidates) {
    const float distance = (c.eye - Vec(0, 0, robot.sensor_height) - frontier.centre).norm();
    if (distance < closest && !is_excluded(c.eye, excluded)) {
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
      // The frontiers are on the ground, which is only seen from above: the wheeled robot does not see
      // the treads of the stairs above its lidar. Up the stairs, the next treads are only a little
      // below the lidar of the dog.
      const float ground = t.z() - grid.resolution;
      seen += ground < c.eye.z() && elevation > robot.min_elevation &&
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
