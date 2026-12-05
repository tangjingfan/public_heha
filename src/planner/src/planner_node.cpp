// Exploration planner for all robots together.
//
// Every cycle: shared OctoMap -> terrain analysis -> frontiers -> viewpoints of each robot -> RCH.
// A frontier may be visited by the robots that have a viewpoint for it. RCH shares the frontiers
// among the robots and orders them, and each robot gets a route to its first one.
// waypoint_converter makes waypoints for the navigation stacks out of it.

#include <algorithm>
#include <numeric>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "frontiers.hpp"
#include "map.hpp"
#include "rch.hpp"
#include "tsp.hpp"
#include "roadmap.hpp"
#include "terrain.hpp"

using nav_msgs::msg::Odometry;
using nav_msgs::msg::Path;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

constexpr float kSameFrontier = 1.0f;  // distance between the centres in two cycles
constexpr float kReached = 0.5f;
// From a viewpoint the robot goes on without a stop, see "reached" of the waypoint converter, which
// has to be lower. But it goes all the way to a viewpoint that is close, or it would hardly move.
constexpr float kPassed = 0.6f, kArrived = 0.25f;
constexpr int kStuck = 3;               // failures after which the other robots take over
constexpr double kStuckPause = 30.0;    // seconds until it may try again
constexpr double kNewVolume = 30.0;  // m3 of new map that make it worth to try failures again
// Whatever can be seen from right here has been seen already, and the stacks are bad at very short
// paths. But on stairs the next landing only comes into view a few steps further up.
constexpr float kFar = 1.5f, kNear = 0.7f;
constexpr float kShare = 0.3f, kSmallShare = 0.1f;  // of a frontier that has to be visible
constexpr size_t kAttempts = 4;  // of a robot to see a frontier, from different places
constexpr int kFloors = 3;       // whose occupancy maps are published, as /planner/floor_<n>
constexpr int kGiveUp = 3;       // failures of all robots at a frontier, after which nobody goes there

struct Goal
{
  Vec frontier, viewpoint;
  std::vector<Vec> path;    // of the positions of the lidar
  std::vector<Vec> onward;  // from there to the next frontier of the plan
  bool close = false;       // in the beginning
  bool arrived = false;
  size_t cells = 0;       // of the frontier in the beginning
  rclcpp::Time progress;  // last time the robot got closer
  float closest = 1e6f;
};

// Local planning of HEHA (arXiv:2510.04161, Sec. V-B and V-C)
struct LocalParameters
{
  float size = 7.0f;          // side of the square around the robot
  float height = 1.5f;        // of frontiers above or below the robot, not on another floor
  double period = 2.5;        // seconds between two plans, unless the goal is gone
  float alpha = 0.6f;         // weight of the hetero-frontier cost, Eq. (9)
  float hetero_radius = 2.0f; // r_h: hetero-frontiers that close to a vertex count
  float hetero_count = 25.0f; // n_0, in frontier cells of 0.1 m
  int max_frontiers = 12;     // in the TSP, the closest ones
  int min_frontiers = 1;      // fewer than this nearby: global planning
};

struct Member
{
  Robot robot;
  int priority = 0;             // hetero-frontiers in overlapping local areas go to the higher one
  bool global = false;          // follows the global plan, nothing left nearby
  rclcpp::Time planned;         // last local or global plan
  std::vector<Vec> plan;        // frontiers to visit after the goal, in this order
  std::deque<std::pair<rclcpp::Time, Vec>> poses;
  bool started = false;
  std::optional<Goal> goal;
  std::vector<std::pair<Vec, Vec>> in_vain;  // frontiers, and where it did not see them from
  std::vector<Vec> unreachable;               // places it did not get to
  int failures = 0;                           // to get somewhere, since it last moved
  Vec stuck_at = Vec::Zero();
  rclcpp::Time stuck_time;
  double known = 0.0;                         // volume of the map when these were last forgotten
  float yaw = 0.0f;
  rclcpp::Subscription<Odometry>::SharedPtr odometry;
  rclcpp::Subscription<PointCloud2>::SharedPtr scan;
  rclcpp::Publisher<Path>::SharedPtr route;
};

using Colour = std::array<float, 3>;

Colour colour_of(size_t robot)
{
  static const Colour kColours[] = {{1, 0.3f, 0.3f}, {1, 0.75f, 0.15f}, {0.3f, 0.6f, 1}, {0.4f, 1, 0.4f}};
  return kColours[robot % 4];
}

PointCloud2 coloured_cloud(const std::vector<std::pair<Vec, Colour>> & points)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<uint8_t> b(cloud, "b");
  for (const auto & [p, c] : points) {
    x[0] = p.x();
    x[1] = p.y();
    x[2] = p.z();
    b[0] = 255 * c[2];
    b[1] = 255 * c[1];
    b[2] = 255 * c[0];
    ++x;
    ++b;
  }
  return cloud;
}

}  // namespace

class Planner : public rclcpp::Node
{
public:
  Planner()
  : Node("planner_node")
  {
    const auto low = declare_parameter("bounds.min", std::vector<double>{-10.0, -10.0, -0.5});
    const auto high = declare_parameter("bounds.max", std::vector<double>{10.0, 10.0, 2.5});
    map_ = std::make_unique<SharedMap>(
      declare_parameter("resolution", 0.1), Vec(low[0], low[1], low[2]),
      Vec(high[0], high[1], high[2]), declare_parameter("max_range", 10.0));
    number("terrain.radius", terrain_.radius);
    number("terrain.stairs_slope", terrain_.stairs_slope);
    number("terrain.max_slope", terrain_.max_slope);
    number("terrain.min_stairs_rise", terrain_.min_stairs_rise);
    number("terrain.max_step", terrain_.max_step);
    number("terrain.headroom", terrain_.headroom);
    frontier_.min_cells = declare_parameter("frontiers.min_cells", frontier_.min_cells);
    number("frontiers.min_area", frontier_.min_area);
    number("frontiers.min_ground", frontier_.min_ground);
    number("frontiers.min_floor", frontier_.min_floor);
    frontier_.max_step = terrain_.max_step;
    number("frontiers.max_size", frontier_.max_size);
    max_frontiers_ = declare_parameter("frontiers.max_number", 40);
    number("local.size", local_.size);
    number("local.height", local_.height);
    local_.period = declare_parameter("local.period", local_.period);
    number("local.alpha", local_.alpha);
    number("local.hetero_radius", local_.hetero_radius);
    number("local.hetero_count", local_.hetero_count);
    local_.max_frontiers = declare_parameter("local.max_frontiers", local_.max_frontiers);
    local_.min_frontiers = declare_parameter("local.min_frontiers", local_.min_frontiers);
    solver_time_ = declare_parameter("solver_time", 0.3);
    drive_ = declare_parameter("drive", true);

    sensors_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    planning_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = sensors_;
    const auto names = declare_parameter("robots", std::vector<std::string>{});
    members_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      Member & m = members_[i];
      m.robot = read_robot(names[i]);
      m.priority = declare_parameter(names[i] + ".priority", 0);
      m.planned = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      m.odometry = create_subscription<Odometry>(
        "/" + names[i] + "/state_estimation", 50,
        [this, i](Odometry::ConstSharedPtr msg) {on_odometry(members_[i], *msg);}, options);
      m.scan = create_subscription<PointCloud2>(
        "/" + names[i] + "/registered_scan", 2,
        [this, i](PointCloud2::ConstSharedPtr msg) {on_scan(members_[i], *msg);}, options);
      m.route = create_publisher<Path>("/" + names[i] + "/route", 1);
    }
    const auto latched = rclcpp::QoS(1).transient_local();
    octomap_pub_ = create_publisher<octomap_msgs::msg::Octomap>("/planner/octomap", latched);
    terrain_pub_ = create_publisher<PointCloud2>("/planner/terrain", latched);
    frontiers_pub_ = create_publisher<PointCloud2>("/planner/frontiers", latched);
    for (int f = 1; f <= kFloors; ++f) {
      floor_pubs_.push_back(
        create_publisher<OccupancyGrid>("/planner/floor_" + std::to_string(f), latched));
    }
    routes_pub_ = create_publisher<MarkerArray>("/planner/routes", latched);
    plan_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000), [this] {plan();}, planning_);
  }

private:
  void number(const std::string & name, float & value)
  {
    value = declare_parameter(name, static_cast<double>(value));
  }

  Robot read_robot(const std::string & name)
  {
    Robot r;
    r.name = name;
    r.aerial = declare_parameter(name + ".aerial", r.aerial);
    r.stairs = declare_parameter(name + ".stairs", r.stairs);
    number(name + ".speed", r.speed);
    number(name + ".radius", r.radius);
    number(name + ".sensor_height", r.sensor_height);
    number(name + ".max_step", r.max_step);
    number(name + ".blind_radius", r.blind_radius);
    number(name + ".min_z", r.min_z);
    number(name + ".max_z", r.max_z);
    number(name + ".lidar_pitch", r.lidar_pitch);
    number(name + ".min_elevation", r.min_elevation);
    number(name + ".max_elevation", r.max_elevation);
    number(name + ".view_range", r.view_range);
    if (r.aerial) {
      r.sensor_height = 0.0f;
    }
    return r;
  }

  void on_odometry(Member & m, const Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    std::lock_guard<std::mutex> lock(mutex_);
    m.poses.emplace_back(msg.header.stamp, Vec(p.x, p.y, p.z));
    const auto & q = msg.pose.pose.orientation;
    m.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    while (m.poses.size() > 400) {
      m.poses.pop_front();
    }
    // Checked here, since the robot may be past it when the next cycle begins
    if (m.goal && (m.goal->viewpoint - m.poses.back().second).norm() <
      (m.goal->close ? kArrived : kPassed))
    {
      m.goal->arrived = true;
    }
  }

  void on_scan(Member & m, const PointCloud2 & msg)
  {
    std::vector<Vec> points;
    points.reserve(msg.width * msg.height);
    for (sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"); x != x.end(); ++x) {
      if (std::isfinite(x[0]) && std::isfinite(x[1]) && std::isfinite(x[2])) {
        points.emplace_back(x[0], x[1], x[2]);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (m.poses.empty()) {
      return;
    }
    // Pose at the time of the scan
    const rclcpp::Time stamp(msg.header.stamp);
    const Vec origin = std::min_element(
      m.poses.begin(), m.poses.end(), [&](const auto & a, const auto & b) {
        return std::abs((a.first - stamp).seconds()) < std::abs((b.first - stamp).seconds());
      })->second;
    map_->insert(points, origin);
    if (m.robot.aerial) {
      map_->assume_free(origin, 0.5f);
    } else if (!m.started) {
      map_->assume_ground(origin - Vec(0, 0, m.robot.sensor_height), m.robot.blind_radius);
    }
    m.started = true;
  }

  void plan()
  {
    const auto begin = std::chrono::steady_clock::now();
    const auto milliseconds = [&] {
        return std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - begin).count();
      };
    Grid grid;
    std::vector<Vec> positions;
    std::vector<float> yaws;
    octomap_msgs::msg::Octomap octomap;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const Member & m : members_) {
        if (!m.started) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 5000, "Waiting for %s", m.robot.name.c_str());
          return;
        }
        positions.push_back(m.poses.back().second - Vec(0, 0, m.robot.sensor_height));
        yaws.push_back(m.yaw);
      }
      map_->update();
      grid = map_->grid();
      if (octomap_pub_->get_subscription_count()) {
        octomap_msgs::binaryMapToMsg(map_->tree(), octomap);
      }
    }
    const double map_time = milliseconds();
    const Terrain terrain = analyse_terrain(grid, terrain_);
    std::vector<FloorMap> maps;
    const std::vector<Frontier> frontiers = find_frontiers(grid, terrain, frontier_, &maps);
    const double frontier_time = milliseconds();

    std::vector<char> given_up(frontiers.size());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (size_t k = 0; k < frontiers.size(); ++k) {
        given_up[k] = is_given_up(frontiers[k].centre);
      }
    }

    // Reachable places of each robot, and its viewpoints
    const int robots = members_.size();
    std::vector<Roadmap> roadmaps(robots);
    std::vector<Roadmap::Tree> from_robot(robots);
    std::vector<std::vector<int>> viewpoints(robots, std::vector<int>(frontiers.size(), -1));
    for (int i = 0; i < robots; ++i) {
      const Member & m = members_[i];
      if (m.failures >= kStuck && (now() - m.stuck_time).seconds() < kStuckPause) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s is stuck", m.robot.name.c_str());
        continue;
      }
      roadmaps[i] = make_roadmap(m.robot, grid, terrain);
      const int node = roadmaps[i].nearest(positions[i], 1.0f);
      if (node < 0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "%s is not on its map", members_[i].robot.name.c_str());
        continue;
      }
      from_robot[i] = roadmaps[i].shortest_paths(node);
      const auto candidates =
        find_candidates(members_[i].robot, roadmaps[i], from_robot[i], yaws[i], kFar);
      const auto near_candidates =
        find_candidates(members_[i].robot, roadmaps[i], from_robot[i], yaws[i], kNear);
#pragma omp parallel for schedule(dynamic)
      for (size_t k = 0; k < frontiers.size(); ++k) {
        std::vector<Vec> excluded = members_[i].unreachable;
        size_t attempts = 0;
        for (const auto & [frontier, place] : members_[i].in_vain) {
          if ((frontier - frontiers[k].centre).norm() < kSameFrontier) {
            excluded.push_back(place);
            ++attempts;
          }
        }
        // Aerial robots only explore the ground of the floor that they can fly at
        const Robot & robot = members_[i].robot;
        const float z = frontiers[k].centre.z();
        if (attempts < kAttempts && !given_up[k] &&
          (!robot.aerial || (z > robot.min_z - 0.6f && z < robot.max_z)))
        {
          viewpoints[i][k] = find_viewpoint(
            frontiers[k], robot, candidates, from_robot[i], excluded, grid, kShare);
          if (viewpoints[i][k] < 0) {
            viewpoints[i][k] = find_viewpoint(
              frontiers[k], robot, near_candidates, from_robot[i], excluded, grid, kSmallShare);
          }
          // The lidar does not look up, so the way up stairs is only seen by going there
          if (viewpoints[i][k] < 0 && robot.stairs) {
            viewpoints[i][k] = find_closest(frontiers[k], robot, near_candidates, excluded);
          }
        }
      }
    }

    const double viewpoint_time = milliseconds();

    // Robots keep their goal while its frontier is there
    const rclcpp::Time now = this->now();
    std::vector<int> goals(robots, -1);
    for (int i = 0; i < robots; ++i) {
      goals[i] = keep_goal(
        members_[i], positions[i], frontiers, roadmaps[i], from_robot[i], viewpoints[i], now);
      for (int j = 0; j < i; ++j) {
        if (goals[i] >= 0 && goals[i] == goals[j]) {  // two frontiers have become one
          goals[i] = -1;
          std::lock_guard<std::mutex> lock(mutex_);
          members_[i].goal.reset();
        }
      }
    }

    std::vector<std::vector<int>> routes(robots);
    const std::vector<int> kept = goals;
    const std::vector<char> global = plan_locally(
      positions, frontiers, viewpoints, roadmaps, from_robot, goals, now, routes);
    const rch::Plan plan =
      plan_globally(global, frontiers, viewpoints, roadmaps, from_robot, goals, routes);

    const double route_time = milliseconds();

    size_t known = 0;
    for (Voxel v : grid.voxels) {
      known += v != Voxel::Unknown;
    }
    const double volume = known * std::pow(grid.resolution, 3);
    // The way from the first frontier to the second one
    std::vector<std::vector<Vec>> onward(robots);
#pragma omp parallel for
    for (int i = 0; i < robots; ++i) {
      if (routes[i].size() > 1) {
        const int from = viewpoints[i][routes[i][0]], to = viewpoints[i][routes[i][1]];
        const Roadmap::Tree tree = roadmaps[i].shortest_paths(from);
        if (to >= 0 && std::isfinite(tree.time[to])) {
          onward[i] = roadmaps[i].path(tree, to);
        }
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < robots; ++i) {
        Member & m = members_[i];
        if (!routes[i].empty() && routes[i][0] != kept[i]) {  // the plan has another goal now
          m.goal.reset();
        }
        set_goal(
          m, routes[i], frontiers, viewpoints[i], roadmaps[i], from_robot[i], onward[i], now);
        m.plan.clear();
        for (size_t k = 1; k < routes[i].size(); ++k) {
          m.plan.push_back(frontiers[routes[i][k]].centre);
        }
        send_route(m);
        // Nothing left to do: try the failures again if the map has grown since
        if (routes[i].empty() && volume > m.known + kNewVolume) {
          m.in_vain.clear();
          m.unreachable.clear();
          m.known = volume;
        }
      }
    }
    publish(octomap, terrain, maps, frontiers, viewpoints, routes, roadmaps);
    std::string summary;
    for (int i = 0; i < robots; ++i) {
      summary += " " + members_[i].robot.name + (members_[i].global ? " global " : " local ") +
        std::to_string(routes[i].size());
    }
    RCLCPP_INFO(
      get_logger(), "known %.0f m3, %zu frontiers (%zu reachable), routes:%s, makespan %.0f s, "
      "bound %.2f, map %.0f ms, frontiers %.0f ms, viewpoints %.0f ms, routes %.0f ms",
      volume, frontiers.size(),
      reachable(viewpoints, frontiers.size()),
      summary.c_str(), plan.makespan, plan.bound, map_time, frontier_time - map_time,
      viewpoint_time - frontier_time, route_time - viewpoint_time);
  }

  // Frontier that the robot is still going to, or -1. It keeps its viewpoint. Called by the planning
  // thread, which is the only one that changes goals.
  int keep_goal(
    Member & m, const Vec & position, const std::vector<Frontier> & frontiers,
    const Roadmap & roadmap, const Roadmap::Tree & from_robot, std::vector<int> & viewpoints,
    const rclcpp::Time & now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!m.goal) {
      return -1;
    }
    Goal & goal = *m.goal;
    int same = -1;
    float closest = kSameFrontier;
    for (size_t k = 0; k < frontiers.size(); ++k) {
      const float d = (frontiers[k].centre - goal.frontier).norm();
      if (d < closest) {
        closest = d;
        same = k;
      }
    }
    // Go on at once. Most of the frontier will be gone in the next map, and what is left has to be
    // seen from somewhere else.
    if (drive_ && goal.arrived) {
      if (same >= 0) {
        if (frontiers[same].cells.size() >= 0.7 * goal.cells) {
          m.in_vain.emplace_back(frontiers[same].centre, goal.viewpoint);
          give_up(m, frontiers[same].centre);
        }
        viewpoints[same] = -1;
      }
      m.goal.reset();
      return -1;
    }
    const Vec viewpoint = goal.viewpoint - Vec(0, 0, m.robot.sensor_height);
    const float left = (viewpoint - position).norm();
    if (left < goal.closest - 0.2f) {
      goal.closest = left;
      goal.progress = now;
    }
    const double waiting = (now - goal.progress).seconds();
    if (drive_ && same >= 0 && waiting > (left < kReached ? 2.0 : 12.0)) {
      RCLCPP_INFO(
        get_logger(), "%s %s the frontier at (%.1f, %.1f, %.1f) from (%.1f, %.1f, %.1f)",
        m.robot.name.c_str(), left < kReached ? "does not see" : "does not get to",
        goal.frontier.x(), goal.frontier.y(), goal.frontier.z(),
        goal.viewpoint.x(), goal.viewpoint.y(), goal.viewpoint.z());
      // If a part of it is gone, the rest may be seen from somewhere else
      if (left < kReached && frontiers[same].cells.size() < 0.7 * goal.cells) {
        m.goal.reset();
        return -1;
      }
      give_up(m, frontiers[same].centre);
      if (left < kReached) {
        m.in_vain.emplace_back(frontiers[same].centre, goal.viewpoint);
      } else {
        m.unreachable.push_back(goal.viewpoint);
        m.failures = (position - m.stuck_at).norm() < 0.3f ? m.failures + 1 : 1;
        m.stuck_at = position;
        m.stuck_time = now;
      }
      // The others were chosen before this was known
      const int failed = roadmap.nearest(viewpoint, 0.5f);
      std::replace(viewpoints.begin(), viewpoints.end(), failed, -1);
      viewpoints[same] = -1;
      same = -1;
    }
    const int node = same < 0 ? -1 : roadmap.nearest(viewpoint, 0.5f);
    if (node < 0 || from_robot.time.empty() || !std::isfinite(from_robot.time[node])) {
      m.goal.reset();
      return -1;
    }
    viewpoints[same] = node;
    return same;
  }

  // Frontiers that some robot can visit
  static size_t reachable(const std::vector<std::vector<int>> & viewpoints, size_t frontiers)
  {
    size_t count = 0;
    for (size_t k = 0; k < frontiers; ++k) {
      count += std::any_of(viewpoints.begin(), viewpoints.end(), [k](const auto & v) {
          return v[k] >= 0;
        });
    }
    return count;
  }

  // Local planning (Sec. V-B): a TSP of the frontiers around each robot, with the hetero-frontier
  // cost and the priority assignment. Every period, or at once when the goal is gone (Sec. V-C).
  // Returns the robots that need the global planner.
  std::vector<char> plan_locally(
    const std::vector<Vec> & positions, const std::vector<Frontier> & frontiers,
    const std::vector<std::vector<int>> & viewpoints, const std::vector<Roadmap> & roadmaps,
    const std::vector<Roadmap::Tree> & from_robot, std::vector<int> & goals,
    const rclcpp::Time & now, std::vector<std::vector<int>> & routes)
  {
    const int robots = members_.size(), count = frontiers.size();
    // A(q): the robots that can visit a frontier. A hetero-frontier is one that not all can visit.
    std::vector<std::vector<char>> capable(robots, std::vector<char>(count));
    std::vector<int> visitors(count);
#pragma omp parallel for collapse(2)
    for (int i = 0; i < robots; ++i) {
      for (int k = 0; k < count; ++k) {
        capable[i][k] = viewpoints[i][k] >= 0 ||
          (!from_robot[i].time.empty() && roadmaps[i].nearest(frontiers[k].centre, 0.5f) >= 0);
      }
    }
    int active = 0;  // robots that take part at the moment
    for (int i = 0; i < robots; ++i) {
      active += !from_robot[i].time.empty();
      for (int k = 0; k < count; ++k) {
        visitors[k] += capable[i][k];
      }
    }
    const auto is_local = [&](int i, int k) {
        const Vec d = frontiers[k].centre - positions[i];
        return !from_robot[i].time.empty() && std::abs(d.x()) <= 0.5f * local_.size &&
               std::abs(d.y()) <= 0.5f * local_.size && std::abs(d.z()) <= local_.height;
      };

    std::vector<int> by_priority(robots);
    std::iota(by_priority.begin(), by_priority.end(), 0);
    std::stable_sort(by_priority.begin(), by_priority.end(), [this](int a, int b) {
        return members_[a].priority > members_[b].priority;
      });
    std::vector<char> global(robots);
    for (int i : by_priority) {
      Member & m = members_[i];
      if (from_robot[i].time.empty()) {
        continue;
      }
      const bool due = goals[i] < 0 || (now - m.planned).seconds() >= local_.period;
      if (!due) {
        keep_plan(i, frontiers, viewpoints, goals, routes);
        global[i] = m.global;
        continue;
      }
      std::vector<int> nearby;
      for (int k = 0; k < count; ++k) {
        if (viewpoints[i][k] < 0 || !is_local(i, k)) {
          continue;
        }
        bool taken = false;
        for (int j = 0; j < robots; ++j) {
          // Another robot goes there already, or it is a hetero-frontier of both local areas and
          // the other robot comes first
          taken |= j != i && (goals[j] == k ||
            (visitors[k] < active && capable[j][k] && is_local(j, k) &&
            members_[j].priority > m.priority));
        }
        if (!taken) {
          nearby.push_back(k);
        }
      }
      std::sort(nearby.begin(), nearby.end(), [&](int a, int b) {
          return from_robot[i].time[viewpoints[i][a]] < from_robot[i].time[viewpoints[i][b]];
        });
      if (static_cast<int>(nearby.size()) > local_.max_frontiers) {
        nearby.resize(local_.max_frontiers);
      }
      std::vector<int> order;
      if (static_cast<int>(nearby.size()) >= local_.min_frontiers) {
        order = tour(
          i, nearby, frontiers, viewpoints, roadmaps, from_robot, capable, visitors, active);
      }
      const bool was_global = m.global;
      m.global = order.empty();
      if (m.global && !was_global) {
        RCLCPP_INFO(get_logger(), "%s has nothing to explore nearby", m.robot.name.c_str());
      }
      if (m.global) {
        global[i] = true;
        if (was_global && goals[i] >= 0) {  // keeps going where the global plan sent it
          keep_plan(i, frontiers, viewpoints, goals, routes);
          global[i] = false;
        }
        continue;
      }
      for (int v : order) {
        routes[i].push_back(nearby[v - 1]);
      }
      goals[i] = routes[i][0];
      m.planned = now;
    }
    return global;
  }

  // The TSP of a robot: vertex 0 is the robot, vertex v the frontier nearby[v - 1]
  std::vector<int> tour(
    int i, const std::vector<int> & nearby, const std::vector<Frontier> & frontiers,
    const std::vector<std::vector<int>> & viewpoints, const std::vector<Roadmap> & roadmaps,
    const std::vector<Roadmap::Tree> & from_robot, const std::vector<std::vector<char>> & capable,
    const std::vector<int> & visitors, int active) const
  {
    const int n = nearby.size() + 1;
    std::vector<std::vector<double>> cost(n, std::vector<double>(n, 0.0));
#pragma omp parallel for
    for (int u = 1; u < n; ++u) {
      const Roadmap::Tree tree = roadmaps[i].shortest_paths(viewpoints[i][nearby[u - 1]]);
      for (int v = 1; v < n; ++v) {
        cost[u][v] = tree.time[viewpoints[i][nearby[v - 1]]];
      }
    }
    for (int v = 1; v < n; ++v) {
      const int k = nearby[v - 1];
      const double c = from_robot[i].time[viewpoints[i][k]];
      cost[v][0] = c;
      // Eq. (9): the hetero-frontiers of this robot close to the frontier make it come earlier
      int hetero = 0;
      for (size_t h = 0; h < frontiers.size(); ++h) {
        if (visitors[h] < active && capable[i][h]) {
          for (const Vec & cell : frontiers[h].cells) {
            hetero += (cell - frontiers[k].centre).norm() <= local_.hetero_radius;
          }
        }
      }
      cost[0][v] = std::max(c - local_.alpha * hetero / local_.hetero_count, 0.0);
    }
    return tsp::solve(cost);
  }

  // The rest of the last plan of a robot, as far as its frontiers are still there
  void keep_plan(
    int i, const std::vector<Frontier> & frontiers, const std::vector<std::vector<int>> & viewpoints,
    const std::vector<int> & goals, std::vector<std::vector<int>> & routes) const
  {
    if (goals[i] < 0) {
      return;
    }
    routes[i] = {goals[i]};
    for (const Vec & centre : members_[i].plan) {
      for (size_t k = 0; k < frontiers.size(); ++k) {
        const int f = k;
        const bool used = std::find(goals.begin(), goals.end(), f) != goals.end() ||
          std::find(routes[i].begin(), routes[i].end(), f) != routes[i].end();
        if (!used && viewpoints[i][k] >= 0 &&
          (frontiers[k].centre - centre).norm() < kSameFrontier)
        {
          routes[i].push_back(k);
          break;
        }
      }
    }
  }

  // Global planning (Sec. IV): the mHPP of the robots without frontiers nearby, solved with RCH, on
  // the frontiers that no local plan has
  rch::Plan plan_globally(
    const std::vector<char> & global, const std::vector<Frontier> & frontiers,
    const std::vector<std::vector<int>> & viewpoints, const std::vector<Roadmap> & roadmaps,
    const std::vector<Roadmap::Tree> & from_robot, std::vector<int> & goals,
    std::vector<std::vector<int>> & routes)
  {
    const int robots = members_.size();
    if (std::none_of(global.begin(), global.end(), [](char g) {return g;})) {
      return {};
    }
    std::vector<char> planned(frontiers.size());
    for (int i = 0; i < robots; ++i) {
      for (int k : routes[i]) {
        planned[k] = true;
      }
    }
    std::vector<std::pair<float, int>> order;
    for (size_t k = 0; k < frontiers.size(); ++k) {
      float time = INFINITY;
      for (int i = 0; i < robots; ++i) {
        if (global[i] && viewpoints[i][k] >= 0) {
          time = std::min(time, from_robot[i].time[viewpoints[i][k]]);
        }
      }
      if (std::isfinite(time) && !planned[k]) {
        order.emplace_back(time, k);
      }
    }
    std::sort(order.begin(), order.end());
    order.resize(std::min<size_t>(order.size(), max_frontiers_));
    std::vector<int> starts(robots, -1);  // global robots start from scratch
    const rch::Plan plan = solve(order, starts, viewpoints, roadmaps, from_robot, global);
    if (plan.found) {
      for (int i = 0; i < robots; ++i) {
        if (!global[i]) {
          continue;
        }
        for (int node : plan.paths[i]) {
          routes[i].push_back(order[node].second);
        }
        if (!routes[i].empty()) {
          goals[i] = routes[i][0];
          members_[i].planned = this->now();
        }
      }
    }
    return plan;
  }

  // Counts a failure at a frontier. Some cannot be seen by any robot, such as the ground in a narrow
  // gap behind a table.
  void give_up(const Member & m, const Vec & frontier)
  {
    auto it = std::find_if(failures_.begin(), failures_.end(), [&](const auto & f) {
        return (f.first - frontier).norm() < kSameFrontier;
      });
    if (it == failures_.end()) {
      failures_.emplace_back(frontier, 0);
      it = failures_.end() - 1;
    }
    if (++it->second == kGiveUp) {
      RCLCPP_WARN(
        get_logger(), "Nobody goes to the frontier at (%.1f, %.1f, %.1f) any more, %s was the last "
        "to fail", frontier.x(), frontier.y(), frontier.z(), m.robot.name.c_str());
    }
  }

  bool is_given_up(const Vec & frontier) const
  {
    return std::any_of(failures_.begin(), failures_.end(), [&](const auto & f) {
               return f.second >= kGiveUp && (f.first - frontier).norm() < kSameFrontier;
             });
  }

  rch::Plan solve(
    const std::vector<std::pair<float, int>> & order, const std::vector<int> & goals,
    const std::vector<std::vector<int>> & viewpoints, const std::vector<Roadmap> & roadmaps,
    const std::vector<Roadmap::Tree> & from_robot, const std::vector<char> & taking_part) const
  {
    const int robots = members_.size(), nodes = order.size();
    rch::Instance in;
    in.start.assign(robots, std::vector<double>(nodes, rch::kForbidden));
    in.travel.assign(
      robots, std::vector<std::vector<double>>(nodes, std::vector<double>(nodes, rch::kForbidden)));
#pragma omp parallel for collapse(2) schedule(dynamic)
    for (int i = 0; i < robots; ++i) {
      for (int u = -1; u < nodes; ++u) {  // -1: from the robot, by way of its goal
        const int from = u < 0 ? goals[i] : order[u].second;
        Roadmap::Tree tree;
        double before = 0.0;
        if (u < 0 && from < 0) {
          tree = from_robot[i];
        } else if (viewpoints[i][from] >= 0) {
          tree = roadmaps[i].shortest_paths(viewpoints[i][from]);
          before = u < 0 ? from_robot[i].time[viewpoints[i][from]] : 0.0;
        }
        if (tree.time.empty() || !taking_part[i]) {
          continue;
        }
        auto & costs = u < 0 ? in.start[i] : in.travel[i][u];
        for (int v = 0; v < nodes; ++v) {
          const int to = viewpoints[i][order[v].second];
          if (to >= 0) {
            costs[v] = before + tree.time[to];
          }
        }
      }
    }
    return rch::solve(in, solver_time_);
  }

  void set_goal(
    Member & m, const std::vector<int> & route, const std::vector<Frontier> & frontiers,
    const std::vector<int> & viewpoints, const Roadmap & roadmap, const Roadmap::Tree & tree,
    const std::vector<Vec> & onward, const rclcpp::Time & now)
  {
    if (route.empty()) {
      return;
    }
    const bool is_new = !m.goal;
    if (is_new) {
      m.goal.emplace();
      m.goal->progress = now;
      m.goal->cells = frontiers[route[0]].cells.size();
    }
    // The map has changed since the last cycle, and with it the path and maybe the viewpoint
    Goal & goal = *m.goal;
    const int node = viewpoints[route[0]];
    goal.frontier = frontiers[route[0]].centre;
    goal.path = roadmap.path(tree, node);
    goal.onward = onward;
    for (auto * path : {&goal.path, &goal.onward}) {
      for (Vec & p : *path) {
        p.z() += m.robot.sensor_height;
      }
    }
    if ((goal.path.back() - goal.viewpoint).norm() > 1.0f || is_new) {
      goal.closest = 1e6f;
    }
    goal.viewpoint = goal.path.back();
    if (is_new) {
      goal.close = (goal.viewpoint - m.poses.back().second).norm() < kFar;
      RCLCPP_INFO(
        get_logger(), "%s goes to (%.1f, %.1f, %.1f) for the frontier at (%.1f, %.1f, %.1f)",
        m.robot.name.c_str(), goal.viewpoint.x(), goal.viewpoint.y(), goal.viewpoint.z(),
        goal.frontier.x(), goal.frontier.y(), goal.frontier.z());
    }
  }

  // The way to the goal and on to the next one, for the waypoint converter. Empty if there is nothing
  // to do.
  void send_route(const Member & m)
  {
    Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    if (m.goal) {
      const Goal & goal = *m.goal;
      std::vector<Vec> points = goal.path;
      if (goal.arrived && !goal.onward.empty()) {  // while this was planned
        points = goal.onward;
      } else if (!goal.close && !goal.onward.empty()) {
        points.insert(points.end(), goal.onward.begin() + 1, goal.onward.end());
      }
      for (const Vec & p : points) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;
        pose.pose.position.x = p.x();
        pose.pose.position.y = p.y();
        pose.pose.position.z = p.z();
        pose.pose.orientation.w = 1.0;
        msg.poses.push_back(pose);
      }
    }
    m.route->publish(msg);
  }

  void publish(
    octomap_msgs::msg::Octomap & octomap, const Terrain & terrain,
    const std::vector<FloorMap> & maps, const std::vector<Frontier> & frontiers,
    const std::vector<std::vector<int>> & viewpoints,
    const std::vector<std::vector<int>> & routes, const std::vector<Roadmap> & roadmaps)
  {
    if (!octomap.data.empty()) {
      octomap.header.frame_id = "map";
      octomap.header.stamp = now();
      octomap_pub_->publish(octomap);
    }
    std::vector<std::pair<Vec, Colour>> points;
    for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
      const Ground kind = terrain.surfaces[i].kind;
      if (kind != Ground::Obstacle) {
        points.emplace_back(
          terrain.position(i), kind == Ground::Stairs ? Colour{1, 0.2f, 1} : Colour{0.3f, 0.7f, 0.3f});
      }
    }
    terrain_pub_->publish(coloured_cloud(points));
    // Maps of the floors, from the lowest one; the floors above are cleared
    for (size_t f = 0; f < floor_pubs_.size(); ++f) {
      OccupancyGrid grid;
      grid.header.frame_id = "map";
      grid.header.stamp = now();
      if (f < maps.size()) {
        const FloorMap & map = maps[f];
        grid.info.resolution = map.resolution;
        grid.info.width = map.size_x;
        grid.info.height = map.size_y;
        grid.info.origin.position.x = map.origin.x();
        grid.info.origin.position.y = map.origin.y();
        grid.info.origin.position.z = map.height;
        grid.info.origin.orientation.w = 1.0;
        grid.data = map.cells;
      }
      floor_pubs_[f]->publish(grid);
    }

    // Frontiers have the colour of their robot, or are grey if nobody can visit them
    std::vector<Colour> colours(frontiers.size(), {0.5f, 0.5f, 0.5f});
    MarkerArray markers;
    for (size_t i = 0; i < routes.size(); ++i) {
      Marker line;
      line.header.frame_id = "map";
      line.ns = members_[i].robot.name;
      line.type = Marker::LINE_STRIP;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.06;
      line.color.r = colour_of(i)[0];
      line.color.g = colour_of(i)[1];
      line.color.b = colour_of(i)[2];
      line.color.a = 1.0;
      const auto add = [&](const Vec & p) {
          geometry_msgs::msg::Point q;
          q.x = p.x();
          q.y = p.y();
          q.z = p.z();
          line.points.push_back(q);
        };
      if (members_[i].goal && !routes[i].empty()) {
        for (const Vec & p : members_[i].goal->path) {
          add(p);
        }
      }
      for (int k : routes[i]) {
        colours[k] = colour_of(i);
        add(roadmaps[i].nodes[viewpoints[i][k]] + Vec(0, 0, members_[i].robot.sensor_height));
      }
      if (line.points.size() < 2) {
        line.action = Marker::DELETE;
      }
      markers.markers.push_back(line);
    }
    routes_pub_->publish(markers);
    points.clear();
    for (size_t k = 0; k < frontiers.size(); ++k) {
      for (const Vec & p : frontiers[k].cells) {
        points.emplace_back(p, colours[k]);
      }
    }
    frontiers_pub_->publish(coloured_cloud(points));
  }

  std::mutex mutex_;  // of the map, the poses and the goals
  std::unique_ptr<SharedMap> map_;
  std::vector<Member> members_;
  TerrainParameters terrain_;
  FrontierParameters frontier_;
  LocalParameters local_;
  std::vector<std::pair<Vec, int>> failures_;  // frontiers, and how often robots failed there
  int max_frontiers_;
  double solver_time_;
  bool drive_;
  rclcpp::CallbackGroup::SharedPtr sensors_, planning_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr octomap_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr terrain_pub_, frontiers_pub_;
  std::vector<rclcpp::Publisher<OccupancyGrid>::SharedPtr> floor_pubs_;
  rclcpp::Publisher<MarkerArray>::SharedPtr routes_pub_;
  rclcpp::TimerBase::SharedPtr plan_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  const auto node = std::make_shared<Planner>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
