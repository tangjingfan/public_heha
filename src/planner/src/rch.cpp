#include "rch.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace rch
{
namespace
{

constexpr int kStart = -1;    // the robot has not moved yet
constexpr double kEps = 1e-9;

using Bits = std::vector<uint64_t>;

bool get(const Bits & bits, int i) {return bits[i / 64] >> (i % 64) & 1;}
void set(Bits & bits, int i) {bits[i / 64] |= uint64_t{1} << (i % 64);}

bool includes(const Bits & a, const Bits & b)
{
  for (size_t i = 0; i < a.size(); ++i) {
    if (b[i] & ~a[i]) {
      return false;
    }
  }
  return true;
}

// Joint partial path of all robots
struct Label
{
  std::vector<int> at;       // current node of each robot
  std::vector<char> active;  // false once the path of the robot has ended
  std::vector<double> cost;  // of each robot so far
  Bits visited;
  int covered = 0;
  double f = 0.0;            // lower bound of the makespan of any completion
  int parent = -1;
  int moved = -1;            // robot that moved to get here
};

class Search
{
public:
  Search(const Instance & instance, double time_limit)
  : in_(instance), robots_(instance.start.size()),
    nodes_(robots_ ? instance.start[0].size() : 0),
    deadline_(Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(time_limit)))
  {
    if (in_.travel.size() != in_.start.size()) {
      throw std::invalid_argument("rch: start and travel are for different numbers of robots");
    }
    // Cheapest robot and direction of each edge, for the spanning tree
    edge_.assign(nodes_, std::vector<double>(nodes_, kForbidden));
    for (int i = 0; i < robots_; ++i) {
      for (int u = 0; u < nodes_; ++u) {
        for (int v = 0; v < nodes_; ++v) {
          if (allowed(i, u) && allowed(i, v)) {
            edge_[u][v] = std::min({edge_[u][v], in_.travel[i][u][v], in_.travel[i][v][u]});
          }
        }
      }
    }
  }

  Plan run()
  {
    for (int v = 0; v < nodes_; ++v) {
      bool any = false;
      for (int i = 0; i < robots_; ++i) {
        any |= allowed(i, v);
      }
      if (!any) {
        return {};
      }
    }

    Label root;
    root.at.assign(robots_, kStart);
    root.active.assign(robots_, true);
    root.cost.assign(robots_, 0.0);
    root.visited.assign(nodes_ / 64 + 1, 0);
    root.f = lower_bound(root);
    if (nodes_ == 0) {
      best_.found = true;
      best_.paths.resize(robots_);
      best_.costs.assign(robots_, 0.0);
      return best_;
    }
    push(std::move(root));

    // Focal search: FOCAL holds the labels of OPEN with f <= weight * f_min and prefers those that
    // cover the most nodes. Any weight gives a first plan, then the weight goes down to 1.
    double weight = 1e6;
    while (!open_.empty() && Clock::now() < deadline_) {
      const double f_min = open_.begin()->first;
      if (best_.found && f_min >= best_.makespan - kEps) {
        break;  // nothing better is left
      }
      set_limit(std::max(weight * f_min, f_min));
      const int id = std::get<3>(*focal_.begin());
      remove(id);
      if ((best_.found && labels_[id].f >= best_.makespan - kEps) || !undominated(id)) {
        continue;
      }
      if (labels_[id].covered == nodes_) {
        improve(id);
        const double lower = open_.empty() ? best_.makespan : open_.begin()->first;
        const double ratio = best_.makespan / std::max(lower, kEps);
        weight = (ratio - 1.0) / 3.0 < 0.05 ? 1.0 : ratio - (ratio - 1.0) / 3.0;
        continue;
      }
      expand(id);
    }
    if (best_.found && !open_.empty()) {
      best_.bound = std::max(1.0, best_.makespan / std::max(open_.begin()->first, kEps));
    }
    return best_;
  }

private:
  using Clock = std::chrono::steady_clock;
  using FocalKey = std::tuple<int, double, double, int>;  // -covered, f, total cost, id

  bool allowed(int robot, int node) const {return in_.start[robot][node] < kForbidden;}

  double travel(int robot, int from, int to) const
  {
    return from == kStart ? in_.start[robot][to] : in_.travel[robot][from][to];
  }

  // The active robots have to connect all remaining nodes, which costs at least a spanning tree.
  // It is shared by them at best.
  double lower_bound(const Label & l) const
  {
    const double longest = *std::max_element(l.cost.begin(), l.cost.end());
    if (l.covered == nodes_) {
      return longest;
    }
    std::vector<double> distance(nodes_, kForbidden);
    double total = 0.0;
    int active = 0;
    for (int i = 0; i < robots_; ++i) {
      if (l.active[i]) {
        ++active;
        total += l.cost[i];
        for (int v = 0; v < nodes_; ++v) {
          if (allowed(i, v)) {
            distance[v] = std::min(distance[v], travel(i, l.at[i], v));
          }
        }
      }
    }
    Bits done = l.visited;
    for (int n = l.covered; n < nodes_; ++n) {
      int next = -1;
      for (int v = 0; v < nodes_; ++v) {
        if (!get(done, v) && (next < 0 || distance[v] < distance[next])) {
          next = v;
        }
      }
      if (distance[next] == kForbidden) {
        return kForbidden;
      }
      total += distance[next];
      set(done, next);
      for (int v = 0; v < nodes_; ++v) {
        distance[v] = std::min(distance[v], edge_[next][v]);
      }
    }
    return std::max(longest, total / active);
  }

  // Every remaining node still has an active robot that may visit it
  bool coverable(const Label & l) const
  {
    for (int v = 0; v < nodes_; ++v) {
      bool any = get(l.visited, v);
      for (int i = 0; i < robots_ && !any; ++i) {
        any = l.active[i] && allowed(i, v);
      }
      if (!any) {
        return false;
      }
    }
    return true;
  }

  // Only the active robot with the least cost moves, so the number of successors does not depend
  // on the number of robots
  void expand(int id)
  {
    const Label l = labels_[id];
    int robot = -1;
    for (int i = 0; i < robots_; ++i) {
      if (l.active[i] && (robot < 0 || l.cost[i] < l.cost[robot])) {
        robot = i;
      }
    }
    if (robot < 0) {
      return;
    }
    for (int v = 0; v < nodes_; ++v) {
      if (get(l.visited, v) || !allowed(robot, v) || travel(robot, l.at[robot], v) == kForbidden) {
        continue;
      }
      Label next = l;
      next.cost[robot] += travel(robot, l.at[robot], v);
      next.at[robot] = v;
      set(next.visited, v);
      ++next.covered;
      add(std::move(next), id, robot);
    }
    Label next = l;  // end the path of this robot
    next.active[robot] = false;
    if (coverable(next)) {
      add(std::move(next), id, robot);
    }
  }

  void add(Label && l, int parent, int robot)
  {
    l.parent = parent;
    l.moved = robot;
    l.f = std::max(lower_bound(l), labels_[parent].f);
    if (l.f < kForbidden && (!best_.found || l.f < best_.makespan - kEps)) {
      push(std::move(l));
    }
  }

  FocalKey focal_key(int id) const
  {
    const Label & l = labels_[id];
    double total = 0.0;
    for (double c : l.cost) {
      total += c;
    }
    return {-l.covered, l.f, total, id};
  }

  void push(Label && l)
  {
    const int id = labels_.size();
    labels_.push_back(std::move(l));
    open_.emplace(labels_[id].f, id);
    if (labels_[id].f <= limit_) {
      focal_.insert(focal_key(id));
    }
  }

  void remove(int id)
  {
    open_.erase({labels_[id].f, id});
    focal_.erase(focal_key(id));
  }

  void set_limit(double limit)
  {
    if (limit > limit_) {
      for (auto it = open_.upper_bound({limit_, std::numeric_limits<int>::max()});
        it != open_.end() && it->first <= limit; ++it)
      {
        focal_.insert(focal_key(it->second));
      }
    } else if (limit < limit_) {
      for (auto it = focal_.begin(); it != focal_.end(); ) {
        it = std::get<1>(*it) > limit ? focal_.erase(it) : std::next(it);
      }
    }
    limit_ = limit;
  }

  // Compare with the expanded labels that have the same robots at the same nodes. A label is
  // dominated if another one has no higher cost for any robot and has visited the same nodes or
  // more. The active robots are part of the key: ending a path must not dominate going on.
  bool undominated(int id)
  {
    const Label & l = labels_[id];
    std::vector<int> key = l.at;
    key.insert(key.end(), l.active.begin(), l.active.end());
    std::vector<int> & others = expanded_[key];
    const auto dominates = [](const Label & a, const Label & b) {
        for (size_t i = 0; i < a.cost.size(); ++i) {
          if (a.cost[i] > b.cost[i]) {
            return false;
          }
        }
        return includes(a.visited, b.visited);
      };
    for (int other : others) {
      if (dominates(labels_[other], l)) {
        return false;
      }
    }
    others.erase(
      std::remove_if(
        others.begin(), others.end(),
        [&](int other) {return dominates(l, labels_[other]);}), others.end());
    others.push_back(id);
    return true;
  }

  double path_cost(int robot, const std::vector<int> & path) const
  {
    double cost = 0.0;
    int at = kStart;
    for (int v : path) {
      cost += travel(robot, at, v);
      at = v;
    }
    return cost;
  }

  void two_opt(int robot, std::vector<int> & path, double & cost) const
  {
    for (bool improved = true; improved; ) {
      improved = false;
      for (size_t i = 0; i < path.size(); ++i) {
        for (size_t j = i + 2; j <= path.size(); ++j) {
          std::reverse(path.begin() + i, path.begin() + j);
          const double changed = path_cost(robot, path);
          if (changed < cost - kEps) {
            cost = changed;
            improved = true;
          } else {
            std::reverse(path.begin() + i, path.begin() + j);
          }
        }
      }
    }
  }

  // Take the plan of a complete label, and improve it: 2-opt within the paths, and nodes of the
  // longest path are moved to other robots
  void improve(int id)
  {
    Plan plan;
    plan.found = true;
    plan.paths.resize(robots_);
    for (int i = id; labels_[i].parent >= 0; i = labels_[i].parent) {
      const Label & l = labels_[i];
      if (l.active[l.moved]) {
        plan.paths[l.moved].push_back(l.at[l.moved]);
      }
    }
    plan.costs.resize(robots_);
    for (int i = 0; i < robots_; ++i) {
      std::reverse(plan.paths[i].begin(), plan.paths[i].end());
      plan.costs[i] = path_cost(i, plan.paths[i]);
      two_opt(i, plan.paths[i], plan.costs[i]);
    }
    while (Clock::now() < deadline_) {
      const int longest =
        std::max_element(plan.costs.begin(), plan.costs.end()) - plan.costs.begin();
      double best = plan.costs[longest] - kEps;
      int robot = -1;
      std::vector<int> from, to;
      for (size_t out = 0; out < plan.paths[longest].size(); ++out) {
        std::vector<int> shorter = plan.paths[longest];
        const int node = shorter[out];
        shorter.erase(shorter.begin() + out);
        const double rest = path_cost(longest, shorter);
        for (int i = 0; i < robots_; ++i) {
          if (i == longest || !allowed(i, node)) {
            continue;
          }
          for (size_t in = 0; in <= plan.paths[i].size(); ++in) {
            std::vector<int> longer = plan.paths[i];
            longer.insert(longer.begin() + in, node);
            const double cost = std::max(rest, path_cost(i, longer));
            if (cost < best) {
              best = cost;
              robot = i;
              from = shorter;
              to = std::move(longer);
            }
          }
        }
      }
      if (robot < 0) {
        break;
      }
      plan.paths[longest] = from;
      plan.paths[robot] = to;
      for (int i : {longest, robot}) {
        plan.costs[i] = path_cost(i, plan.paths[i]);
        two_opt(i, plan.paths[i], plan.costs[i]);
      }
    }
    plan.makespan = *std::max_element(plan.costs.begin(), plan.costs.end());
    if (!best_.found || plan.makespan < best_.makespan) {
      best_ = std::move(plan);
    }
  }

  const Instance & in_;
  const int robots_, nodes_;
  const Clock::time_point deadline_;
  std::vector<std::vector<double>> edge_;
  std::deque<Label> labels_;
  std::set<std::pair<double, int>> open_;
  std::set<FocalKey> focal_;
  double limit_ = kForbidden;  // of f in FOCAL
  std::map<std::vector<int>, std::vector<int>> expanded_;
  Plan best_;
};

}  // namespace

Plan solve(const Instance & instance, double time_limit)
{
  return Search(instance, time_limit).run();
}

}  // namespace rch
