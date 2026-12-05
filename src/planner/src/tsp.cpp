#include "tsp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace tsp
{

namespace
{

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr int kExact = 13;  // vertices, with the robot

double length(const std::vector<std::vector<double>> & cost, const std::vector<int> & order)
{
  double sum = 0.0;
  int last = 0;
  for (int v : order) {
    sum += cost[last][v];
    last = v;
  }
  return sum + cost[last][0];
}

// Dynamic programming over the sets of visited vertices (Held-Karp)
std::vector<int> exact(const std::vector<std::vector<double>> & cost)
{
  const int n = cost.size() - 1;  // without the robot
  const int sets = 1 << n;
  std::vector<double> best(sets * n, kInfinity);
  std::vector<int> before(sets * n, -1);
  for (int v = 0; v < n; ++v) {
    best[(1 << v) * n + v] = cost[0][v + 1];
  }
  for (int set = 1; set < sets; ++set) {
    for (int v = 0; v < n; ++v) {
      const double here = best[set * n + v];
      if (!(set & (1 << v)) || !std::isfinite(here)) {
        continue;
      }
      for (int u = 0; u < n; ++u) {
        if (set & (1 << u)) {
          continue;
        }
        const int next = (set | (1 << u)) * n + u;
        const double value = here + cost[v + 1][u + 1];
        if (value < best[next]) {
          best[next] = value;
          before[next] = v;
        }
      }
    }
  }
  const int all = sets - 1;
  int last = -1;
  double shortest = kInfinity;
  for (int v = 0; v < n; ++v) {
    const double value = best[all * n + v] + cost[v + 1][0];
    if (value < shortest) {
      shortest = value;
      last = v;
    }
  }
  if (last < 0) {
    return {};
  }
  std::vector<int> order;
  for (int set = all, v = last; v >= 0; ) {
    order.push_back(v + 1);
    const int previous = before[set * n + v];
    set &= ~(1 << v);
    v = previous;
  }
  std::reverse(order.begin(), order.end());
  return order;
}

// Nearest neighbour, improved by moving single vertices
std::vector<int> approximate(const std::vector<std::vector<double>> & cost)
{
  const int n = cost.size();
  std::vector<int> order;
  std::vector<char> done(n);
  done[0] = true;
  for (int last = 0; static_cast<int>(order.size()) < n - 1; ) {
    int next = -1;
    for (int v = 1; v < n; ++v) {
      if (!done[v] && (next < 0 || cost[last][v] < cost[last][next])) {
        next = v;
      }
    }
    done[next] = true;
    order.push_back(next);
    last = next;
  }
  for (bool better = true; better; ) {
    better = false;
    for (size_t i = 0; i < order.size(); ++i) {
      for (size_t j = 0; j < order.size(); ++j) {
        std::vector<int> moved = order;
        const int v = moved[i];
        moved.erase(moved.begin() + i);
        moved.insert(moved.begin() + j, v);
        if (length(cost, moved) < length(cost, order) - 1e-9) {
          order = moved;
          better = true;
        }
      }
    }
  }
  return std::isfinite(length(cost, order)) ? order : std::vector<int>();
}

}  // namespace

std::vector<int> solve(const std::vector<std::vector<double>> & cost)
{
  if (cost.size() < 2) {
    return {};
  }
  return static_cast<int>(cost.size()) <= kExact ? exact(cost) : approximate(cost);
}

}  // namespace tsp
