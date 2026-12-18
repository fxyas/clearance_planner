#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace clearance {
struct Cancelled {};
struct Result {
  std::vector<int> path;
  int expanded = 0;
  double cost = 0;
};

// Row-major Nav2 costs. Inscribed, lethal and unknown cells are impassable.
inline Result search(const std::vector<unsigned char> &grid, int w, int start,
                     int goal, double weight,
                     const std::function<bool()> &cancel = {}) {
  if (w <= 0 || grid.empty() || grid.size() % w ||
      grid.size() > std::numeric_limits<int>::max() || !std::isfinite(weight) ||
      weight < 0 || weight > 100)
    throw std::invalid_argument("Invalid grid or weight");
  const int n = grid.size(), h = n / w;
  if (start < 0 || goal < 0 || start >= n || goal >= n)
    throw std::out_of_range("Endpoint outside map");
  Result result;
  if (grid[start] >= 253 || grid[goal] >= 253)
    return result;
  auto heuristic = [&](int i) {
    int dx = std::abs(i % w - goal % w), dy = std::abs(i / w - goal / w);
    return std::max(dx, dy) + (std::sqrt(2.) - 1) * std::min(dx, dy);
  };
  struct Entry {
    double f, g;
    int i;
    bool operator<(const Entry &b) const {
      return f == b.f ? i > b.i : f > b.f;
    }
  };
  std::priority_queue<Entry> open;
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  dist[start] = 0;
  open.push({heuristic(start), 0, start});
  unsigned pops = 0;
  while (!open.empty()) {
    if (pops++ % 128 == 0 && cancel && cancel())
      throw Cancelled{};
    auto [f, g, i] = open.top();
    open.pop();
    if (g != dist[i])
      continue;
    ++result.expanded;
    if (i == goal) {
      result.cost = g;
      for (int j = i; j != -1; j = parent[j])
        result.path.push_back(j);
      std::reverse(result.path.begin(), result.path.end());
      return result;
    }
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx) {
        int x = i % w + dx, y = i / w + dy;
        if ((!dx && !dy) || x < 0 || x >= w || y < 0 || y >= h)
          continue;
        int j = y * w + x;
        if (grid[j] >= 253 || grid[i + dx] >= 253 || grid[y * w + i % w] >= 253)
          continue;
        double step = (dx && dy ? std::sqrt(2.) : 1.) *
                      (1 + weight * (grid[i] + grid[j]) / 504.);
        if (g + step < dist[j]) {
          parent[j] = i;
          dist[j] = g + step;
          open.push({dist[j] + heuristic(j), dist[j], j});
        }
      }
  }
  return result;
}
} // namespace clearance
