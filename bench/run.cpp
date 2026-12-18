#include "../src/search.hpp"
#include <iostream>
int main() {
  int w, h, s, g;
  double weight;
  while (std::cin >> w >> h >> s >> g >> weight) {
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096)
      return 1;
    std::vector<unsigned char> grid(w * h);
    for (auto &value : grid) {
      int n;
      if (!(std::cin >> n) || n < 0 || n > 255)
        return 1;
      value = n;
    }
    auto r = clearance::search(grid, w, s, g, weight);
    std::cout << r.expanded;
    for (auto i : r.path)
      std::cout << " " << i;
    std::cout << "\n";
  }
}
