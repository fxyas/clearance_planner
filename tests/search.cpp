#include "../src/search.hpp"
#include <gtest/gtest.h>
#include <nav2_core/global_planner.hpp>
#include <pluginlib/class_loader.hpp>
#include <random>
using clearance::search;
TEST(Plugin, Loads) {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
      "nav2_core", "nav2_core::GlobalPlanner");
  ASSERT_TRUE(loader.createSharedInstance("clearance::Planner"));
}
TEST(Grid, Invalid) {
  EXPECT_THROW(search({0}, 0, 0, 0, 0), std::invalid_argument);
  EXPECT_THROW(search({0}, 1, 0, 1, 0), std::out_of_range);
  EXPECT_THROW(search({0}, 1, 0, 0, NAN), std::invalid_argument);
}
TEST(Grid, Blocked) {
  for (int b : {253, 254, 255}) {
    unsigned char wall = b;
    EXPECT_TRUE(search({0, wall, 0}, 3, 0, 2, 0).path.empty());
    EXPECT_TRUE(search({0, wall, 0, 0}, 2, 0, 3, 0).cost == 2);
    EXPECT_TRUE(search({0, wall, wall, 0}, 2, 0, 3, 0).path.empty());
    EXPECT_TRUE(search({wall}, 1, 0, 0, 0).path.empty());
  }
}
TEST(Grid, SameCell) { EXPECT_EQ(search({0}, 1, 0, 0, 1).path.size(), 1u); }
TEST(Grid, Cancel) {
  EXPECT_THROW(search({0}, 1, 0, 0, 0, [] { return true; }),
               clearance::Cancelled);
}
TEST(Grid, Detour) {
  std::vector<unsigned char> map = {0, 252, 0, 0, 0, 0};
  EXPECT_EQ(search(map, 3, 0, 2, 0).path.size(), 3u);
  EXPECT_NEAR(search(map, 3, 0, 2, 4).cost, 2 * std::sqrt(2.), 1e-8);
}
// Independent Dijkstra reference with a linear minimum scan.
TEST(Grid, MatchesDijkstra) {
  std::mt19937 rng(42);
  for (int trial = 0; trial < 200; trial++) {
    std::vector<unsigned char> grid(64);
    for (auto &v : grid)
      v = rng() % 5 ? rng() % 253 : 254;
    grid.front() = grid.back() = 0;
    double weight = trial % 7;
    std::vector<double> d(64, INFINITY);
    d[0] = 0;
    bool done[64] = {};
    for (int k = 0; k < 64; k++) {
      int u = -1;
      for (int i = 0; i < 64; i++)
        if (!done[i] && (u < 0 || d[i] < d[u]))
          u = i;
      done[u] = true;
      for (int v = 0; v < 64; v++) {
        double len = std::hypot(u % 8 - v % 8, u / 8 - v / 8);
        if (len > 1.5 || grid[v] >= 253 || grid[u / 8 * 8 + v % 8] >= 253 ||
            grid[v / 8 * 8 + u % 8] >= 253)
          continue;
        d[v] = std::min(d[v],
                        d[u] + len * (1 + weight * (grid[v] + grid[u]) / 504.));
      }
    }
    auto r = search(grid, 8, 0, 63, weight);
    if (std::isfinite(d.back())) {
      ASSERT_FALSE(r.path.empty());
      EXPECT_NEAR(r.cost, d.back(), 1e-8);
    } else
      EXPECT_TRUE(r.path.empty());
  }
}

TEST(Plugin, PlanOnRosCostmap) {
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
        "nav2_core", "nav2_core::GlobalPlanner");
    auto node =
        std::make_shared<rclcpp_lifecycle::LifecycleNode>("planner_test");
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_grid");
    map->set_parameter(
        rclcpp::Parameter("plugins", std::vector<std::string>{}));
    map->configure();
    auto grid = map->getCostmap();
    ASSERT_NE(grid, nullptr);
    grid->resizeMap(10, 10, 0.1, 0., 0.);
    std::fill_n(grid->getCharMap(), 100, 0);
    auto plugin = loader.createSharedInstance("clearance::Planner");
    plugin->configure(node, "GridBased", nullptr, map);
    plugin->activate();
    geometry_msgs::msg::PoseStamped a, b;
    a.header.frame_id = b.header.frame_id = map->getGlobalFrameID();
    a.pose.orientation.w = b.pose.orientation.w = 1.;
    a.pose.position.x = a.pose.position.y = .02;
    b.pose.position.x = b.pose.position.y = .88;
    auto path = plugin->createPlan(a, b, [] { return false; });
    ASSERT_GE(path.poses.size(), 10u);
    EXPECT_EQ(path.poses.front().pose.position, a.pose.position);
    EXPECT_EQ(path.poses.back().pose, b.pose);
    plugin->deactivate();
    plugin->cleanup();
    map->cleanup();
  }
  rclcpp::shutdown();
}
