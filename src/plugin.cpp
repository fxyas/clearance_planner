#include "search.hpp"
#include <nav2_core/global_planner.hpp>
#include <nav2_core/planner_exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace clearance {
using Pose = geometry_msgs::msg::PoseStamped;
using Map = nav2_costmap_2d::Costmap2D;
class Planner : public nav2_core::GlobalPlanner {
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  rclcpp::Clock::SharedPtr clock_;
  double weight_ = 4;

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
                 std::string name, std::shared_ptr<tf2_ros::Buffer>,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    auto node = parent.lock();
    if (!node)
      throw nav2_core::PlannerException("Missing parent");
    map_ = map;
    clock_ = node->get_clock();
    auto key = name + ".cost_weight";
    if (!node->has_parameter(key))
      node->declare_parameter(key, 4.);
    weight_ = node->get_parameter(key).as_double();
    if (!(weight_ >= 0 && weight_ <= 100))
      throw nav2_core::PlannerException("cost_weight outside [0,100]");
  }
  void cleanup() override {
    map_.reset();
    clock_.reset();
  }
  void activate() override {}
  void deactivate() override {}
  nav_msgs::msg::Path createPlan(const Pose &start, const Pose &goal,
                                 std::function<bool()> cancel) override {
    using namespace nav2_core;
    nav_msgs::msg::Path out;
    out.header.frame_id = map_->getGlobalFrameID();
    out.header.stamp = clock_->now();
    if (start.header.frame_id != out.header.frame_id ||
        goal.header.frame_id != out.header.frame_id)
      throw PlannerTFError("Expected global frame");
    auto live = map_->getCostmap();
    std::unique_lock<Map::mutex_t> lock(*live->getMutex());
    Map m(*live);
    lock.unlock();
    unsigned sx, sy, gx, gy;
    auto locate = [&](const Pose &p, unsigned &x, unsigned &y) {
      auto pt = p.pose.position;
      return std::isfinite(pt.x) && std::isfinite(pt.y) &&
             m.worldToMap(pt.x, pt.y, x, y);
    };
    if (!locate(start, sx, sy))
      throw StartOutsideMapBounds("Start outside map");
    if (!locate(goal, gx, gy))
      throw GoalOutsideMapBounds("Goal outside map");
    if (m.getCost(sx, sy) >= 253)
      throw StartOccupied("Blocked start");
    if (m.getCost(gx, gy) >= 253)
      throw GoalOccupied("Blocked goal");
    auto data = m.getCharMap();
    auto w = m.getSizeInCellsX();
    size_t n = size_t(w) * m.getSizeInCellsY();
    if (n > std::numeric_limits<int>::max())
      throw PlannerException("Grid too large");
    Result r;
    try {
      r = search(std::vector<unsigned char>(data, data + n), w,
                 m.getIndex(sx, sy), m.getIndex(gx, gy), weight_, cancel);
    } catch (Cancelled &) {
      throw PlannerCancelled("Cancelled");
    }
    if (r.path.empty())
      throw NoValidPathCouldBeFound("Disconnected free space");
    out.poses.push_back(start);
    for (int i : r.path) {
      Pose p;
      m.mapToWorld(i % w, i / w, p.pose.position.x, p.pose.position.y);
      if (p.pose.position.x != out.poses.back().pose.position.x ||
          p.pose.position.y != out.poses.back().pose.position.y)
        out.poses.push_back(p);
    }
    if (sx == gx && sy == gy)
      out.poses.resize(1);
    if (out.poses.back().pose.position.x == goal.pose.position.x &&
        out.poses.back().pose.position.y == goal.pose.position.y)
      out.poses.pop_back();
    out.poses.push_back(goal);
    for (size_t i = 0; i < out.poses.size(); i++) {
      auto &p = out.poses[i];
      p.header = out.header;
      if (i + 1 < out.poses.size()) {
        auto a = p.pose.position, b = out.poses[i + 1].pose.position;
        double half = std::atan2(b.y - a.y, b.x - a.x) / 2;
        p.pose.orientation = {};
        p.pose.orientation.z = std::sin(half);
        p.pose.orientation.w = std::cos(half);
      }
    }
    return out;
  }
};
} // namespace clearance
PLUGINLIB_EXPORT_CLASS(clearance::Planner, nav2_core::GlobalPlanner)
