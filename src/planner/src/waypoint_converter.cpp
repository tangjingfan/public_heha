// Turns the routes of the planner into waypoints for the navigation stacks.
//
// Per robot:
//   in:  /<robot>/route (nav_msgs/Path), /<robot>/state_estimation (nav_msgs/Odometry)
//   out: /<robot>/way_point (geometry_msgs/PointStamped)
// A route consists of straight pieces that the robot can take. The waypoint is the end of the piece
// that the robot is on, or of the next one when it is almost there. An empty route means that there
// is nothing to do: no more waypoints are sent, and the robot stops at the last one.

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

using geometry_msgs::msg::PointStamped;
using nav_msgs::msg::Odometry;
using nav_msgs::msg::Path;
using Vec = Eigen::Vector3d;

class WaypointConverter : public rclcpp::Node
{
public:
  WaypointConverter()
  : Node("waypoint_converter"), reached_(declare_parameter("reached", 0.5))
  {
    const auto names = declare_parameter("robots", std::vector<std::string>{});
    robots_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      Robot & r = robots_[i];
      r.route_sub = create_subscription<Path>(
        "/" + names[i] + "/route", 1, [&r](Path::ConstSharedPtr msg) {on_route(r, *msg);});
      r.odometry_sub = create_subscription<Odometry>(
        "/" + names[i] + "/state_estimation", 5, [&r](Odometry::ConstSharedPtr msg) {
          const auto & p = msg->pose.pose.position;
          r.position = Vec(p.x, p.y, p.z);
          r.located = true;
        });
      r.waypoint_pub = create_publisher<PointStamped>("/" + names[i] + "/way_point", 5);
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {send();});
  }

private:
  struct Robot
  {
    std::vector<Vec> route;
    size_t next = 0;  // point of the route, the waypoint
    Vec position = Vec::Zero();
    bool located = false;
    rclcpp::Subscription<Path>::SharedPtr route_sub;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_sub;
    rclcpp::Publisher<PointStamped>::SharedPtr waypoint_pub;
  };

  static void on_route(Robot & r, const Path & msg)
  {
    r.route.clear();
    for (const auto & pose : msg.poses) {
      const auto & p = pose.pose.position;
      r.route.emplace_back(p.x, p.y, p.z);
    }
    // The robot has moved since the route was planned: find the piece that it is on now
    constexpr double kMoved = 3.0;
    r.next = 0;
    double closest = INFINITY, length = 0.0;
    for (size_t i = 0; i + 1 < r.route.size() && length < kMoved; ++i) {
      const Vec d = r.route[i + 1] - r.route[i];
      // The way back from a viewpoint is as close as the way there
      if (i > 0 && d.dot(r.route[i] - r.route[i - 1]) < 0.0) {
        break;
      }
      const double t = std::clamp(
        (r.position - r.route[i]).dot(d) / std::max(d.squaredNorm(), 1e-6), 0.0, 1.0);
      const double distance = (r.route[i] + t * d - r.position).norm();
      if (distance < closest) {
        closest = distance;
        r.next = i + 1;
      }
      length += d.norm();
    }
  }

  void send()
  {
    for (Robot & r : robots_) {
      if (r.route.empty() || !r.located) {
        continue;
      }
      while (r.next + 1 < r.route.size() && (r.route[r.next] - r.position).norm() < reached_) {
        ++r.next;
      }
      PointStamped msg;
      msg.header.frame_id = "map";
      msg.header.stamp = now();
      msg.point.x = r.route[r.next].x();
      msg.point.y = r.route[r.next].y();
      msg.point.z = r.route[r.next].z();
      r.waypoint_pub->publish(msg);
    }
  }

  const double reached_;  // closer to a waypoint than this, the robot gets the next one
  std::vector<Robot> robots_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointConverter>());
  rclcpp::shutdown();
  return 0;
}
