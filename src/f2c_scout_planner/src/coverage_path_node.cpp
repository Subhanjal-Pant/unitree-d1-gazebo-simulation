// Plans a Fields2Cover coverage path over a rectangular field and publishes it
// for RViz: the path (nav_msgs/Path) plus the field and headland outlines.

#include <chrono>
#include <cmath>
#include <algorithm>
#include <memory>
#include <utility>
#include <string>
#include <vector>

#include "fields2cover.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point.hpp"

class CoveragePathNode : public rclcpp::Node {
 public:
  CoveragePathNode() : Node("coverage_path_node") {
    // Field: a rectangle in the odom frame. Its near corner sits a little in
    // front of the robot's start pose so the robot can drive onto it.
    frame_id_      = declare_parameter("frame_id", "odom");
    field_x0_      = declare_parameter("field_x0", 1.0);     // m
    field_y0_      = declare_parameter("field_y0", -5.0);    // m
    field_length_  = declare_parameter("field_length", 20.0);  // m, along x
    field_width_   = declare_parameter("field_width", 10.0);   // m, along y

    // Robot: Scout Mini is about 0.58 m wide. op_width is the strip covered
    // per pass (for crops, roughly the row spacing).
    robot_width_   = declare_parameter("robot_width", 0.6);
    op_width_      = declare_parameter("op_width", 1.0);
    min_turn_rad_  = declare_parameter("min_turn_radius", 0.8);
    headland_      = declare_parameter("headland_width", 2.0);
    step_          = declare_parameter("path_step", 0.1);    // m between poses

    // Path shape options.
    // swath_angle_deg < 0: let Fields2Cover pick the direction with fewest
    // passes. Otherwise: pass direction in degrees (0 = along x).
    swath_angle_deg_ = declare_parameter("swath_angle_deg", -1.0);
    // Order the passes are driven in: "snake", "boustrophedon" or "spiral".
    route_type_    = declare_parameter("route_type", "snake");

    // Transient-local QoS: RViz still receives the path if opened later.
    auto qos = rclcpp::QoS(1).transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("coverage_path", qos);
    marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("field_markers", qos);

    plan();
    // Re-send the path every second so RViz or the follower can start later.
    // Wall timer: keeps working even before the simulation clock runs.
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      if (have_plan_) {
        path_msg_.header.stamp = now();
        path_pub_->publish(path_msg_);
        marker_pub_->publish(marker_msg_);
      }
    });
  }

 private:
  void plan() {
    const double x0 = field_x0_, y0 = field_y0_;
    const double x1 = x0 + field_length_, y1 = y0 + field_width_;

    F2CCell cell;
    cell.addRing(F2CLinearRing{F2CPoint(x0, y0), F2CPoint(x1, y0),
        F2CPoint(x1, y1), F2CPoint(x0, y1), F2CPoint(x0, y0)});
    F2CCells field;
    field.addGeometry(cell);

    F2CRobot robot(robot_width_, op_width_);
    robot.setMinTurningRadius(min_turn_rad_);

    // 1. Headlands: an outer strip kept free for turning.
    f2c::hg::ConstHL const_hl;
    F2CCells inner = const_hl.generateHeadlands(field, headland_);
    if (inner.size() == 0) {
      RCLCPP_ERROR(get_logger(), "Headland too wide for this field.");
      return;
    }

    // 2. Swaths: parallel passes. Either a fixed direction, or the direction
    //    that needs the fewest passes.
    f2c::sg::BruteForce bf;
    F2CSwaths swaths;
    if (swath_angle_deg_ >= 0.0) {
      swaths = bf.generateSwaths(swath_angle_deg_ * M_PI / 180.0,
                                 robot.getCovWidth(), inner.getGeometry(0));
    } else {
      f2c::obj::NSwath n_swath;
      swaths = bf.generateBestSwaths(n_swath, robot.getCovWidth(),
                                     inner.getGeometry(0));
    }

    // 3. Route: the order in which the passes are driven.
    if (route_type_ == "boustrophedon") {
      f2c::rp::BoustrophedonOrder order;   // neighbour to neighbour
      swaths = order.genSortedSwaths(swaths);
    } else if (route_type_ == "spiral") {
      f2c::rp::SpiralOrder order(6);       // outside-in, in groups of 6
      swaths = order.genSortedSwaths(swaths);
    } else {
      f2c::rp::SnakeOrder order;           // skip one, come back later
      swaths = order.genSortedSwaths(swaths);
    }

    // 4. Path: join swaths with Dubins turns the robot can drive.
    f2c::pp::PathPlanning planner;
    f2c::pp::DubinsCurves dubins;
    F2CPath path = planner.planPath(robot, swaths, dubins);
    // Note: path.discretize() is NOT used. It fills in the straight passes
    // along each pass's stored heading, which can be ~2 deg off, so the
    // filled-in points slide sideways and jump back at the row end.
    // Instead we use the exact points and draw straight lines between them.
    std::vector<std::pair<double, double>> raw;
    for (const auto& st : path) {
      raw.emplace_back(st.point.getX(), st.point.getY());
    }
    if (swaths.size() > 0) {   // end of the last pass, taken from the pass itself
      const auto end = swaths.back().endPoint();
      raw.emplace_back(end.getX(), end.getY());
    }
    const auto pts = densify(raw, step_);

    RCLCPP_INFO(get_logger(),
      "Planned %zu swaths (%s order), path length %.1f m, %zu poses.",
      swaths.size(), route_type_.c_str(), path.length(), pts.size());

    publishPath(pts);
    publishMarkers(field.getGeometry(0).getExteriorRing(),
                   inner.getGeometry(0).getExteriorRing());
  }

  // Straight lines between consecutive points, one point every `step` metres.
  static std::vector<std::pair<double, double>> densify(
      const std::vector<std::pair<double, double>>& raw, double step) {
    std::vector<std::pair<double, double>> out;
    for (size_t i = 0; i + 1 < raw.size(); ++i) {
      const double dx = raw[i + 1].first - raw[i].first;
      const double dy = raw[i + 1].second - raw[i].second;
      const double d = std::hypot(dx, dy);
      if (d < 1e-6) continue;
      const int n = std::max(1, static_cast<int>(std::ceil(d / step)));
      for (int k = 0; k < n; ++k) {
        out.emplace_back(raw[i].first + dx * k / n, raw[i].second + dy * k / n);
      }
    }
    if (!raw.empty()) out.push_back(raw.back());
    // Turns come in at 1 cm spacing: thin everything to about `step`.
    std::vector<std::pair<double, double>> thin;
    for (const auto& p : out) {
      if (thin.empty() || std::hypot(p.first - thin.back().first,
                                     p.second - thin.back().second) >= 0.999 * step) {
        thin.push_back(p);
      }
    }
    if (!out.empty() && thin.back() != out.back()) thin.push_back(out.back());
    return thin;
  }

  void publishPath(const std::vector<std::pair<double, double>>& pts) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = frame_id_;
    msg.header.stamp = now();
    for (size_t i = 0; i < pts.size(); ++i) {
      // Heading from the neighbouring points (along the path).
      double yaw = 0.0;
      if (pts.size() >= 2) {
        const size_t a = (i + 1 < pts.size()) ? i : i - 1;
        yaw = std::atan2(pts[a + 1].second - pts[a].second,
                         pts[a + 1].first - pts[a].first);
      }
      geometry_msgs::msg::PoseStamped p;
      p.header = msg.header;
      p.pose.position.x = pts[i].first;
      p.pose.position.y = pts[i].second;
      p.pose.orientation.z = std::sin(yaw / 2.0);
      p.pose.orientation.w = std::cos(yaw / 2.0);
      msg.poses.push_back(p);
    }
    path_pub_->publish(msg);
    path_msg_ = msg;
    have_plan_ = true;
  }

  visualization_msgs::msg::Marker outline(const F2CLinearRing& ring, int id,
                                          float r, float g, float b) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id_;
    m.header.stamp = now();
    m.ns = "field";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.08;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
    for (size_t i = 0; i < ring.size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = ring.getX(i);
      p.y = ring.getY(i);
      m.points.push_back(p);
    }
    return m;
  }

  void publishMarkers(const F2CLinearRing& field, const F2CLinearRing& inner) {
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(outline(field, 0, 0.1f, 0.8f, 0.1f));  // green
    arr.markers.push_back(outline(inner, 1, 1.0f, 0.6f, 0.0f));  // orange
    marker_pub_->publish(arr);
    marker_msg_ = arr;
  }

  std::string frame_id_, route_type_;
  double field_x0_, field_y0_, field_length_, field_width_;
  double robot_width_, op_width_, min_turn_rad_, headland_, step_;
  double swath_angle_deg_;
  bool have_plan_ {false};
  nav_msgs::msg::Path path_msg_;
  visualization_msgs::msg::MarkerArray marker_msg_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoveragePathNode>());
  rclcpp::shutdown();
  return 0;
}
