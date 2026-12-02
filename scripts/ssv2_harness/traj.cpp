// 225: SSv2's own follow_trajectory::makeUpdatedStatus over town01_pedestrian's crossing, as the
// pedestrian FollowPolylineTrajectoryAction drives it (target speed = the current twist), from the
// walker's stale status time 0.0. Prints one "x y z yaw" line per step for N steps; after the
// action ends (nullopt) the pose stays.
// usage: traj <lanelet2_map.osm> <steps>   (build: scripts/ssv2_harness/build.sh <install> traj)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <geometry/quaternion/euler_to_quaternion.hpp>
#include <geometry/quaternion/quaternion_to_euler.hpp>
#include <limits>
#include <traffic_simulator/behavior/follow_trajectory.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_wrapper.hpp>

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: traj <lanelet2_map.osm> <steps>\n");
    return 2;
  }
  traffic_simulator::lanelet_wrapper::LaneletWrapper::activate(argv[1]);
  const int steps = std::atoi(argv[2]);
  const double dt = 0.05;
  const double action_start = 1.05;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  traffic_simulator_msgs::msg::BehaviorParameter bp;
  bp.dynamic_constraints.max_speed = 50.0;
  bp.dynamic_constraints.max_acceleration = 10.0;
  bp.dynamic_constraints.max_acceleration_rate = 3.0;
  bp.dynamic_constraints.max_deceleration = 10.0;
  bp.dynamic_constraints.max_deceleration_rate = 3.0;

  traffic_simulator_msgs::msg::EntityStatus es;
  es.type.type = traffic_simulator_msgs::msg::EntityType::PEDESTRIAN;
  es.name = "pedestrian_0";
  es.time = 0.0;  // stale: stamped at startNpcLogic, kept by stopEntity (issue 225)
  es.pose.position.x = 240.0;
  es.pose.position.y = -138.5;
  es.pose.position.z = 0.3;
  es.pose.orientation = math::geometry::convertEulerAngleToQuaternion(
    geometry_msgs::build<geometry_msgs::msg::Vector3>().x(0.0).y(0.0).z(1.5708));
  es.bounding_box.center.z = 0.9;
  es.bounding_box.dimensions.x = 0.6;
  es.bounding_box.dimensions.y = 0.6;
  es.bounding_box.dimensions.z = 1.8;
  es.lanelet_pose_valid = false;

  traffic_simulator_msgs::msg::PolylineTrajectory pt;
  pt.base_time = action_start - dt;
  pt.closed = false;
  pt.dynamic_constraints_ignorable = true;
  auto vertex = [](double x, double y, double z, double t) {
    traffic_simulator_msgs::msg::Vertex v;
    v.position.position.x = x;
    v.position.position.y = y;
    v.position.position.z = z;
    v.time = t;
    return v;
  };
  pt.shape.vertices.push_back(vertex(240.0, -138.5, 0.3, nan));
  pt.shape.vertices.push_back(vertex(240.0, -138.5, 0.3, 0.0));
  pt.shape.vertices.push_back(vertex(240.0, -130.5, 0.3, 12.0));
  pt.shape.vertices.push_back(vertex(240.0, -129.5, 0.3, 40.0));
  pt.shape.vertices.push_back(vertex(240.0, -126.0, 0.3, 52.0));

  bool done = false;
  for (int k = 0; k < steps; ++k) {
    if (not done) {
      const auto updated = traffic_simulator::follow_trajectory::makeUpdatedStatus(
        es, pt, bp, dt, 1.3, es.action_status.twist.linear.x);
      if (updated) {
        es = static_cast<traffic_simulator_msgs::msg::EntityStatus>(*updated);
      } else {
        done = true;
      }
    }
    const auto yaw = math::geometry::convertQuaternionToEulerAngle(es.pose.orientation).z;
    std::printf(
      "%.9f %.9f %.9f %.9f\n", es.pose.position.x, es.pose.position.y, es.pose.position.z, yaw);
  }
}
