// 51: SSv2's own follow_trajectory::makeUpdatedStatus over issue51_idle_vehicle's `parked`, a
// default car off every lanelet (src/scensim_batch/test/data/issue51_idle_vehicle.xosc), as the
// vehicle FollowPolylineTrajectoryAction drives it (behavior_tree_plugin
// vehicle/follow_trajectory_sequence): the default constraints clamped to its Performance, the
// vehicle's matching distance (track width / 2 + 1.5, vehicle_entity.cpp 71-80) and the target
// speed given. The status time it starts from is an argument: 0.0 is startNpcLogic's, kept if
// FollowLane's stopEntity holds the car off every lanelet (a source reading); the action's base
// time is the batch's start time today.
// Prints one "x y z yaw speed" line per step for N steps; after the action ends (nullopt) the pose
// stays, and stderr names that step.
// usage: traj_vehicle <lanelet2_map.osm> <steps> <status_time> <target_speed|nan>
//   (build: scripts/ssv2_harness/build.sh <install> traj_vehicle)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <geometry/quaternion/euler_to_quaternion.hpp>
#include <geometry/quaternion/quaternion_to_euler.hpp>
#include <limits>
#include <optional>
#include <traffic_simulator/behavior/follow_trajectory.hpp>
#include <traffic_simulator/lanelet_wrapper/lanelet_wrapper.hpp>

int main(int argc, char ** argv)
{
  if (argc != 5) {
    std::fprintf(stderr, "usage: traj_vehicle <lanelet2_map.osm> <steps> <status_time> <target>\n");
    return 2;
  }
  traffic_simulator::lanelet_wrapper::LaneletWrapper::activate(argv[1]);
  const int steps = std::atoi(argv[2]);
  const double status_time = std::atof(argv[3]);
  const double target = std::atof(argv[4]);  // "nan" parses to NaN: the current speed
  const double dt = 0.05;
  const double action_start = 1.05;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double matching_distance = 1.8 * 0.5 + 1.5;

  // traffic_simulator_msgs/DynamicConstraints defaults clamped to Performance (maxSpeed 20,
  // maxAcceleration 3, maxDeceleration 8; no rates), behavior_tree.cpp 106-137
  traffic_simulator_msgs::msg::BehaviorParameter bp;
  bp.dynamic_constraints.max_speed = 20.0;
  bp.dynamic_constraints.max_acceleration = 3.0;
  bp.dynamic_constraints.max_acceleration_rate = 3.0;
  bp.dynamic_constraints.max_deceleration = 8.0;
  bp.dynamic_constraints.max_deceleration_rate = 3.0;

  traffic_simulator_msgs::msg::EntityStatus es;
  es.type.type = traffic_simulator_msgs::msg::EntityType::VEHICLE;
  es.name = "parked";
  es.time = status_time;
  es.pose.position.x = 240.0;
  es.pose.position.y = -143.0;
  es.pose.position.z = 0.0;
  es.pose.orientation = math::geometry::convertEulerAngleToQuaternion(
    geometry_msgs::build<geometry_msgs::msg::Vector3>().x(0.0).y(0.0).z(0.0));
  es.bounding_box.center.x = 1.5;
  es.bounding_box.center.z = 0.9;
  es.bounding_box.dimensions.x = 4.5;
  es.bounding_box.dimensions.y = 2.1;
  es.bounding_box.dimensions.z = 1.8;
  es.lanelet_pose_valid = false;

  traffic_simulator_msgs::msg::PolylineTrajectory pt;
  pt.base_time = action_start - dt;
  pt.closed = false;
  pt.dynamic_constraints_ignorable = true;  // followingMode="position"
  auto vertex = [](double x, double y, double z, double t) {
    traffic_simulator_msgs::msg::Vertex v;
    v.position.position.x = x;
    v.position.position.y = y;
    v.position.position.z = z;
    v.time = t;
    return v;
  };
  pt.shape.vertices.push_back(vertex(240.0, -143.0, 0.0, nan));
  pt.shape.vertices.push_back(vertex(240.0, -143.0, 0.0, 0.0));
  pt.shape.vertices.push_back(vertex(252.0, -143.0, 0.0, 8.0));

  bool done = false;
  for (int k = 0; k < steps; ++k) {
    if (not done) {
      const auto speed = es.action_status.twist.linear.x;
      const auto updated = traffic_simulator::follow_trajectory::makeUpdatedStatus(
        es, pt, bp, dt, matching_distance, std::isnan(target) ? speed : target);
      if (updated) {
        es = static_cast<traffic_simulator_msgs::msg::EntityStatus>(*updated);
      } else {
        done = true;
        std::fprintf(stderr, "nullopt at step %d\n", k);
      }
    }
    const auto yaw = math::geometry::convertQuaternionToEulerAngle(es.pose.orientation).z;
    std::printf(
      "%.9f %.9f %.9f %.9f %.9f\n", es.pose.position.x, es.pose.position.y, es.pose.position.z,
      yaw, es.action_status.twist.linear.x);
  }
}
