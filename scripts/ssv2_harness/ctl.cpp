// 225: SSv2's FollowWaypointController::getAcceleration on stdin lines
// "remaining_time remaining_distance speed accel with_braking", one result per line.
#include <traffic_simulator/behavior/follow_waypoint_controller.hpp>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
using traffic_simulator::follow_trajectory::FollowWaypointController;
int main()
{
  traffic_simulator_msgs::msg::BehaviorParameter bp;
  bp.dynamic_constraints.max_speed = 50.0;
  bp.dynamic_constraints.max_acceleration = 10.0;
  bp.dynamic_constraints.max_acceleration_rate = 3.0;
  bp.dynamic_constraints.max_deceleration = 10.0;
  bp.dynamic_constraints.max_deceleration_rate = 3.0;
  if (const char * env = std::getenv("BP")) {
    std::istringstream s(env);
    s >> bp.dynamic_constraints.max_speed >> bp.dynamic_constraints.max_acceleration >>
      bp.dynamic_constraints.max_acceleration_rate >> bp.dynamic_constraints.max_deceleration >>
      bp.dynamic_constraints.max_deceleration_rate;
  }
  auto upd = [](const traffic_simulator_msgs::msg::EntityStatus & s,
                const geometry_msgs::msg::Vector3 &) { return s; };
  auto dist = [](const geometry_msgs::msg::Point &, const geometry_msgs::msg::Point &) {
    return 0.0;
  };
  std::string line;
  std::cout.precision(17);
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    double rt, d, v, a;
    int wb;
    in >> rt >> d >> v >> a >> wb;
    traffic_simulator_msgs::msg::EntityStatus es;
    es.action_status.twist.linear.x = v;
    es.action_status.accel.linear.x = a;
    FollowWaypointController c(bp, 0.05, wb != 0);
    try {
      std::cout << c.getAcceleration(rt, d, es, upd, dist) << std::endl;
    } catch (const std::exception & e) {
      std::cout << "ERR " << e.what() << std::endl;
    }
  }
}
