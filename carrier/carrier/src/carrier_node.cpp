// Brute-force waypoint ordering + GUIDED mission (ArduPilot / MAVROS, ROS1)
#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/GlobalPositionTarget.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Float64.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

struct Waypoint
{
  double lat;
  double lon;
  double alt;
  std::string label;
};

// Latest messages (updated in callbacks via ros::spinOnce)
static mavros_msgs::State current_state;
static bool have_state = false;
static sensor_msgs::NavSatFix current_fix;
static bool have_fix = false;
static double current_rel_alt = 0.0;
static bool have_rel_alt = false;

void stateCb(const mavros_msgs::State::ConstPtr& msg)
{
  current_state = *msg;
  have_state = true;
}

void fixCb(const sensor_msgs::NavSatFix::ConstPtr& msg)
{
  current_fix = *msg;
  have_fix = true;
}

void relAltCb(const std_msgs::Float64::ConstPtr& msg)
{
  current_rel_alt = msg->data;
  have_rel_alt = true;
}

// Great-circle distance in meters between two lat/lon points
double haversine(double lat1, double lon1, double lat2, double lon2)
{
  const double R = 6371000.0;
  const double d2r = M_PI / 180.0;
  const double p1 = lat1 * d2r, p2 = lat2 * d2r;
  const double dp = (lat2 - lat1) * d2r;
  const double dl = (lon2 - lon1) * d2r;
  const double a = std::sin(dp / 2) * std::sin(dp / 2) +
                   std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
  return 2.0 * R * std::asin(std::sqrt(a));
}

// Total length of home -> waypoints (in given order) -> home
double routeLength(double home_lat, double home_lon,
                   const std::vector<Waypoint>& wps, const std::vector<int>& order)
{
  double total = 0.0;
  double plat = home_lat, plon = home_lon;
  for (int i : order)
  {
    total += haversine(plat, plon, wps[i].lat, wps[i].lon);
    plat = wps[i].lat;
    plon = wps[i].lon;
  }
  total += haversine(plat, plon, home_lat, home_lon);
  return total;
}

std::string orderToString(const std::vector<Waypoint>& wps, const std::vector<int>& order)
{
  std::string s;
  for (size_t k = 0; k < order.size(); ++k)
  {
    if (k) s += " -> ";
    s += wps[order[k]].label;
  }
  return s;
}

// Try every permutation of waypoints and return the shortest closed route
std::vector<Waypoint> bruteForceOrder(double home_lat, double home_lon,
                                      const std::vector<Waypoint>& wps, double& best_len)
{
  std::vector<int> idx(wps.size());
  std::iota(idx.begin(), idx.end(), 0);  // sorted start -> next_permutation covers all n!

  std::vector<int> best_idx = idx;
  best_len = std::numeric_limits<double>::infinity();
  int n_checked = 0;

  do
  {
    ++n_checked;
    const double len = routeLength(home_lat, home_lon, wps, idx);
    ROS_DEBUG("[BF] %s: %.1f m", orderToString(wps, idx).c_str(), len);
    if (len < best_len)
    {
      best_len = len;
      best_idx = idx;
    }
  } while (std::next_permutation(idx.begin(), idx.end()));

  ROS_INFO("[BF] Checked %d permutations", n_checked);
  ROS_INFO("[BF] Best route: HOME -> %s -> HOME (%.1f m)",
           orderToString(wps, best_idx).c_str(), best_len);

  std::vector<Waypoint> out;
  for (int i : best_idx) out.push_back(wps[i]);
  return out;
}

// Publish target until within arrive_radius (m) horizontally and alt_tol (m)
// vertically, then hold the target for wait_seconds. Returns true if reached.
bool gotoPositionAndWait(ros::Publisher& pub, const Waypoint& wp, double wait_seconds = 45.0,
                         double arrive_radius = 1.0, double alt_tol = 0.5, double timeout = 60.0)
{
  ros::Rate rate(10);

  mavros_msgs::GlobalPositionTarget goal;
  goal.coordinate_frame = mavros_msgs::GlobalPositionTarget::FRAME_GLOBAL_REL_ALT;
  goal.type_mask =
      mavros_msgs::GlobalPositionTarget::IGNORE_VX |
      mavros_msgs::GlobalPositionTarget::IGNORE_VY |
      mavros_msgs::GlobalPositionTarget::IGNORE_VZ |
      mavros_msgs::GlobalPositionTarget::IGNORE_AFX |
      mavros_msgs::GlobalPositionTarget::IGNORE_AFY |
      mavros_msgs::GlobalPositionTarget::IGNORE_AFZ |
      mavros_msgs::GlobalPositionTarget::IGNORE_YAW |
      mavros_msgs::GlobalPositionTarget::IGNORE_YAW_RATE;
  goal.latitude = wp.lat;
  goal.longitude = wp.lon;
  goal.altitude = wp.alt;

  const char* label = wp.label.c_str();
  ROS_INFO("[%s] Going to target: lat=%.7f, lon=%.7f, alt=%.1f", label, wp.lat, wp.lon, wp.alt);

  const ros::Time start = ros::Time::now();
  bool reached = false;
  while (ros::ok())
  {
    goal.header.stamp = ros::Time::now();
    pub.publish(goal);
    ros::spinOnce();

    if (have_fix && have_rel_alt)
    {
      const double dist = haversine(current_fix.latitude, current_fix.longitude, wp.lat, wp.lon);
      const double alt_err = std::fabs(current_rel_alt - wp.alt);
      ROS_INFO_THROTTLE(2, "[%s] dist=%.2f m, alt_err=%.2f m", label, dist, alt_err);
      if (dist < arrive_radius && alt_err < alt_tol)
      {
        reached = true;
        break;
      }
    }

    if ((ros::Time::now() - start).toSec() > timeout) break;
    rate.sleep();
  }

  if (reached)
    ROS_INFO("[%s] Target reached. Waiting %.0fs...", label, wait_seconds);
  else
    ROS_WARN("[%s] Arrival timeout (%.0fs). Waiting %.0fs anyway...", label, timeout, wait_seconds);

  const ros::Time wait_end = ros::Time::now() + ros::Duration(wait_seconds);
  while (ros::ok() && ros::Time::now() < wait_end)
  {
    goal.header.stamp = ros::Time::now();
    pub.publish(goal);
    ros::spinOnce();
    rate.sleep();
  }

  ROS_INFO("[%s] Wait complete.", label);
  return reached;
}

void returnToLaunch(ros::ServiceClient& set_mode_client)
{
  mavros_msgs::SetMode srv;
  srv.request.custom_mode = "RTL";
  if (set_mode_client.call(srv))
  {
    if (srv.response.mode_sent)
      ROS_INFO("RTL mode active: Drone returning to launch point");
    else
      ROS_WARN("Failed to set RTL mode");
  }
  else
  {
    ROS_ERROR("Service error: mavros/set_mode call failed");
  }
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "carrier_node");
  ros::NodeHandle nh;

  ros::Subscriber state_sub = nh.subscribe("mavros/state", 10, stateCb);
  ros::Subscriber fix_sub = nh.subscribe("mavros/global_position/global", 10, fixCb);
  ros::Subscriber alt_sub = nh.subscribe("mavros/global_position/rel_alt", 10, relAltCb);

  // Single setpoint publisher shared by all waypoints
  ros::Publisher setpoint_pub =
      nh.advertise<mavros_msgs::GlobalPositionTarget>("/mavros/setpoint_raw/global", 10);

  ros::service::waitForService("mavros/cmd/arming");
  ros::service::waitForService("mavros/set_mode");
  ros::service::waitForService("/mavros/cmd/takeoff");

  ros::ServiceClient arm_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
  ros::ServiceClient takeoff_client = nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");

  ros::Rate rate(10);

  while (ros::ok() && (!have_state || !current_state.connected))
  {
    ROS_INFO("Waiting for FCU connection...");
    ros::spinOnce();
    rate.sleep();
  }
  ROS_INFO("FCU connected");

  // Home position = GPS fix before takeoff (used for route planning)
  while (ros::ok() && !have_fix)
  {
    ROS_INFO_THROTTLE(2, "Waiting for GPS fix...");
    ros::spinOnce();
    rate.sleep();
  }
  const double home_lat = current_fix.latitude;
  const double home_lon = current_fix.longitude;
  ROS_INFO("Home position: lat=%.7f, lon=%.7f", home_lat, home_lon);

  const std::vector<Waypoint> waypoints = {
      {-35.3632421, 149.1651000, 3.0, "Point 1"},
      {-35.3635000, 149.1655000, 3.0, "Point 2"},
      {-35.3638000, 149.1650000, 3.0, "Point 3"},
      {-35.3640000, 149.1645000, 3.0, "Point 4"},
  };

  // Brute-force route planning before takeoff
  double best_len = 0.0;
  const std::vector<Waypoint> best_order = bruteForceOrder(home_lat, home_lon, waypoints, best_len);

  ros::Time last_request = ros::Time::now();
  while (ros::ok())
  {
    ros::spinOnce();
    if (current_state.mode != "GUIDED")
    {
      if (ros::Time::now() - last_request > ros::Duration(5.0))
      {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = "GUIDED";
        if (set_mode_client.call(srv) && srv.response.mode_sent)
          ROS_INFO("GUIDED mode active");
        last_request = ros::Time::now();
      }
    }
    else
    {
      break;
    }
    rate.sleep();
  }

  while (ros::ok() && !current_state.armed)
  {
    if (ros::Time::now() - last_request > ros::Duration(5.0))
    {
      mavros_msgs::CommandBool srv;
      srv.request.value = true;
      arm_client.call(srv);
      ROS_INFO("Arming...");
      last_request = ros::Time::now();
    }
    ros::spinOnce();
    rate.sleep();
  }
  ROS_INFO("Drone armed!");

  mavros_msgs::CommandTOL takeoff;
  takeoff.request.altitude = 3.0;
  takeoff.request.latitude = 0;
  takeoff.request.longitude = 0;
  takeoff.request.min_pitch = 0;
  takeoff.request.yaw = 0;
  if (takeoff_client.call(takeoff))
  {
    if (takeoff.response.success)
      ROS_INFO("Takeoff started!");
    else
      ROS_WARN("Takeoff command failed!");
  }
  else
  {
    ROS_ERROR("Takeoff service error: call failed");
  }

  // Wait for climb while keeping callbacks serviced
  const ros::Time climb_end = ros::Time::now() + ros::Duration(10.0);
  while (ros::ok() && ros::Time::now() < climb_end)
  {
    ros::spinOnce();
    rate.sleep();
  }

  for (const auto& wp : best_order)
    gotoPositionAndWait(setpoint_pub, wp, 45.0);

  ROS_INFO("All points complete. Starting RTL.");
  returnToLaunch(set_mode_client);

  return 0;
}
