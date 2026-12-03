#!/usr/bin/env python3
import math
import itertools

import rospy
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from mavros_msgs.msg import State
from mavros_msgs.msg import GlobalPositionTarget
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64


current_state = None
current_fix = None
current_rel_alt = None


def state_cb(msg):
    global current_state
    current_state = msg


def fix_cb(msg):
    global current_fix
    current_fix = msg


def rel_alt_cb(msg):
    global current_rel_alt
    current_rel_alt = msg.data


def haversine(lat1, lon1, lat2, lon2):
    """Great-circle distance in meters between two lat/lon points."""
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


def route_length(home, order):
    """Total length of home -> waypoints (in given order) -> home."""
    total = 0.0
    prev = home
    for wp in order:
        total += haversine(prev[0], prev[1], wp["lat"], wp["lon"])
        prev = (wp["lat"], wp["lon"])
    total += haversine(prev[0], prev[1], home[0], home[1])
    return total


def brute_force_order(home, waypoints):
    """Try every permutation of waypoints and return the shortest closed route."""
    best_order = None
    best_len = float("inf")
    n_checked = 0

    for perm in itertools.permutations(waypoints):
        n_checked += 1
        length = route_length(home, perm)
        labels = " -> ".join(wp["label"] for wp in perm)
        rospy.logdebug(f"[BF] {labels}: {length:.1f} m")
        if length < best_len:
            best_len = length
            best_order = list(perm)

    rospy.loginfo(f"[BF] Checked {n_checked} permutations")
    rospy.loginfo(
        "[BF] Best route: HOME -> "
        + " -> ".join(wp["label"] for wp in best_order)
        + f" -> HOME ({best_len:.1f} m)"
    )
    return best_order, best_len


def goto_position_and_wait(pub, latitude, longitude, altitude, wait_seconds=45, label="",
                           arrive_radius=1.0, alt_tol=0.5, timeout=60.0):
    """Publish target until the drone is within arrive_radius (m) horizontally
    and alt_tol (m) vertically, then hold the target for wait_seconds."""
    rate = rospy.Rate(10)

    goal = GlobalPositionTarget()
    goal.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
    goal.type_mask = (
        GlobalPositionTarget.IGNORE_VX |
        GlobalPositionTarget.IGNORE_VY |
        GlobalPositionTarget.IGNORE_VZ |
        GlobalPositionTarget.IGNORE_AFX |
        GlobalPositionTarget.IGNORE_AFY |
        GlobalPositionTarget.IGNORE_AFZ |
        GlobalPositionTarget.IGNORE_YAW |
        GlobalPositionTarget.IGNORE_YAW_RATE
    )
    goal.latitude  = latitude
    goal.longitude = longitude
    goal.altitude  = altitude

    rospy.loginfo(f"[{label}] Going to target: lat={latitude}, lon={longitude}, alt={altitude}")

    start = rospy.Time.now()
    reached = False
    while not rospy.is_shutdown():
        goal.header.stamp = rospy.Time.now()
        pub.publish(goal)

        if current_fix is not None and current_rel_alt is not None:
            dist = haversine(current_fix.latitude, current_fix.longitude, latitude, longitude)
            alt_err = abs(current_rel_alt - altitude)
            rospy.loginfo_throttle(2, f"[{label}] dist={dist:.2f} m, alt_err={alt_err:.2f} m")
            if dist < arrive_radius and alt_err < alt_tol:
                reached = True
                break

        if (rospy.Time.now() - start).to_sec() > timeout:
            break
        rate.sleep()

    if reached:
        rospy.loginfo(f"[{label}] Target reached. Waiting {wait_seconds}s...")
    else:
        rospy.logwarn(f"[{label}] Arrival timeout ({timeout:.0f}s). Waiting {wait_seconds}s anyway...")

    wait_end = rospy.Time.now() + rospy.Duration(wait_seconds)
    while not rospy.is_shutdown() and rospy.Time.now() < wait_end:
        goal.header.stamp = rospy.Time.now()
        pub.publish(goal)
        rate.sleep()

    rospy.loginfo(f"[{label}] Wait complete.")
    return reached


def return_to_launch():
    rospy.wait_for_service('mavros/set_mode')
    try:
        set_mode_srv = rospy.ServiceProxy('mavros/set_mode', SetMode)
        resp = set_mode_srv(custom_mode="RTL")
        if resp.mode_sent:
            rospy.loginfo("RTL mode active: Drone returning to launch point")
        else:
            rospy.logwarn("Failed to set RTL mode")
    except rospy.ServiceException as e:
        rospy.logerr("Service error: %s" % e)


def main():
    global current_state

    rospy.init_node('guided_arm_takeoff_node')
    rospy.Subscriber('mavros/state', State, state_cb)
    rospy.Subscriber('mavros/global_position/global', NavSatFix, fix_cb)
    rospy.Subscriber('mavros/global_position/rel_alt', Float64, rel_alt_cb)

    # Single setpoint publisher shared by all waypoints
    setpoint_pub = rospy.Publisher('/mavros/setpoint_raw/global', GlobalPositionTarget, queue_size=10)

    rospy.wait_for_service('mavros/cmd/arming')
    rospy.wait_for_service('mavros/set_mode')
    rospy.wait_for_service('/mavros/cmd/takeoff')

    arm_srv      = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)
    set_mode_srv = rospy.ServiceProxy('mavros/set_mode', SetMode)
    takeoff_srv  = rospy.ServiceProxy('/mavros/cmd/takeoff', CommandTOL)

    rate = rospy.Rate(10)

    while not rospy.is_shutdown() and (current_state is None or not current_state.connected):
        rospy.loginfo("Waiting for FCU connection...")
        rate.sleep()

    rospy.loginfo("FCU connected")

    # Home position = GPS fix before takeoff (used for route planning)
    while not rospy.is_shutdown() and current_fix is None:
        rospy.loginfo_throttle(2, "Waiting for GPS fix...")
        rate.sleep()
    home = (current_fix.latitude, current_fix.longitude)
    rospy.loginfo(f"Home position: lat={home[0]}, lon={home[1]}")

    waypoints = [
        {"lat": -35.3632421, "lon": 149.1651000, "alt": 3.0, "label": "Point 1"},
        {"lat": -35.3635000, "lon": 149.1655000, "alt": 3.0, "label": "Point 2"},
        {"lat": -35.3638000, "lon": 149.1650000, "alt": 3.0, "label": "Point 3"},
        {"lat": -35.3640000, "lon": 149.1645000, "alt": 3.0, "label": "Point 4"},
    ]

    # Brute-force route planning before takeoff
    best_order, _ = brute_force_order(home, waypoints)

    last_request = rospy.Time.now()
    while not rospy.is_shutdown():
        if current_state.mode != "GUIDED":
            if (rospy.Time.now() - last_request) > rospy.Duration(5.0):
                resp = set_mode_srv(custom_mode="GUIDED")
                if resp.mode_sent:
                    rospy.loginfo("GUIDED mode active")
                last_request = rospy.Time.now()
        else:
            break
        rate.sleep()

    while not rospy.is_shutdown() and not current_state.armed:
        if (rospy.Time.now() - last_request) > rospy.Duration(5.0):
            arm_srv(True)
            rospy.loginfo("Arming...")
            last_request = rospy.Time.now()
        rate.sleep()

    rospy.loginfo("Drone armed!")

    altitude = 3.0
    try:
        resp = takeoff_srv(altitude=altitude, latitude=0, longitude=0, min_pitch=0, yaw=0)
        if resp.success:
            rospy.loginfo("Takeoff started!")
        else:
            rospy.logwarn("Takeoff command failed!")
    except rospy.ServiceException as e:
        rospy.logerr("Takeoff service error: %s" % e)

    rospy.sleep(10)

    for wp in best_order:
        goto_position_and_wait(
            setpoint_pub,
            latitude=wp["lat"],
            longitude=wp["lon"],
            altitude=wp["alt"],
            wait_seconds=45,
            label=wp["label"]
        )

    rospy.loginfo("All points complete. Starting RTL.")
    return_to_launch()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
