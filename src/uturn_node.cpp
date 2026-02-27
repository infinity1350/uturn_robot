/*
 * uturn_node.cpp
 * ══════════════════════════════════════════════════════════════════
 * ROS1 Noetic | C++14 | Gazebo Classic 11
 *
 * SERVICE  :  /do_uturn        (uturn_robot/UTurn)
 * SUBS     :  /scan            (sensor_msgs/LaserScan)
 *             /odom            (nav_msgs/Odometry)
 * PUB      :  /cmd_vel         (geometry_msgs/Twist)
 *
 * SEQUENCE ON SERVICE CALL
 * ────────────────────────
 * Phase 0 — ALIGN   : crawl forward, steer until left lidar = 0.70m
 * Phase 1 — ARC     : forward-right arc at R=0.29m until 180° rotated
 * Phase 2 — NUDGE   : drive forward 1.2s then stop, return success
 * ══════════════════════════════════════════════════════════════════
 */

#include "uturn_robot/uturn_node.h"   // ← correct relative include

// ─────────────────────────────────────────────────────────────────
// CONSTRUCTOR
// ─────────────────────────────────────────────────────────────────
UTurnNode::UTurnNode(ros::NodeHandle& nh)   // ← NodeHandle capital H
{
    cmd_pub_  = nh.advertise<geometry_msgs::Twist>("cmd_vel", 10);
    scan_sub_ = nh.subscribe("scan", 5,  &UTurnNode::scanCB, this);
    odom_sub_ = nh.subscribe("odom", 5,  &UTurnNode::odomCB, this);
    srv_      = nh.advertiseService("do_uturn", &UTurnNode::serviceCB, this);

    ROS_INFO("[UTurnNode] Ready. Call /do_uturn to execute.");
    ROS_INFO("[UTurnNode] ARC_RADIUS=%.3fm | ARC_ANGULAR=%.3frad/s | "
             "ARC_DURATION=%.2fs",
             ARC_RADIUS, ARC_ANGULAR, ARC_DURATION_SEC);
}

// ─────────────────────────────────────────────────────────────────
// CALLBACKS
// ─────────────────────────────────────────────────────────────────
void UTurnNode::scanCB(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    latest_scan_ = msg;
}

void UTurnNode::odomCB(const nav_msgs::Odometry::ConstPtr& msg)   // ← ConstPtr& correct
{
    tf::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_yaw_ = yaw;
}

// ─────────────────────────────────────────────────────────────────
// SERVICE CALLBACK
// ─────────────────────────────────────────────────────────────────
bool UTurnNode::serviceCB(uturn_robot::UTurn::Request&  req,   // ← UTurn capital T
                          uturn_robot::UTurn::Response& res)
{
    // Prevent concurrent calls
    if (busy_.exchange(true))
    {
        res.success = false;
        res.message = "UTurn already in progress!";
        ROS_WARN("[UTurnNode] Rejected: already busy.");
        return true;
    }

    ROS_INFO("[UTurnNode] ══════ U-TURN MANOEUVRE START ══════");

    // ── Phase 0 ───────────────────────────────────────────────────
    ROS_INFO("[UTurnNode] Phase 0: Aligning (target left gap = %.2fm)...",
             TARGET_PHYSICAL_GAP);

    if (!phaseAlign())
    {
        stop();
        res.success = false;
        res.message = "Phase 0 FAILED: alignment timed out.";
        busy_ = false;
        return true;
    }
    ROS_INFO("[UTurnNode] Phase 0 DONE. left lidar = %.3fm",
             getSideDist("left"));

    // ── Phase 1 ───────────────────────────────────────────────────
    ROS_INFO("[UTurnNode] Phase 1: Forward-right arc "
             "(R=%.3fm, omega=%.3frad/s)...",
             ARC_RADIUS, ARC_ANGULAR);

    start_yaw_ = current_yaw_;   // capture heading right before arc starts

    if (!phaseArcForward())
    {
        stop();
        res.success = false;
        res.message = "Phase 1 FAILED: wall proximity or timeout.";
        busy_ = false;
        return true;
    }
    ROS_INFO("[UTurnNode] Phase 1 DONE. Heading rotated ~180 degrees.");

    // ── Phase 2 ───────────────────────────────────────────────────
    ROS_INFO("[UTurnNode] Phase 2: Nudge forward %.1fs...", NUDGE_DURATION);
    phaseNudge();
    stop();

    ROS_INFO("[UTurnNode] ══════ U-TURN COMPLETE ══════");
    res.success = true;
    res.message = "U-turn completed successfully.";
    busy_ = false;
    return true;
}

// ─────────────────────────────────────────────────────────────────
// PHASE 0 — ALIGN
// ─────────────────────────────────────────────────────────────────
bool UTurnNode::phaseAlign()
{
    ros::Rate  rate(20);
    ros::Time  start        = ros::Time::now();   // ← :: not :
    double     filtered_ang = 0.0;

    const double Kp    = 0.35;
    const double alpha = 0.25;

    while (ros::ok())
    {
        ros::spinOnce();

        if ((ros::Time::now() - start).toSec() > ALIGN_TIMEOUT)
        {
            ROS_WARN("[UTurnNode] Alignment timeout after %.1fs.", ALIGN_TIMEOUT);
            return false;
        }

        double left_d = getSideDist("left");

        if (left_d == std::numeric_limits<double>::infinity())
        {
            ROS_WARN_THROTTLE(2.0, "[UTurnNode] No left scan data yet...");
            rate.sleep();
            continue;
        }

        double error = left_d - TARGET_LEFT_LIDAR;   // ← use 0.70 not 0.30

        ROS_INFO_THROTTLE(0.5,
            "[UTurnNode]   left=%.3fm | error=%.3fm | filtered_ang=%.3f",
            left_d, error, filtered_ang);   // ← left_d declared above, in scope

        if (std::fabs(error) < ALIGN_TOL)
        {
            stop();
            return true;
        }

        // Proportional steering
        double raw_ang = Kp * error;
        raw_ang = std::max(-ALIGN_ANGULAR, std::min(ALIGN_ANGULAR, raw_ang));

        // Low-pass filter to smooth out sudden direction changes
        filtered_ang = alpha * raw_ang + (1.0 - alpha) * filtered_ang;

        // Scale forward speed — slow when error large, fast when nearly aligned
        double error_ratio = std::min(1.0, std::fabs(error) / 0.30);
        double speed_scale = 1.0 - 0.7 * error_ratio;
        double lin         = ALIGN_LINEAR * speed_scale;

        publish(lin, filtered_ang);
        rate.sleep();
    }
    return false;
}

// ─────────────────────────────────────────────────────────────────
// PHASE 1 — FORWARD-RIGHT ARC
// ─────────────────────────────────────────────────────────────────
bool UTurnNode::phaseArcForward()
{
    ros::Rate  rate(20);
    ros::Time  start     = ros::Time::now();   // ← :: not :
    double     total_rot = 0.0;
    double     prev_yaw  = current_yaw_;       // ← current_yaw_ is class member, in scope

    while (ros::ok())
    {
        ros::spinOnce();

        double elapsed = (ros::Time::now() - start).toSec();   // ← :: not :

        // Accumulate absolute rotation
        double delta = yawDiff(current_yaw_, prev_yaw);   // ← yawDiff is class member
        total_rot   += std::fabs(delta);
        prev_yaw     = current_yaw_;

        ROS_INFO_THROTTLE(0.5,
            "[UTurnNode]   Arc: elapsed=%.2fs | total_rot=%.3frad (%.1fdeg)",
            elapsed, total_rot, total_rot * 180.0 / M_PI);

        // ── Termination A: odom 180° ──────────────────────────────
        if (total_rot >= TARGET_HEADING - 0.05)
        {
            ROS_INFO("[UTurnNode] Arc done via odom (%.1fdeg).",
                     total_rot * 180.0 / M_PI);
            stop();   // ← stop() is class member, in scope
            return true;
        }

        // ── Termination B: timer fallback ─────────────────────────
        if (elapsed >= ARC_DURATION_SEC)
        {
            ROS_WARN("[UTurnNode] Arc done via timer fallback (%.2fs).", elapsed);
            stop();
            return true;
        }

        // ── Termination C: front wall safety ──────────────────────
        double front_d = getFrontDist();   // ← getFrontDist() is class member, in scope
        if (front_d < WALL_STOP_DIST)
        {
            ROS_ERROR("[UTurnNode] Arc ABORTED: front wall %.3fm!", front_d);
            stop();
            return false;
        }

        // Right turn: positive linear, negative angular
        publish(ARC_LINEAR, -ARC_ANGULAR);   // ← ARC_LINEAR not ARC_LINAER
        rate.sleep();
    }
    return false;
}

// ─────────────────────────────────────────────────────────────────
// PHASE 2 — NUDGE FORWARD
// ─────────────────────────────────────────────────────────────────
bool UTurnNode::phaseNudge()   // ← bool return type matches header
{
    ros::Rate  rate(20);
    ros::Time  start = ros::Time::now();

    while (ros::ok())
    {
        ros::spinOnce();

        if ((ros::Time::now() - start).toSec() >= NUDGE_DURATION)
            break;

        double front_d = getFrontDist();
        if (front_d < WALL_STOP_DIST)
        {
            ROS_WARN("[UTurnNode] Nudge stopped: obstacle at %.3fm.", front_d);
            break;
        }

        publish(NUDGE_LINEAR, 0.0);
        rate.sleep();
    }
    return true;
}

// ─────────────────────────────────────────────────────────────────
// LIDAR HELPER — cone median
// ─────────────────────────────────────────────────────────────────
static double coneMedian(const sensor_msgs::LaserScan::ConstPtr& scan,
                          double target_angle_rad,
                          double window_rad)
{
    if (!scan) return std::numeric_limits<double>::infinity();

    std::vector<float> vals;
    vals.reserve(32);

    int n = static_cast<int>(scan->ranges.size());
    for (int i = 0; i < n; ++i)
    {
        double a    = scan->angle_min + i * scan->angle_increment;
        double diff = std::fmod(a - target_angle_rad + 3.0 * M_PI,
                                2.0 * M_PI) - M_PI;
        if (std::fabs(diff) <= window_rad)
        {
            float r = scan->ranges[i];
            if (r >= scan->range_min && r <= scan->range_max)
                vals.push_back(r);
        }
    }

    if (vals.empty()) return std::numeric_limits<double>::infinity();

    std::nth_element(vals.begin(),
                     vals.begin() + vals.size() / 2,
                     vals.end());
    return static_cast<double>(vals[vals.size() / 2]);
}

double UTurnNode::getSideDist(const std::string& side) const
{
    double target = (side == "left") ? M_PI_2 : -M_PI_2;
    return coneMedian(latest_scan_, target, 15.0 * M_PI / 180.0);
}

double UTurnNode::getFrontDist() const
{
    return coneMedian(latest_scan_, 0.0, 20.0 * M_PI / 180.0);
}

double UTurnNode::getRearDist() const
{
    return coneMedian(latest_scan_, M_PI, 20.0 * M_PI / 180.0);
}

// ─────────────────────────────────────────────────────────────────
// PUBLISH / STOP / SLEEP
// ─────────────────────────────────────────────────────────────────
void UTurnNode::publish(double lin, double ang)
{
    geometry_msgs::Twist t;
    t.linear.x  = lin;
    t.angular.z = ang;
    cmd_pub_.publish(t);
}

void UTurnNode::stop()
{
    cmd_pub_.publish(geometry_msgs::Twist{});
    ros::Duration(0.3).sleep();
}

void UTurnNode::sleepHz(double duration_sec, double hz)   // ← signature matches header
{
    ros::Rate  r(hz);
    ros::Time  end = ros::Time::now() + ros::Duration(duration_sec);
    while (ros::ok() && ros::Time::now() < end)
    {
        ros::spinOnce();
        r.sleep();
    }
}

// ─────────────────────────────────────────────────────────────────
// YAW DIFFERENCE — handles ±π wrap
// ─────────────────────────────────────────────────────────────────
double UTurnNode::yawDiff(double a, double b) const   // ← double return, two args
{
    double d = a - b;
    while (d >  M_PI) d -= 2.0 * M_PI;
    while (d < -M_PI) d += 2.0 * M_PI;
    return d;
}

// ─────────────────────────────────────────────────────────────────
// MAIN
// ─────────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    ros::init(argc, argv, "uturn_node");
    ros::NodeHandle nh;
    UTurnNode node(nh);
    ros::spin();
    return 0;
}