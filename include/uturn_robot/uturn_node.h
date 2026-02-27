#pragma once

// ── ROS core ─────────────────────────────────────────────────────────────────
#include <ros/ros.h>

// ── Message types ─────────────────────────────────────────────────────────────
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>

// ── TF for quaternion → RPY ───────────────────────────────────────────────────
#include <tf/tf.h>

// ── Auto-generated service header (from srv/UTurn.srv) ────────────────────────
#include <uturn_robot/UTurn.h>        // ← THIS was missing — caused "uturn_robot not declared"

// ── Standard library ──────────────────────────────────────────────────────────
#include <cmath>
#include <vector>
#include <algorithm>
#include <atomic>
#include <limits>

// ═════════════════════════════════════════════════════════════════════════════
//  GEOMETRY & TUNING CONSTANTS
// ═════════════════════════════════════════════════════════════════════════════

// ── Gangway / robot dimensions ────────────────────────────────────────────────
static constexpr double GANGWAY_WIDTH     = 2.00;   // m  total corridor width (Y)
static constexpr double ROBOT_HALF_W      = 0.40;   // m  half of 0.8m robot width
static constexpr double ROBOT_HALF_L      = 0.40;   // m  half of 0.8m robot length
static constexpr double ROBOT_HALF_DIAG   = 0.566;  // m  sqrt(0.4^2 + 0.4^2)

// ── Alignment targets ─────────────────────────────────────────────────────────
static constexpr double TARGET_PHYSICAL_GAP  = 0.30; // m  desired left edge → left wall
static constexpr double TARGET_LEFT_LIDAR    = 0.70; // m  lidar reads this when aligned
//  derivation: GANGWAY_WIDTH - TARGET_PHYSICAL_GAP - ROBOT_HALF_W
//            = 2.0 - 0.30 - 0.40 ... wait:
//  left wall at Y=2.0, robot centre at Y=1.30 when aligned
//  lidar reading = 2.0 - 1.30 = 0.70m ✓

// ── Arc geometry ─────────────────────────────────────────────────────────────
// Right gap after alignment = 2.0 - 0.30 - 0.80 = 0.90m
// Safe arc radius = right_gap - ROBOT_HALF_DIAG - small_margin
//                 = 0.90 - 0.566 - 0.04 = 0.294m → use 0.29m
static constexpr double ARC_RADIUS        = 0.29;   // m  conservative safe radius
static constexpr double ARC_LINEAR        = 0.12;   // m/s  forward speed during arc
static constexpr double ARC_ANGULAR       = ARC_LINEAR / ARC_RADIUS; // rad/s ≈ 0.414

// ── Speeds ────────────────────────────────────────────────────────────────────
static constexpr double ALIGN_LINEAR      = 0.08;   // m/s  max forward speed in alignment
static constexpr double ALIGN_ANGULAR     = 0.35;   // rad/s  max steering in alignment
static constexpr double NUDGE_LINEAR      = 0.10;   // m/s  post-turn forward nudge

// ── Tolerances and thresholds ─────────────────────────────────────────────────
static constexpr double ALIGN_TOL         = 0.04;   // m  alignment dead-band
static constexpr double WALL_STOP_DIST    = 0.35;   // m  emergency front-wall abort
static constexpr double TARGET_HEADING    = M_PI;   // rad  goal = 180° rotation

// ── Timing ────────────────────────────────────────────────────────────────────
static constexpr double ARC_DURATION_SEC  = (M_PI / ARC_ANGULAR) + 0.5; // s  timer fallback
static constexpr double NUDGE_DURATION    = 1.2;    // s
static constexpr double ALIGN_TIMEOUT     = 20.0;   // s  give up if never aligns

// ═════════════════════════════════════════════════════════════════════════════
//  CLASS DECLARATION
// ═════════════════════════════════════════════════════════════════════════════
class UTurnNode
{
public:
    explicit UTurnNode(ros::NodeHandle& nh);  // ← NodeHandle capital H

private:
    // ── ROS handles ──────────────────────────────────────────────────────────
    ros::Subscriber    scan_sub_;
    ros::Subscriber    odom_sub_;
    ros::Publisher     cmd_pub_;
    ros::ServiceServer srv_;

    // ── Shared state (written by callbacks, read by phases) ──────────────────
    sensor_msgs::LaserScan::ConstPtr latest_scan_;
    double current_yaw_  = 0.0;
    double start_yaw_    = 0.0;
    std::atomic<bool> busy_{false};

    // ── Callbacks ────────────────────────────────────────────────────────────
    void scanCB(const sensor_msgs::LaserScan::ConstPtr& msg);   // ← const& correct
    void odomCB(const nav_msgs::Odometry::ConstPtr& msg);        // ← ConstPtr& correct
    bool serviceCB(uturn_robot::UTurn::Request&  req,            // ← UTurn capital T
                   uturn_robot::UTurn::Response& res);

    // ── Manoeuvre phases ─────────────────────────────────────────────────────
    bool phaseAlign();         // Phase 0: lidar-based lateral alignment
    bool phaseArcForward();    // Phase 1: forward-right arc 180°
    bool phaseNudge();         // Phase 2: short forward drive  ← bool not void

    // ── Helpers ──────────────────────────────────────────────────────────────
    double getSideDist(const std::string& side) const;
    double getFrontDist() const;
    double getRearDist()  const;
    void   publish(double lin, double ang);
    void   stop();
    void   sleepHz(double duration_sec, double hz = 20.0);  // ← signature matches .cpp
    double yawDiff(double a, double b) const;               // ← double return, two args
};