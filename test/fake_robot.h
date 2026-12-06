#pragma once

/**
 * A fake robot with walls, to test the recalage bordure of GoalStrat without Gazebo nor main_strat.
 *
 * It plays the roles of main_strat (obeys the strat_movement orders), of the motors/odometry
 * (publishes the TF odom -> base_link), of map_odom_publisher (publishes map -> odom and serves
 * correct_pose, with the same rule) and of the table (walls stop the faces of the robot).
 *
 * Two poses are kept, composed in the same way as in the real robot:
 *   - the TRUE pose of the robot in map: the start pose + an error the odometry cannot know;
 *   - the pose the odometry gives (odom -> base_link), integrated from the same motions.
 * map -> odom starts as the nominal start pose, so the robot "believes" it is on its nominal start
 * pose while it is really elsewhere: the recalage has to find out.
 *
 * Options:
 *   - walls:  false = no wall, the robot never touches anything
 *   - slip:   true = the odometry keeps advancing against the wall (what the Gazebo DiffDrive
 *             odometry does, because the driven wheels slip), false = the odometry stops with the
 *             chassis (dedicated odometric wheels, like the real robot)
 *
 * The motion is deliberately simple: translations are holonomic, rotations go straight to the
 * goal heading. Enough for the logic of the recalage, not a model of main_strat.
 */

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <krabi_msgs/msg/strat_movement.hpp>
#include <krabi_msgs/srv/correct_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

class FakeRobot : public rclcpp::Node
{
public:
    struct Pose2D
    {
        double x = 0., y = 0., th = 0.;
    };

    static double wrap(double a)
    {
        return std::atan2(std::sin(a), std::cos(a));
    }
    // a ∘ b: pose b, expressed in the frame of a
    static Pose2D compose(const Pose2D& a, const Pose2D& b)
    {
        return { a.x + std::cos(a.th) * b.x - std::sin(a.th) * b.y,
                 a.y + std::sin(a.th) * b.x + std::cos(a.th) * b.y,
                 wrap(a.th + b.th) };
    }
    static Pose2D inverse(const Pose2D& a)
    {
        return { -std::cos(a.th) * a.x - std::sin(a.th) * a.y,
                 std::sin(a.th) * a.x - std::cos(a.th) * a.y,
                 wrap(-a.th) };
    }

    static constexpr double BACK = 0.104;   // wheel axis -> back face
    static constexpr double FRONT = 0.1195; // wheel axis -> front face

    FakeRobot()
      : Node("fake_robot")
      , m_tf_broadcaster(this)
    {
        m_strat_movement_sub = this->create_subscription<krabi_msgs::msg::StratMovement>(
          "strat_movement",
          10,
          [this](krabi_msgs::msg::StratMovement::SharedPtr a_msg)
          {
              std::lock_guard<std::mutex> l_lock(m_mutex);
              m_order = *a_msg;
              m_has_order = true;
          });
        m_correct_pose_srv = this->create_service<krabi_msgs::srv::CorrectPose>(
          "correct_pose",
          [this](const std::shared_ptr<krabi_msgs::srv::CorrectPose::Request> a_request,
                 std::shared_ptr<krabi_msgs::srv::CorrectPose::Response> a_response)
          {
              std::lock_guard<std::mutex> l_lock(m_mutex);
              // map -> odom such that the robot is at the requested pose, the other
              // coordinates being kept (what map_odom_publisher does)
              Pose2D l_believed = compose(m_map_odom, m_odom);
              if (a_request->set_x)
              {
                  l_believed.x = a_request->x;
              }
              if (a_request->set_y)
              {
                  l_believed.y = a_request->y;
              }
              if (a_request->set_theta)
              {
                  l_believed.th = a_request->theta;
              }
              m_map_odom = compose(l_believed, inverse(m_odom));
              m_corrections.push_back(*a_request);
              a_response->success = true;
              a_response->message = "ok";
          });
        m_timer = this->create_wall_timer(std::chrono::milliseconds(20), [this]() { step(); });
    }

    /// Put the robot back: nominal pose (what it believes), and the error of the real pose
    void reset(const Pose2D& a_nominal, const Pose2D& a_error, bool a_walls = true, bool a_slip = false)
    {
        std::lock_guard<std::mutex> l_lock(m_mutex);
        m_map_odom = a_nominal;
        m_odom = Pose2D();
        m_true = { a_nominal.x + a_error.x, a_nominal.y + a_error.y, wrap(a_nominal.th + a_error.th) };
        m_walls = a_walls;
        m_slip = a_slip;
        m_corrections.clear();
        m_has_order = false;
    }

    Pose2D truePose()
    {
        std::lock_guard<std::mutex> l_lock(m_mutex);
        return m_true;
    }
    Pose2D believedPose()
    {
        std::lock_guard<std::mutex> l_lock(m_mutex);
        return compose(m_map_odom, m_odom);
    }
    std::vector<krabi_msgs::srv::CorrectPose::Request> corrections()
    {
        std::lock_guard<std::mutex> l_lock(m_mutex);
        return m_corrections;
    }

    double pushSpeed = 0.3;     // m/s, in RECALAGE_BORDURE
    double travelSpeed = 0.5;   // m/s
    double rotationSpeed = 3.0; // rad/s at most

private:
    void step()
    {
        const rclcpp::Time l_now = this->now();
        std::lock_guard<std::mutex> l_lock(m_mutex);
        const double l_dt = m_last_step.nanoseconds() == 0 ? 0.02 : (l_now - m_last_step).seconds();
        m_last_step = l_now;

        if (m_has_order)
        {
            move(std::min(l_dt, 0.1));
        }

        geometry_msgs::msg::TransformStamped l_map_odom;
        l_map_odom.header.stamp = l_now;
        l_map_odom.header.frame_id = "map";
        l_map_odom.child_frame_id = "odom";
        fill(l_map_odom, m_map_odom);
        geometry_msgs::msg::TransformStamped l_odom_base;
        l_odom_base.header.stamp = l_now;
        l_odom_base.header.frame_id = "odom";
        l_odom_base.child_frame_id = "base_link";
        fill(l_odom_base, m_odom);
        m_tf_broadcaster.sendTransform({ l_map_odom, l_odom_base });
    }

    static void fill(geometry_msgs::msg::TransformStamped& a_tf, const Pose2D& a_pose)
    {
        a_tf.transform.translation.x = a_pose.x;
        a_tf.transform.translation.y = a_pose.y;
        a_tf.transform.rotation.z = std::sin(a_pose.th / 2.);
        a_tf.transform.rotation.w = std::cos(a_pose.th / 2.);
    }

    // The order of goal_strat, obeyed according to the pose the robot believes to have
    void move(double a_dt)
    {
        using StratMovement = krabi_msgs::msg::StratMovement;
        const Pose2D l_believed = compose(m_map_odom, m_odom);
        Pose2D l_increment; // in the frame of the robot

        if (m_order.orient == StratMovement::RECALAGE_BORDURE)
        {
            const double l_sign = m_order.reverse_gear == StratMovement::REVERSE ? -1. : 1.;
            l_increment.x = l_sign * pushSpeed * a_dt;
        }
        else if (m_order.orient == StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION
                 || m_order.orient
                      == StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION_AND_FINE_TUNE)
        {
            const double l_goal_th = 2. * std::atan2(m_order.goal_pose.pose.orientation.z,
                                                     m_order.goal_pose.pose.orientation.w);
            const double l_error = wrap(l_goal_th - l_believed.th);
            const double l_rate = std::clamp(4. * l_error, -rotationSpeed, rotationSpeed);
            l_increment.th = std::clamp(l_rate * a_dt, -std::abs(l_error), std::abs(l_error));
        }
        else if (m_order.orient == StratMovement::GO_TO_GOALPOSE_POSITION
                 || m_order.orient == StratMovement::STOP_ANGULAR)
        {
            const double l_dx = m_order.goal_pose.pose.position.x - l_believed.x;
            const double l_dy = m_order.goal_pose.pose.position.y - l_believed.y;
            const double l_dist = std::hypot(l_dx, l_dy);
            if (l_dist > 0.005)
            {
                const double l_step = std::min(travelSpeed * a_dt, l_dist);
                const double l_wx = l_dx / l_dist * l_step; // in map
                const double l_wy = l_dy / l_dist * l_step;
                l_increment.x = std::cos(l_believed.th) * l_wx + std::sin(l_believed.th) * l_wy;
                l_increment.y = -std::sin(l_believed.th) * l_wx + std::cos(l_believed.th) * l_wy;
            }
        }

        if (l_increment.x == 0. && l_increment.y == 0. && l_increment.th == 0.)
        {
            return;
        }
        const Pose2D l_new_true = compose(m_true, l_increment);
        const int l_wall = m_walls ? touchedWall(l_new_true) : 0;
        if (l_wall == 0)
        {
            m_true = l_new_true;
            m_odom = compose(m_odom, l_increment);
            return;
        }
        // Against a wall: the chassis does not move. The odometric wheels roll with the chassis
        // (stopped) or, in slip mode, the odometry keeps counting.
        if (m_slip)
        {
            m_odom = compose(m_odom, l_increment);
        }
        // Pushed flat against the wall: the heading becomes perpendicular to it, and the
        // odometry sees that rotation
        const double l_perpendicular = (l_wall == 1) ? (std::cos(m_true.th) > 0 ? 0. : M_PI)
                                                      : (std::sin(m_true.th) > 0 ? M_PI / 2 : -M_PI / 2);
        const double l_flatten = wrap(l_perpendicular - m_true.th);
        m_true.th = wrap(m_true.th + l_flatten);
        m_odom.th = wrap(m_odom.th + l_flatten);
    }

    // 0: no wall touched, 1: a wall at x = +-1.5, 2: a wall at y = +-1
    int touchedWall(const Pose2D& a_pose) const
    {
        for (const double l_d : { -BACK, FRONT })
        {
            const double l_x = a_pose.x + l_d * std::cos(a_pose.th);
            const double l_y = a_pose.y + l_d * std::sin(a_pose.th);
            if (std::abs(l_x) > 1.5)
            {
                return 1;
            }
            if (std::abs(l_y) > 1.)
            {
                return 2;
            }
        }
        return 0;
    }

    std::mutex m_mutex;
    Pose2D m_map_odom;
    Pose2D m_odom;
    Pose2D m_true;
    bool m_walls = true;
    bool m_slip = false;
    krabi_msgs::msg::StratMovement m_order;
    bool m_has_order = false;
    std::vector<krabi_msgs::srv::CorrectPose::Request> m_corrections;
    rclcpp::Time m_last_step{ 0, 0, RCL_SYSTEM_TIME };

    tf2_ros::TransformBroadcaster m_tf_broadcaster;
    rclcpp::Subscription<krabi_msgs::msg::StratMovement>::SharedPtr m_strat_movement_sub;
    rclcpp::Service<krabi_msgs::srv::CorrectPose>::SharedPtr m_correct_pose_srv;
    rclcpp::TimerBase::SharedPtr m_timer;
};
