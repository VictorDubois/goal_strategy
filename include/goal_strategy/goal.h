#pragma once

#define YEAR_2027

#include <atomic>
#include <math.h>
#include <memory>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <thread>

#include <rclcpp/node.hpp>

#include "builtin_interfaces/msg/duration.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/byte.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/int32.hpp>

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <diagnostic_updater/diagnostic_updater.hpp>

#ifdef YEAR_2025
#include "coupe2025.h"
#include "goal_strategy/grabi.h"
#elif defined(YEAR_2026)
#include "coupe2026.h"
#include "goal_strategy/billig.h"
#elif defined(YEAR_2027)
#include "coupe2027.h"
#endif
#include "goal_strategy/actuators2025.h"

#include "krabi_msgs/msg/ax12_info.hpp"
#include "krabi_msgs/msg/caisses_sides.hpp"
#include "krabi_msgs/msg/servos_cmd.hpp"
#include "krabi_msgs/msg/strat_movement.hpp"
#include "krabi_msgs/srv/correct_pose.hpp"
#include "krabi_msgs/srv/grab_flip_drop.hpp"
#include <std_srvs/srv/trigger.hpp>

#include "goal_strategy/goal_logic.h"
#include "goal_strategy/publisherCreator.h"
#include "goal_strategy/subscriptionCreator.h"
#include "goal_strategy/ventouseurCote.h"
#include "krabilib/pose.h"

// The distance to a goal (in m)
#define REACH_DIST 0.02                            // m
#define REACH_ANG AngleTools::deg2rad(AngleDeg(2)) // °

enum VacuumState
{
    OPEN_AIR,
    WEAK_VACUUM,
    STRONG_VACUUM
};

class GoalStrat : public rclcpp::Node
{
public:
    GoalStrat();
    ~GoalStrat();
    void loop();
    enum class State
    {
        INIT,
        WAIT_TIRETTE_IN,
        WAIT_TIRETTE,
        RUN,
        EXIT,
        ALL_DONE
    };
    bool isArrivedAtGoal();
    void stop();
    void initTF();

    // Read-only accessor for tests (e.g. checking the tirette -> RUN transition).
    State getState() const
    {
        return m_state;
    }
    void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat);

    // Recalage bordure, read-only accessors for tests
    bool isRecalageRunning() const
    {
        return m_recalage_requested || m_recalage_busy;
    }
    bool hasRecalageFailed() const
    {
        return m_recalage_failed;
    }
    std::string getRecalageError()
    {
        std::lock_guard<std::mutex> l_lock(m_recalage_mutex);
        return m_recalage_error;
    }

private:
    void init();
    void stateRun();
    void stateExit();

    int chooseAngle();
    void chooseGear();
    void chooseEffector(bool enable = true);
    void abortAction();
    void alignWithAngle(Angle a_angle);
    void alignWithAngle(Angle a_angle, Position a_position);
    bool alignWithAngleWithTimeout(Angle angle);
    void goToNextMission();

    /** @brief The graph_file parameter if set, else the installed strategies/<a_default_name> */
    std::string graphFile(const std::string& a_default_name);
    void setMaxSpeedAtArrival();
    void clamp_mode();
    bool recule(rclcpp::Duration a_time);
    bool recule(rclcpp::Duration a_time, Distance a_distance);
    bool avance(rclcpp::Duration a_time);
    bool avance(rclcpp::Duration a_time, Distance a_distance);

    bool reculeOuAvance(rclcpp::Duration a_time, Distance a_distance, bool sensRecule = true);
    bool reculeDroit(rclcpp::Duration a_time, Distance a_distance);
    bool avanceDroit(rclcpp::Duration a_time, Distance a_distance);
    bool reculeOuAvanceDroit(rclcpp::Duration a_time, Distance a_distance, bool sensRecule = true);
    bool goToDroit(Position& a_position,
                   rclcpp::Duration a_time,
                   Distance a_distance,
                   bool sensRecule,
                   bool a_position_precise);

    void stopAngular();
    void startAngular();
    void stopActuators();
    void stopLinear();
    void startLinear();
    void recalage_bordure();

    // ---- Recalage sur bordures, before the match (src/goal/recalage.cpp) ----
    void initRecalage();
    void startRecalageCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    bool handleRecalageRequest();
    bool recalageSequence();
    bool recalageSurBordure(goal_logic::Wall a_wall, double a_clearance, bool a_reverse = true);
    bool pushUntilContact(bool a_reverse, double a_distance_to_wall);
    bool alignInPlace(Angle a_angle);
    bool goToPosition(Position a_target, int a_gear, double a_timeout);
    bool correctPose(double a_coordinate, bool a_x_axis, Angle a_heading);
    void holdPosition();
    bool sleepUnlessMatch(double a_seconds);
    bool recalageFail(const std::string& a_reason);

    void checkStopMatch();
    bool checkFunnyAction();

    void updateCurrentPose();
    void updateRemainingTime(builtin_interfaces::msg::Duration::SharedPtr remainingTime);
    void updateTirette(std_msgs::msg::Bool::SharedPtr tirette);
    void updateVacuum(std_msgs::msg::Float32::SharedPtr vacuum_msg);
    void updateCaissesSides(krabi_msgs::msg::CaissesSides::SharedPtr a_caisses_sides_msg);
#ifdef YEAR_2026
    void grabFlipDropCallback(const std::shared_ptr<krabi_msgs::srv::GrabFlipDrop::Request> request,
                              std::shared_ptr<krabi_msgs::srv::GrabFlipDrop::Response> response);
#endif
    void updateAX12Info(krabi_msgs::msg::AX12Info::SharedPtr ax12_msg, uint8_t);
    void updateAX12Info1(krabi_msgs::msg::AX12Info::SharedPtr ax12_msg)
    {
        updateAX12Info(ax12_msg, 1);
    };
    void updateAX12Info2(krabi_msgs::msg::AX12Info::SharedPtr ax12_msg)
    {
        updateAX12Info(ax12_msg, 2);
    };
    void updateAX12Info3(krabi_msgs::msg::AX12Info::SharedPtr ax12_msg)
    {
        updateAX12Info(ax12_msg, 3);
    };
    void updateAX12Info4(krabi_msgs::msg::AX12Info::SharedPtr ax12_msg)
    {
        updateAX12Info(ax12_msg, 4);
    };
    void updateDigitalReads(std_msgs::msg::Byte::SharedPtr digitalReads);
    void updateOtherRobots(geometry_msgs::msg::PoseArray::SharedPtr);
    void updateStepperElevator(krabi_msgs::msg::InfosStepper::SharedPtr stepper_info_msg)
    {
        m_actuators.updateStepperElevator(stepper_info_msg);
    };

    bool isAlignedWithAngle(Angle angle);

    void publishScore();
    void printCurrentAction();
    void publishDebugInfos();
    void publishGoal();
    void publishAll();
    void publishIsBlue();

    void pushBanner();

    void setDistancesFromRobotsToEtapes();

    void publishStratMovement();

    bool isParked();

    bool isArrivedAtIntermediate();
    bool isArrivedAt(Etape* a_etape);
    bool isCurrentEtapeTheGoal();

    std::atomic<State> m_state{ State::RUN }; // also read by the services
    Distance m_dist_to_goal;
    bool m_state_msg_displayed;
#ifdef YEAR_2025
    std::unique_ptr<Coupe2025> m_strat_graph;
    StartingPosition2025 m_starting_position_2025;
#elif defined(YEAR_2026)
    std::unique_ptr<Coupe2026> m_strat_graph;
#elif defined(YEAR_2027)
    std::unique_ptr<Coupe2027> m_strat_graph;
#endif

    long m_timeout_moving, m_timeout_orient;
    bool m_is_first_action;

    rclcpp::TimerBase::SharedPtr m_timer;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr m_is_blue_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_goal_pose_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_debug_ma_etapes_pub;
    rclcpp::Publisher<krabi_msgs::msg::StratMovement>::SharedPtr m_strat_movement_pub;
    rclcpp::Subscription<builtin_interfaces::msg::Duration>::SharedPtr m_remaining_time_match_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr m_tirette_sub;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr m_vacuum_sub;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr m_other_robots_sub;
    rclcpp::Subscription<krabi_msgs::msg::InfosStepper>::SharedPtr m_elevator_sub;
    rclcpp::Subscription<krabi_msgs::msg::AX12Info>::SharedPtr m_ax12_1_info_sub;
    rclcpp::Subscription<krabi_msgs::msg::AX12Info>::SharedPtr m_ax12_2_info_sub;
    rclcpp::Subscription<krabi_msgs::msg::AX12Info>::SharedPtr m_ax12_3_info_sub;
    rclcpp::Subscription<krabi_msgs::msg::AX12Info>::SharedPtr m_ax12_4_info_sub;
    rclcpp::Subscription<std_msgs::msg::Byte>::SharedPtr m_digital_reads_sub;
    rclcpp::Subscription<krabi_msgs::msg::CaissesSides>::SharedPtr m_caisses_sides_sub;

#ifdef YEAR_2026
    rclcpp::Service<krabi_msgs::srv::GrabFlipDrop>::SharedPtr m_grab_flip_drop_srv;
#endif

    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener_{ nullptr };
    std::unique_ptr<tf2_ros::Buffer> m_tf_buffer_;
    Pose m_current_pose;
    Pose m_goal_pose;

    // ROS Params
    bool m_is_blue; // true if blue
    float goal_MAX_ALLOWED_ANGULAR_SPEED;

    rclcpp::Duration m_remainig_time = rclcpp::Duration(1000, 0);
    Etape::EtapeType m_previous_etape_type;
    bool m_action_aborted;
    float m_score_match;
    float m_score_match_at_end;
    rclcpp::Time m_moving_timeout_deadline;
    bool m_funny_action_counted;
    krabi_msgs::msg::StratMovement m_strat_mvnt;
    // The robot boots without the tirette: the match only starts once the tirette was seen
    // inserted, then removed (krabi_gpio filters the contact bounces). Written by updateTirette().
    std::atomic<bool> m_tirette{ true }; // true = removed
    std::atomic<bool> m_tirette_inserted{ false };
    bool matchStarted() const
    {
        return m_tirette_inserted && m_tirette;
    }
    float m_vacuum_level;
    int m_vacuum_state;
    bool m_all_done_do_funny = false;

    Actuators2025 m_actuators; // also works for 2026

#ifdef YEAR_2025
    std::shared_ptr<Grabi> m_grabi;
#elif defined(YEAR_2026)
    std::shared_ptr<Billig> m_billig;
#elif defined(YEAR_2027)
    std::shared_ptr<VentouseurCote> m_ventouseur_cote;
#endif
    // 2027: the actuators of the main robot are not defined yet (TODO)
    bool m_goal_init_done;
    bool m_at_least_one_carre_fouille_done;
    std::vector<Position> m_potential_other_robots;

    int m_year;

    std::shared_ptr<Servomotor> m_servo_banner;

    std::thread m_running;
    std::atomic<bool> m_stop_publishing{ false }; // stops publishAll() at shutdown

    int override_gear;
    Etape* m_area_funny = nullptr;

    bool m_leftmost_caisse_is_our_side_up = true;
    bool m_leftcenter_caisse_is_our_side_up = true;
    bool m_rightcenter_caisse_is_our_side_up = false;
    bool m_rightmost_caisse_is_our_side_up = false;
    bool m_funny_action_Y_hysteresis = false;
    bool m_funny_action_X_hysteresis = false;

    // Read by produce_diagnostics(), which runs in another thread than loop()
    std::atomic<bool> m_transform_found{ false };
    std::atomic<bool> m_thermometer_orient_timeout{ false };
    std::atomic<bool> m_thermometer_move_timeout{ false };
    std::atomic<bool> m_garde_manger_orient_timeout{ false };
    std::atomic<bool> m_caisse_orient_timeout{ false };

    // Initialisation of the actuators (State::INIT), in its own thread: INIT does not block loop()
    std::thread m_init_thread;
    std::atomic<bool> m_init_done{ false };
    bool m_init_started = false;
    rclcpp::CallbackGroup::SharedPtr
      m_loop_cb_group; // loop() and the services that share its actuators

    // ---- Recalage sur bordures, before the match ----
    double m_start_x = 0., m_start_y = 0.,
           m_start_theta = 0.;    // where the recalage brings the robot back
    bool m_use_lidar_loc = false; // AMCL owns map -> odom
    std::atomic<bool> m_recalage_requested{ false };
    std::atomic<bool> m_recalage_busy{ false };
    std::atomic<bool> m_recalage_failed{ false }; // the last recalage failed (diagnostics)
    std::mutex m_recalage_mutex;
    std::string m_recalage_error; // first error of the current recalage, and last failure cause
    rclcpp::CallbackGroup::SharedPtr m_recalage_cb_group;
    rclcpp::Client<krabi_msgs::srv::CorrectPose>::SharedPtr m_correct_pose_client;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_start_recalage_srv;
};
