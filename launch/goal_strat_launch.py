from launch import LaunchDescription
from launch_ros.actions import Node
import launch_ros.actions
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition

def generate_launch_description():
    isBlue_value = LaunchConfiguration('isBlue')
    xRobotPos_value = LaunchConfiguration('xRobotPos')
    yRobotPos_value = LaunchConfiguration('yRobotPos')
    zRobotOrientation_value = LaunchConfiguration('zRobotOrientation')
    use_sim_time_value = LaunchConfiguration('use_sim_time')
    use_lidar_loc_value = LaunchConfiguration('use_lidar_loc')
    graph_file_value = LaunchConfiguration('graph_file')

    isBlue_launch_arg = DeclareLaunchArgument(
        'isBlue',
        default_value='False'
    )
    xRobotPos_launch_arg = DeclareLaunchArgument(
        'xRobotPos',
        default_value='1.25'
    )
    yRobotPos_launch_arg = DeclareLaunchArgument(
        'yRobotPos',
        default_value='0.5'
    )
    zRobotOrientation_launch_arg = DeclareLaunchArgument(
        'zRobotOrientation',
        default_value='0.0'
    )
    use_sim_time_launch_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True'
    )
    use_lidar_loc_launch_arg = DeclareLaunchArgument(
        'use_lidar_loc',
        default_value='False'
    )
    # Strategy graph (YAML), e.g. graph_file:=$PWD/strategies/coupe2027.yaml to try a modified
    # graph without rebuilding. Empty = the file installed with the package.
    graph_file_launch_arg = DeclareLaunchArgument(
        'graph_file',
        default_value=''
    )
    return LaunchDescription([
        use_lidar_loc_launch_arg,
        isBlue_launch_arg, xRobotPos_launch_arg, yRobotPos_launch_arg, zRobotOrientation_launch_arg,
        use_sim_time_launch_arg, graph_file_launch_arg,
        launch_ros.actions.SetParameter(name='graph_file', value=graph_file_value,
            condition=IfCondition(PythonExpression(["'", graph_file_value, "' != ''"]))),
        launch_ros.actions.SetParameter(name='isBlue', value=isBlue_value),
        launch_ros.actions.SetParameter(name='xRobotPos', value=xRobotPos_value),
        launch_ros.actions.SetParameter(name='yRobotPos', value=yRobotPos_value),
        launch_ros.actions.SetParameter(name='zRobotOrientation', value=zRobotOrientation_value),
        launch_ros.actions.SetParameter(name='maxAngularSpeed', value="1"),
        Node(
            package='goal_strategy',
            namespace='krabi_ns',
            executable='goal_strategy_node',
            name='goal_strat',
            parameters=[{"use_sim_time": use_sim_time_value},
                        # Start pose, where the recalage bordure brings the robot back
                        # (ParameterValue(float): "0" would be read as an int)
                        {"start_pose.x": ParameterValue(xRobotPos_value, value_type=float)},
                        {"start_pose.y": ParameterValue(yRobotPos_value, value_type=float)},
                        {"start_pose.theta": ParameterValue(zRobotOrientation_value, value_type=float)},
                        # With the lidar localisation, AMCL publishes map->odom: no recalage bordure
                        {"recalage.use_lidar_loc": ParameterValue(use_lidar_loc_value, value_type=bool)},
                        # Simulation only: the odometry of the driven wheels keeps counting against the
                        # wall (they slip), so the push also ends after the distance to the wall + 5 cm
                        {"recalage.slip_margin": ParameterValue(PythonExpression(
                            ["0.05 if '", use_sim_time_value, "'.lower() == 'true' else 0.0"]),
                            value_type=float)}],
            respawn=True,
            respawn_delay=5.0
            #,remappings=[
            #    ('/input/pose', '/turtlesim1/turtle1/pose'),
            #    ('/output/cmd_vel', '/turtlesim2/turtle1/cmd_vel'),
            #]
        )
    ])