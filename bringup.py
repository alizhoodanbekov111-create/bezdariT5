import os
import sys
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

ROOT='/opt/go1'

def main():
    cfg=ROOT+'/config/nav2.yaml'
    processes=[]
    for script in ('odometry_node.py','aruco_detector.py','safety.py','mission.py'):
        processes.append(ExecuteProcess(cmd=[sys.executable, ROOT+'/app/'+script,
            '--ros-args','-p','use_sim_time:=true'],output='screen'))
    processes += [
        Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=[ROOT+'/config/slam.yaml'],output='screen'),
        Node(package='nav2_controller',executable='controller_server',name='controller_server',parameters=[cfg],remappings=[('cmd_vel','/cmd_vel_nav')],output='screen'),
        Node(package='nav2_planner',executable='planner_server',name='planner_server',parameters=[cfg],output='screen'),
        Node(package='nav2_bt_navigator',executable='bt_navigator',name='bt_navigator',parameters=[cfg],remappings=[('/navigate_to_pose/_action/send_goal', '/navigate_to_pose_internal/_action/send_goal'), ('/navigate_to_pose/_action/get_result', '/navigate_to_pose_internal/_action/get_result'), ('/navigate_to_pose/_action/cancel_goal', '/navigate_to_pose_internal/_action/cancel_goal'), ('/navigate_to_pose/_action/feedback', '/navigate_to_pose_internal/_action/feedback'), ('/navigate_to_pose/_action/status', '/navigate_to_pose_internal/_action/status'),('/goal_pose','/unused_nav2_goal_pose')],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_navigation',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['controller_server','planner_server','bt_navigator'],'bond_timeout':10.0}],output='screen')]
    ld=LaunchDescription(processes+[RegisterEventHandler(OnProcessExit(target_action=p,on_exit=[EmitEvent(event=Shutdown(reason='Essential process exited'))])) for p in processes])
    ls=LaunchService(); ls.include_launch_description(ld); return ls.run()

if __name__=='__main__': sys.exit(main())
