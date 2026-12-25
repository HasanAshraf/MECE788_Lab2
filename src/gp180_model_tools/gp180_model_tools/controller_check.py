"""Lab 2, Part F - a first look at ros2_control from Python.

The <ros2_control> tag in the URDF names the HARDWARE (here a mock that simply
copies command -> state) and the interfaces of each joint. The controller_manager
loads it and runs the CONTROLLERS listed in ros2_controllers.yaml:
joint_state_broadcaster reads the state interfaces and publishes /joint_states;
manipulator_controller (a JointTrajectoryController) writes position commands.
MoveIt never moves the robot itself: it sends each planned trajectory to
manipulator_controller (Lab 4).

This node asks the controller_manager what is loaded, which interfaces each
controller claims, and what hardware is present:

    ros2 launch gp180_bringup sim.launch.py      # or moveit.launch.py
    ros2 run gp180_model_tools controller_check

Compare with the CLI:  ros2 control list_controllers
                       ros2 control list_hardware_interfaces
"""

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces


def call(node, srv_type, name):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f'{name} not available: is the controller_manager running?')
    future = client.call_async(srv_type.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('controller_check')
    log = node.get_logger()
    try:
        ctrls = call(node, ListControllers, '/controller_manager/list_controllers')
        log.info('Controllers:')
        for c in ctrls.controller:
            log.info(f'  {c.name:28s} {c.state:9s} {c.type}')
            for itf in c.claimed_interfaces:
                log.info(f'      claims {itf}')

        hw = call(node, ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces')
        log.info('Command interfaces (claimed = a controller is writing to it):')
        for i in hw.command_interfaces:
            log.info(f'  {i.name:28s} claimed={i.is_claimed}')
        log.info('State interfaces:')
        for i in hw.state_interfaces:
            log.info(f'  {i.name}')
    except RuntimeError as e:
        log.error(str(e))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
