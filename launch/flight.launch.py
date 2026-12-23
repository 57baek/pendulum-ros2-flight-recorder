"""One flight: rod, faulty line, controller, and (with bag:=<folder>) the recorder.

ros2 launch flight_recorder flight.launch.py controller:=lqr delay_steps:=12 bag:=results/my_run
"""
from launch import LaunchDescription  # type: ignore
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,  # type: ignore
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit  # type: ignore
from launch.events import Shutdown  # type: ignore
from launch.substitutions import LaunchConfiguration  # type: ignore
from launch_ros.actions import Node  # type: ignore

ARGUMENTS = {  # name: (default, type, meaning)
    "controller": ("pd", str, "pd or lqr"),
    "start_q1": ("0.0873", float, "start angle of the outer hinge (rad), 5 degrees"),
    "start_q2": ("0.0", float, "start angle of the inner hinge (rad)"),
    "seconds": ("10.0", float, "length of the run (s)"),
    "delay_steps": ("0", int, "sensor delay in steps of 5 ms"),
    "noise": ("0.0", float, "sensor noise (rad)"),
    "drop": ("0.0", float, "chance to lose a reading (1)"),
    "seed": ("0", int, "random seed of the faults"),
    "bag": ("", str, "folder for the recording, empty for none"),
}


def start_nodes(context):
    value = {name: kind(LaunchConfiguration(name).perform(context))
             for name, (_, kind, _) in ARGUMENTS.items()}

    def node(name, **parameters):
        return Node(package="flight_recorder", executable=name, name=name, output="screen",
                    parameters=[parameters])

    sim = node("sim_node", start_q1=value["start_q1"], start_q2=value["start_q2"],
               seconds=value["seconds"], listeners=2 if value["bag"] else 1)
    actions = [
        sim,
        node("fault_node", **{k: value[k] for k in ("delay_steps", "noise", "drop", "seed")}),
        node("controller_node", controller=value["controller"]),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown())])),
    ]
    if value["bag"]:
        actions.append(ExecuteProcess(cmd=["ros2", "bag", "record", "-o", value["bag"], "--topics",
                                           "/joint_states", "/joint_states_faulty", "/torque_cmd"],
                                      output="log"))
    return actions


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default, description=meaning)
                for name, (default, _, meaning) in ARGUMENTS.items()]
    return LaunchDescription([*declared, OpaqueFunction(function=start_nodes)])
