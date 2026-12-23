"""Start one recorded flight through ROS 2 and wait until it is finished."""
import os
import shutil
import subprocess
from pathlib import Path


def record_flight(bag: Path, **settings) -> Path:
    """Settings are the launch arguments: controller, delay_steps, noise, drop, ..."""
    shutil.rmtree(bag, ignore_errors=True)
    bag.parent.mkdir(parents=True, exist_ok=True)
    command = ["ros2", "launch", "flight_recorder", "flight.launch.py", f"bag:={bag}"]
    command += [f"{name}:={value}" for name, value in settings.items()]
    env = {**os.environ, "ROS_LOG_DIR": str(bag.parent / "ros_log")}
    done = subprocess.run(command, env=env, capture_output=True, text=True, timeout=180,
                          stdin=subprocess.DEVNULL)
    if done.returncode or not (bag / "metadata.yaml").exists():
        raise RuntimeError(f"flight {bag.name} failed:\n{done.stdout}\n{done.stderr}")
    return bag
