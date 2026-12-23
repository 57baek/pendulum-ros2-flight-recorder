from setuptools import setup

package = "flight_recorder"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/launch", ["launch/flight.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="57baek",
    maintainer_email="57baek@gmail.com",
    description="ROS 2 flight recorder for a balancing rod",
    license="MIT",
    entry_points={"console_scripts": [
        f"{name} = {package}.{name}:main" for name in ("sim_node", "fault_node", "controller_node")]},
)
