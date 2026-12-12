from setuptools import setup

package_name = "njord_simulation"

setup(
    name=package_name,
    version="0.1.0",
    packages=["njord_simulation"],
    package_dir={"": "."},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", ["config/bringup_mode.yaml", "config/task2_pcl_sim_segmentation.yaml", "config/task2_pcl_sim_preprocessing.yaml", "config/task2_pcl_sim_tracker.yaml", "config/task2_pcl_sim_perception.yaml"]),
        ("share/" + package_name + "/config/vrx_scenarios", [
            "config/vrx_scenarios/njord_training.yaml",
            "config/vrx_scenarios/task1.yaml",
            "config/vrx_scenarios/task2.yaml",
            "config/vrx_scenarios/task2_pcl_test.yaml",
            "config/vrx_scenarios/task3.yaml",
        ]),
        ("share/" + package_name + "/launch", [
            "launch/simulation.launch.py",
            "launch/navigation.launch.py",
            "launch/vrx_sensors.launch.py",
            "launch/ground.launch.py",
            "launch/vrx_task.launch.py",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="osw",
    maintainer_email="oswystk15662@keio.jp",
    description="Sim-only entry point for the existing Njord task stacks.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "vrx_sensor_adapter = njord_simulation.vrx_sensor_adapter:main",
        "straight_line_vessel = njord_simulation.straight_line_vessel:main",
        "vrx_control_adapter = njord_simulation.vrx_control_adapter:main",
        "vrx_scene_pointcloud = njord_simulation.vrx_scene_pointcloud:main",
        "task2_vessel_recognition = njord_simulation.task2_vessel_recognition:main",
    ]},
)
