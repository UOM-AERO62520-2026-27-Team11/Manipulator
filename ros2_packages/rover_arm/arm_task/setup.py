from glob import glob

from setuptools import setup

package_name = "arm_task"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="team11",
    maintainer_email="todo@example.com",
    description="Rover arm: hardware driver + pick/place action server",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_driver = arm_task.arm_driver:main",
            "arm_task_server = arm_task.task_server:main",
            "example_client = arm_task.example_client:main",
        ],
    },
)
