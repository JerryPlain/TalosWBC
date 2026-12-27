from glob import glob

from setuptools import setup

NAME = "taloswbc_ros"

setup(
    name=NAME,
    version="0.2.0",
    packages=[NAME],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{NAME}"]),
        (f"share/{NAME}", ["package.xml"]),
        (f"share/{NAME}/launch", glob("launch/*.launch.py")),
        (f"share/{NAME}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Shijie Zhou",
    maintainer_email="179578937+JerryPlain@users.noreply.github.com",
    description="TalosWBC as ROS 2 nodes: simulator, whole-body controller, and controls in RViz.",
    license="MIT",
    entry_points={
        "console_scripts": [f"{node} = {NAME}.{node}:main" for node in ("simulator", "controller", "cockpit", "tour")]
    },
)
