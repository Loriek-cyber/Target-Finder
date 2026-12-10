from glob import glob
import os
from setuptools import setup

package_name = "smart_guard_pkg"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="loriek",
    maintainer_email="loriek@thesis.local",
    description="PC-side Smart Guard FSM controller, RViz2 visualizer, and R24BBD1 radar simulator.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "smart_guard_node = smart_guard_pkg.smart_guard_node:main",
            "radar_simulator_node = smart_guard_pkg.radar_simulator_node:main",
        ],
    },
)
