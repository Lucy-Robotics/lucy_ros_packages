from setuptools import find_packages
from setuptools import setup

package_name = "lucy_calibration"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Lucy Robotics Team",
    maintainer_email="contact@lucy-robotics.com",
    description="Calibration config store, rules, session and node for the Lucy robot.",
    license="GPL-3.0",
    entry_points={
        "console_scripts": [
            "calibration_node = lucy_calibration.ros.calibration_node:main",
        ],
    },
    extras_require={
        "test": [
            "pytest",
        ],
    },
)
