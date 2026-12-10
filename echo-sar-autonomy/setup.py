"""ECHO-SAR Autonomy — ROS 2 Python package setup."""
from setuptools import find_packages, setup

package_name = "echo_sar_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(where="src", exclude=["tests*"]),
    package_dir={"": "src"},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", ["configs/hardware_slave.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    author="ECHO-SAR Team",
    author_email="echo-sar@example.com",
    description="ECHO-SAR Autonomy: Mission management, planning, and safety.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "autonomy_node = echo_sar_autonomy.ros.nodes.autonomy_node:main",
        ],
    },
)
