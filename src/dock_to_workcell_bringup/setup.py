from glob import glob
from setuptools import setup

package_name = "dock_to_workcell_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/rviz", glob("rviz/*.rviz")),
        (f"share/{package_name}/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dock_to_workcell maintainers",
    maintainer_email="demo@example.com",
    description="Launch package for dock_to_workcell.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "arm_motion_demo = dock_to_workcell_bringup.arm_motion_demo:main",
            "mobile_task_demo = dock_to_workcell_bringup.mobile_task_demo:main",
        ],
    },
)
