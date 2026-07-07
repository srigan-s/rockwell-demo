from setuptools import setup

package_name = "perception_pipeline"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dock_to_workcell maintainers",
    maintainer_email="demo@example.com",
    description="Station marker perception scaffold.",
    license="MIT",
)

