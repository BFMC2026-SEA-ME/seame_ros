from glob import glob

from setuptools import setup

package_name = "perception3"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("lib/" + package_name, glob("scripts/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="seame",
    maintainer_email="todo@todo.com",
    description="TRT-based lane perception without IPM",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bisenet_trt_lane_node = perception3.bisenet_trt_lane_node:main",
        ],
    },
)
