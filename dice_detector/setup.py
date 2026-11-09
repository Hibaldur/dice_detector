from glob import glob

from setuptools import find_packages, setup

package_name = "dice_detector"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hibaldur",
    maintainer_email="oavaleur@gmail.com",
    description="Six-sided die detection (face value + pose) for pick and place.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "dice_detector_node = dice_detector.detector_node:main",
            "detect_image = dice_detector.detect_image:main",
        ],
    },
)
