from glob import glob

from setuptools import find_packages, setup

package_name = "dice_pick_place"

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
    description="Dice pick-and-place loop (even/odd sorting) for the reBot Arm B601-DM.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pick_place_node = dice_pick_place.pick_place_node:main",
            "print_position = dice_pick_place.print_position:main",
        ],
    },
)
