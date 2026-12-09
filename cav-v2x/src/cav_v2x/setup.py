from glob import glob

from setuptools import setup

package_name = "cav_v2x"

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
    maintainer="Alireza Davoodi",
    maintainer_email="aibackend@nuway.co",
    description="V2X layer for the AWSIM connected-vehicle testbed.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "obu_emulator = cav_v2x.obu_emulator:main",
            "channel_emulator = cav_v2x.channel_emulator:main",
            "attack_injector = cav_v2x.attack_injector:main",
            "ego_app = cav_v2x.ego_app:main",
        ],
    },
)
