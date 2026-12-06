from setuptools import setup

setup(
    name="rs_drone",
    version="0.1.0",
    packages=["rs_drone"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rs_drone"]),
        ("share/rs_drone", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["takeoff_land = rs_drone.takeoff_land:main",
                                      "mission = rs_drone.mission:main"]},
)
