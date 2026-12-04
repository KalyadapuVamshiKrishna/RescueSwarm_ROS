from glob import glob
from setuptools import setup

setup(
    name="rs_bringup",
    version="0.1.0",
    packages=["rs_bringup"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rs_bringup"]),
        ("share/rs_bringup", ["package.xml"]),
        ("share/rs_bringup/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
)
