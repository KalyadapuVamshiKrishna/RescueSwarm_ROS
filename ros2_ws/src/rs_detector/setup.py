from setuptools import setup

setup(
    name="rs_detector",
    version="0.1.0",
    packages=["rs_detector"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rs_detector"]),
        ("share/rs_detector", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["detector = rs_detector.detector_node:main"]},
)
