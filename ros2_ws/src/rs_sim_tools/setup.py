from setuptools import setup

setup(
    name="rs_sim_tools",
    version="0.1.0",
    packages=["rs_sim_tools"],
    package_data={"rs_sim_tools": ["dashboard.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rs_sim_tools"]),
        ("share/rs_sim_tools", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "kit_manager = rs_sim_tools.kit_manager:main",
        "judge = rs_sim_tools.judge:main",
        "dashboard = rs_sim_tools.dashboard:main",
    ]},
)
