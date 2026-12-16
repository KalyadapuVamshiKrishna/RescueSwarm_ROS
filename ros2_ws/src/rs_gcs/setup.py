from setuptools import setup

setup(
    name="rs_gcs",
    version="0.1.0",
    packages=["rs_gcs"],
    package_data={"rs_gcs": ["static/*.html"]},      # the web page
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rs_gcs"]),
        ("share/rs_gcs", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["gcs = rs_gcs.gcs_node:main",
                                      "operator = rs_gcs.operator_cli:main"]},
)
