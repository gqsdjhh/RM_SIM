from setuptools import setup

setup(
    name="rmcs_sim",
    version="0.1.0",
    packages=["rmcs_sim"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rmcs_sim"]),
        ("share/rmcs_sim", ["package.xml"]),
        ("share/rmcs_sim/config", ["../../config/return_home_scoring.yaml"]),
        ("share/rmcs_sim/launch", ["launch/arena.launch.py"]),
    ],
    package_data={"rmcs_sim": ["*.json", "*.html", "*.png"]},
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="RMCS Sim",
    maintainer_email="maintainer@example.com",
    description="2D ROS 2 match simulator and local operator console.",
    license="Unspecified",
    entry_points={"console_scripts": ["arena = rmcs_sim.node:main"]},
)
