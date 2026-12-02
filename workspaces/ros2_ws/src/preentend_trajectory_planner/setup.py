from setuptools import setup

setup(
    name="preentend_trajectory_planner",
    version="0.1.0",
    packages=["preentend_trajectory_planner"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/preentend_trajectory_planner"]),
        ("share/preentend_trajectory_planner", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "trajectory_planner = preentend_trajectory_planner.node:main",
        "plan_rinse = preentend_trajectory_planner.rinse_plan:main",
    ]},
)
