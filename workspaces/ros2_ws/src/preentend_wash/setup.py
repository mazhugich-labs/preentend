from setuptools import setup

setup(
    name="preentend_wash",
    version="0.1.0",
    packages=["preentend_wash"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/preentend_wash"]),
        ("share/preentend_wash", ["package.xml"]),
        ("share/preentend_wash/config", ["config/simulation.yaml", "config/rinse_nozzles.yaml"]),
        ("share/preentend_wash/launch", [
            "launch/rinse.launch.py", "launch/rinse_moveit.launch.py", "launch/rinse_gazebo.launch.py", "launch/wash_scan.launch.py",
        ]),
        ("share/preentend_wash/rviz", ["rviz/rinse.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "prepare_scan = preentend_wash.node:main",
        "rinse_session = preentend_wash.rinse_session:main",
    ]},
)
