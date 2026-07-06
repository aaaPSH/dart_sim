from glob import glob
from setuptools import setup


package_name = "dart_launcher"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/urdf", glob("urdf/*.urdf")),
        (f"share/{package_name}/worlds", glob("worlds/*.world")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="Adjustable pitch dart launcher with Gazebo spawn and fire control.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "launcher_controller = dart_launcher.launcher_controller:main",
        ],
    },
)
