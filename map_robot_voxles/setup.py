from setuptools import find_packages, setup


setup(
    name="map_robot_voxles",
    version="0.1.0",
    packages=find_packages("src"),
    package_dir={"": "src"},
    extras_require={"cuda": ["warp-lang==0.10.1"]},
)
