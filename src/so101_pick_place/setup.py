from setuptools import setup

package_name = "so101_pick_place"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/pick_place.yaml"]),
        ("share/" + package_name + "/launch", ["launch/pick_and_place.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Vahid Behtaji",
    maintainer_email="vahidbehtaji2013@gmail.com",
    author="Vahid Behtaji",
    author_email="vahidbehtaji2013@gmail.com",
    description="TF-based pick-and-place for SO101",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "pick_and_place = so101_pick_place.pick_and_place:main",
        ],
    },
)
