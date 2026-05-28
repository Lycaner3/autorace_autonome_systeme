from glob import glob

from setuptools import find_packages, setup

package_name = "autorace_autonome_systeme"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/reference_images/", glob("reference_images/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jan Schmidt, Jonas Ehrich",
    maintainer_email="jan.schmidt@hochschule-stralsund.de, jonas.ehrich@hochschule-stralsund.de",
    description="TBD",
    license="TBD",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "start = autorace.main:main",
            "traffic_light = autorace.traffic_light_main:main",
        ],
    },
)
