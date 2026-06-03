from setuptools import find_packages, setup

package_name = "bdd_mjc_pickplace_py"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Minh Nguyen",
    maintainer_email="1168534+minhnh@users.noreply.github.com",
    description="Test setup for a pick-place behaviour in Mujoco with RobBDD",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [],
    },
)
