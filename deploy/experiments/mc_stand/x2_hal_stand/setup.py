"""安装 X2 浮动基座控制节点。"""

from setuptools import setup

package_name = "x2_hal_stand"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["stand = x2_hal_stand.stand_node:main"]},
)
