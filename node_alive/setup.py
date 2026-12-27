from pathlib import Path

from setuptools import setup

package_name = "node_alive"

package_share = Path("share", package_name)

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        (
            Path("share", "ament_index", "resource_index", "packages").as_posix(),
            [Path("resource", package_name).as_posix()],
        ),
        (package_share.as_posix(), ["package.xml"]),
        ((package_share / "launch").as_posix(), ["launch/server.launch.py"]),
        ((package_share / "parameters").as_posix(), ["parameters/neglect_nodes.yaml"]),
    ],
    python_requires=">=3.8",
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Rein Appeldoorn",
    maintainer_email="reinzor@gmail.com",
    description="Node_alive is a watchdog for the nodes that are still alive.",
    license="BSD",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["node_alive_server = node_alive.server:main"]},
)
