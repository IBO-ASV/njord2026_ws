from glob import glob

from setuptools import setup

name = "njord_pool_mr"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "README.md"]),
        ("share/" + name + "/config", glob("config/*.yaml")),
        ("share/" + name + "/launch", glob("launch/*.launch.py")),
    ],
    entry_points={
        "console_scripts": [
            "pool_mr = njord_pool_mr.node:main",
            "pool_editor = njord_pool_mr.editor:main",
            "pool_survey = njord_pool_mr.survey:main",
        ]
    },
)
