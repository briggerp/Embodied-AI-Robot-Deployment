from setuptools import setup

setup(
    name="arm_tasks",
    version="0.1.0",
    packages=["arm_tasks"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/arm_tasks"]),
        ("share/arm_tasks", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
)
