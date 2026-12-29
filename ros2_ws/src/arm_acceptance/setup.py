from setuptools import setup

setup(
    name="arm_acceptance",
    version="0.1.0",
    packages=["arm_acceptance"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/arm_acceptance"]),
        ("share/arm_acceptance", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "check = arm_acceptance.check:main",
            "motion = arm_acceptance.motion:main",
        ]
    },
)
