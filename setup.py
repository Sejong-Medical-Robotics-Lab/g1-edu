from setuptools import find_packages, setup

setup(
    name="g1edu",
    version="1.0.0",
    description="세종대 로봇 플랫폼 교육 — G1 휴머노이드 교육용 시뮬레이터",
    packages=find_packages(include=["g1edu*"]),
    python_requires=">=3.10",
    install_requires=["mujoco>=3.1", "numpy>=1.24", "PyYAML>=6.0"],
)
