from setuptools import find_packages, setup

package_name = 'see2pick_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunKwon',
    maintainer_email='154078433+junkwon0825@users.noreply.github.com',
    description='see2pick: direct arm/gripper control via ros2_control actions',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        # '실행 이름 = 모듈:함수' -> ros2 run see2pick_control <실행 이름>
        'console_scripts': [
            'move_joints = see2pick_control.move_joints:main',
            'moveit_goal = see2pick_control.moveit_goal:main',
            'park_arm = see2pick_control.park_arm:main',
        ],
    },
)
