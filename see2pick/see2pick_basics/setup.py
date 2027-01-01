from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'see2pick_basics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch/ 폴더의 launch 파일을 설치 경로(share/see2pick_basics/launch)로 복사
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunKwon',
    maintainer_email='154078433+junkwon0825@users.noreply.github.com',
    description='see2pick ROS 2 basics: publisher, subscriber, service',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        # '실행 이름 = 모듈:함수'. ros2 run see2pick_basics <실행 이름> 으로 실행된다.
        'console_scripts': [
            'publisher = see2pick_basics.publisher_node:main',
            'subscriber = see2pick_basics.subscriber_node:main',
            'service = see2pick_basics.service_node:main',
        ],
    },
)
