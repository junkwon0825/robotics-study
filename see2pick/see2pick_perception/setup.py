from glob import glob

from setuptools import find_packages, setup

package_name = 'see2pick_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunKwon',
    maintainer_email='154078433+junkwon0825@users.noreply.github.com',
    description='see2pick: cube detection (color / YOLO), localization, evaluation tools',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'color_detector = see2pick_perception.color_detector:main',
            'yolo_detector = see2pick_perception.yolo_detector:main',
            'localizer = see2pick_perception.localizer:main',
            'sampler = see2pick_perception.sampler:main',
            'lens_sim = see2pick_perception.lens_sim:main',
            'pointcloud_localizer = see2pick_perception.pointcloud_localizer:main',
        ],
    },
)
