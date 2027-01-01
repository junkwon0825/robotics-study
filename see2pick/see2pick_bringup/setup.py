from glob import glob

from setuptools import find_packages, setup

package_name = 'see2pick_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunKwon',
    maintainer_email='154078433+junkwon0825@users.noreply.github.com',
    description='see2pick: world (cubes + overhead camera), OM-X spawn, bridges, TF, ground truth',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'cube_truth = see2pick_bringup.cube_truth:main',
        ],
    },
)
