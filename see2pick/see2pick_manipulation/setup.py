from glob import glob

from setuptools import find_packages, setup

package_name = 'see2pick_manipulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunKwon',
    maintainer_email='154078433+junkwon0825@users.noreply.github.com',
    description='see2pick stage 6: pick_controller, pick CLI, pick_evaluator',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'pick_controller = see2pick_manipulation.pick_controller:main',
            'pick_evaluator = see2pick_manipulation.pick_evaluator:main',
            'pick = see2pick_manipulation.pick_client:main',
        ],
    },
)
