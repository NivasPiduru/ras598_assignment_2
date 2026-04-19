import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'ras598_assignment_2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Install launch file
        (os.path.join('share', package_name, 'launch'),
            ['planner_launch.py']),

        (os.path.join('lib', 'python3.12', 'site-packages', package_name),
            [os.path.join(package_name, 'cave_filled.png')]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eva',
    maintainer_email='nivaspiduru@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'planner = ras598_assignment_2.planner:main',
        ],
    },
)
