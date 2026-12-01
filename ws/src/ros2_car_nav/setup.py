from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_car_nav'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lakhdarianis',
    maintainer_email='lakhdarianis8@gmail.com',
    description='Marker map and navigation helpers for the simulated car.',
    license='MIT',
    entry_points={
        'console_scripts': ['aruco_relocalize = ros2_car_nav.aruco_relocalize:main'],
    },
)
