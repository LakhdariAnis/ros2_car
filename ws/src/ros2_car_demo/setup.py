from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_car_demo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lakhdarianis',
    maintainer_email='lakhdarianis8@gmail.com',
    description='Two small nodes that talk to each other over a topic.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'talker = ros2_car_demo.talker:main',
            'listener = ros2_car_demo.listener:main',
        ],
    },
)
