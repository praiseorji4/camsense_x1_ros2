from glob import glob

from setuptools import setup

package_name = 'camsense_x1_ros2'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chibueze Onyenweaku',
    maintainer_email='praiseorji4@gmail.com',
    description='ROS 2 driver for the Camsense X1 2D lidar',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camsense_x1_node = camsense_x1_ros2.node:main',
        ],
    },
)
