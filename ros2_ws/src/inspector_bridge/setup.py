# Build script for the inspector_bridge ament_python package

from setuptools import find_packages, setup

package_name = 'inspector_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bridge.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Onafuwa',
    maintainer_email='Donafuwa@outlook.com',
    description='Connects the robot to the backend, which stores its runs and gives it tasks',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = inspector_bridge.bridge_node:main',
        ],
    },
)
