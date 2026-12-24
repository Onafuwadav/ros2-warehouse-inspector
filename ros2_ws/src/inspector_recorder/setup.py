# Build script for the inspector_recorder ament_python package

from setuptools import find_packages, setup

package_name = 'inspector_recorder'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/recorder.launch.py']),
        ('share/' + package_name + '/config', ['config/storage.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Onafuwa',
    maintainer_email='Donafuwa@outlook.com',
    description='Records each run of the robot to a file, for finding out later what went wrong',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'recorder_node = inspector_recorder.recorder_node:main',
        ],
    },
)
