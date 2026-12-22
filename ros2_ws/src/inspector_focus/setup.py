# Build script for the inspector_focus ament_python package

from setuptools import find_packages, setup

package_name = 'inspector_focus'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Onafuwa',
    maintainer_email='Donafuwa@outlook.com',
    description='Tenengrad focus quality node for the inspection camera',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'focus_node = inspector_focus.focus_node:main',
        ],
    },
)
