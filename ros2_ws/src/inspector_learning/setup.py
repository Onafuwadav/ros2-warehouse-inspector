# Build script for the inspector_learning ament_python package

from setuptools import find_packages, setup

package_name = 'inspector_learning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/policy.yaml']),
        ('share/' + package_name + '/models',
         ['models/imitation.onnx', 'models/reinforcement.onnx']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Onafuwa',
    maintainer_email='Donafuwa@outlook.com',
    description='Learned local controller that drives in place of the one from Nav2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'policy_node = inspector_learning.policy_node:main',
        ],
    },
)
