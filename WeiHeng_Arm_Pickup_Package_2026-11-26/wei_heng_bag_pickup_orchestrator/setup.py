from glob import glob
from setuptools import setup

package_name = 'wei_heng_bag_pickup_orchestrator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='task2_with_nav',
    maintainer_email='eyec@example.invalid',
    description='Bag pickup orchestration around the existing C21N arm controller',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bag_pickup_orchestrator = wei_heng_bag_pickup_orchestrator.orchestrator_node:main',
            'arm_bringup_test = wei_heng_bag_pickup_orchestrator.arm_bringup_test:main',
        ],
    },
)
