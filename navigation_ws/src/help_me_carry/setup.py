from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'help_me_carry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SERVICE-BOT-AI',
    maintainer_email='maintainer@example.invalid',
    description='Front/back guest registration and Nav2 person following.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': ['carry_follow = help_me_carry.carry_follow:main'],
    },
)
