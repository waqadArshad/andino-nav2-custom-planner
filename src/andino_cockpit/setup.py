from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'andino_cockpit'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros3',
    maintainer_email='todo@todo.todo',
    description='Browser spatial UI for Andino Nav2 + A* cockpit',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cockpit_node = andino_cockpit.cockpit_node:main',
        ],
    },
)
