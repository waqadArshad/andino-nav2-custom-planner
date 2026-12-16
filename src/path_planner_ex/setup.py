from setuptools import find_packages, setup

package_name = 'path_planner_ex'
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
    maintainer='ros3',
    maintainer_email='todo@todo.todo',
    description='A*, Dijkstra and incremental path repair planner service for Nav2 on Andino',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['path_planner_ex_node = path_planner_ex.path_planner_ex_node:main']
    },
)
