from setuptools import find_packages, setup

package_name = 'usv_mappo_swarm'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name + '/launch', ['launch/swarm_launch.py']),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shahid',
    maintainer_email='shahid@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'swarm_dashboard_bridge = usv_mappo_swarm.swarm_dashboard_bridge:main',
            'debris_executor_node = usv_mappo_swarm.debris_executor_node:main',
            'swarm_master_node = usv_mappo_swarm.swarm_master_node:main',
            'debris_agent_node = usv_mappo_swarm.debris_agent_node:main',
            'debris_vision_node = usv_mappo_swarm.debris_vision_node:main',
        'network_filter = usv_mappo_swarm.network_filter_node:main',
        'pickup_node = usv_mappo_swarm.pickup_node:main',
            'mappo_node = usv_mappo_swarm.mappo_node:main',
    ],
    },
)
