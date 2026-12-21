from setuptools import setup
package_name = 'swarm_sim'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/swarm.launch.py']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'swarm_node = swarm_sim.swarm_node:main',
        'record = swarm_sim.record:main',
        'avoid_node = swarm_sim.avoid_node:main',
        'rosa_agent = swarm_sim.rosa_agent:main',
    ]},
)
