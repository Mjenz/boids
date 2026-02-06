from setuptools import find_packages, setup

package_name = 'boidsim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/boidsim.rviz']),
        ('share/' + package_name + '/launch', ['launch/sim.launch.xml']),
        ('share/' + package_name + '/meshes', ['meshes/traffic_cone_100mm.STL']),
        ('share/' + package_name + '/meshes', ['meshes/Crow_Final.STL']),


    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mjenz',
    maintainer_email='michael.jenz77@gmail.com',
    description='Simulates boids.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'boidnode = boidsim.boidnode:main',
        ],
    },
)
