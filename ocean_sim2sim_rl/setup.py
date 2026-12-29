from glob import glob

from setuptools import setup

package_name = 'ocean_sim2sim_rl'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.isaac_rl'],
    package_data={package_name + '.isaac_rl': ['*.pt', 'SOURCES.txt']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='taeung',
    maintainer_email='taeung1203ai@gmail.com',
    description='drone_grasp_rl v2 RL grasp policies on the Gazebo ocean scene.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rl_policy_node = ocean_sim2sim_rl.rl_policy_node:main',
            'rl_eval = ocean_sim2sim_rl.rl_eval:main',
        ],
    },
)
