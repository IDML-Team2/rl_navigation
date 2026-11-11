from glob import glob

from setuptools import setup

package_name = 'imdl_rl_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # trained policies (small .npz files, made by training/export_policy.py)
        ('share/' + package_name + '/policies', glob('policies/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='IDML-Team2',
    maintainer_email='todo@todo.com',
    description='Reinforcement-learning controller for Nav2 (Create3 + RPLidar).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rl_controller = imdl_rl_nav.rl_controller:main',
        ],
    },
)
