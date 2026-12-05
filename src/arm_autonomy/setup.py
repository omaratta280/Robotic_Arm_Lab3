from glob import glob

from setuptools import setup

package_name = 'arm_autonomy'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Mohamed Atta',
    maintainer_email='omar.atta@example.com',
    description='Lab 3: FK/IK and the /pick_and_place action server',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_and_place_server = arm_autonomy.pick_and_place_server:main',
        ],
    },
)
