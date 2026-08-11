from setuptools import setup

package_name = 'quadruped_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/quadruped_controller.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ReoJames15951',
    maintainer_email='reojames007.player@gmail.com',
    description='Inverse-kinematics gait and balance controller for a quadruped using IMU feedback.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'quadruped_controller = quadruped_controller.quadruped_controller_node:main',
        ],
    },
)