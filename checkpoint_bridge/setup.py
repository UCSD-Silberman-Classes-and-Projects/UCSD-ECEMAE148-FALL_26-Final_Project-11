from setuptools import setup

package_name = 'checkpoint_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ECE 148 Team 11',
    maintainer_email='team11@ucsd.edu',
    description='Links DonkeyCar checkpoint stops to ROS vision and mission control.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = checkpoint_bridge.bridge_node:main',
            'fake_vision = checkpoint_bridge.fake_vision:main',
        ],
    },
)
