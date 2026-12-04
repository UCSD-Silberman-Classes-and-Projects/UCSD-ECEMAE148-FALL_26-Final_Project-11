from setuptools import setup

package_name = 'inspector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['board.blob', 'board.json']},   # YOLO model, used by vision.py
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ECE 148 Team 11',
    maintainer_email='team11@ucsd.edu',
    description='Turret + vision node for the inspection robot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'inspector_node = inspector.inspector_node:main',
        ],
    },
)
