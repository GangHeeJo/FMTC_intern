import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'steer_net'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'model'), glob('model/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='fmtc',
    maintainer_email='fmtc@todo.todo',
    description='학습된 조향 모델로 /cmd_lane을 내는 노드(시간 측정 경기용)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'steer_net = steer_net.steer_net:main',
        ],
    },
)
