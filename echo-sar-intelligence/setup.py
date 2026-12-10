from setuptools import setup, find_packages  # type: ignore

package_name = 'echo_sar_intelligence'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/intelligence.launch.py']),
        ('share/' + package_name + '/config', ['configs/hardware_slave.yaml']),
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.24',
        'scipy>=1.11',
        'opencv-python>=4.8',
        'torch>=2.1',
        'torchvision>=0.16',
        'onnxruntime>=1.16',
        'Pillow>=10.0',
        'pyserial>=3.5'
    ],
    zip_safe=True,
    maintainer='ECHO-SAR Team',
    maintainer_email='echo-sar@example.com',
    description='ECHO-SAR Intelligence — Perception, sensor fusion, survivor/hazard detection, geo-localization, and semantic mapping.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'intelligence_node = echo_sar_intelligence.ros.nodes.intelligence_node:main',
        ],
    },
)
