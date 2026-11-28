from glob import glob

from setuptools import find_packages, setup

package_name = 'grain_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(include=['grain_vision', 'grain_vision.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grain Vision',
    maintainer_email='vision@example.com',
    description='RealSense D435i perception for the grain unloading cell',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['vision_node = grain_vision.ros.vision_node:main']},
)
