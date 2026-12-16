from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'proxima_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    extras_require={
        'test': [
            'pytest',
        ],
    },
    zip_safe=True,
    maintainer='smuchars',
    maintainer_email='mucharski.selim@gmail.com',
    description='Bringup of the whole Proxima robot: base, manipulator, full robot description',
    license='Apache License 2.0',
)
