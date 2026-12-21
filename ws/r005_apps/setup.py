from glob import glob
from setuptools import find_packages, setup

package_name = 'r005_apps'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rekis',
    maintainer_email='patrick92105039@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
                'console_scripts': [
            'r005_goto = r005_apps.r005_goto:main',
            'esp32_cam = r005_apps.esp32_cam:main',
            'locate_object = r005_apps.locate_object:main',
            'goto_target = r005_apps.goto_target:main',
        ],
    },
)
