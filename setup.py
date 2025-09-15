import os.path
from glob import glob
from setuptools import setup

package_name = 'mimu_calibrate'

setup(
    name=package_name,
    version="1.0.0",
    packages=['mimu_calibrate'],
    package_dir={'': 'src'},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Phil Underwood',
    maintainer_email='beardydoc@gmail.com',
    description='The mimu_calibrate package',
    license='MIT',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]), # package record
        ('share/' + package_name, ['package.xml']), # xml data
        (os.path.join('share', package_name, 'launch'), glob('launch/*')), # launch files
    ],
    entry_points={
        'console_scripts': [
            'calibrate = mimu_calibrate.calibrate:main',
            'cloud_scale = mimu_calibrate.cloud_scale:main',
            'collate = mimu_calibrate.collate:main',
            'rectify = mimu_calibrate.rectify:main',
            'variance = mimu_calibrate.variance:main',
            'scaled_marker = mimu_calibrate.scaled_marker:main',
        ],
    },
)
