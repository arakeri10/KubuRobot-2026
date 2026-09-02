import os
import sys

from setuptools import setup

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from cython_build import cython_setup  # noqa: E402

package_name = 'communication'

setup(
    name=package_name,
    version='1.0.0',
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='Arakeri10',
    maintainer_email='eceborg@arakeri.net',
    description='Communication package for CDR 2026 robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "communication = communication.communication:main",
        ],
    },
    **cython_setup(package_name, ['communication']),
)
