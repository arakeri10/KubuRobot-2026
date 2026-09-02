import os
import sys

from setuptools import setup

# Helper Cython partagé (racine du workspace) : livre le code en .so.
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from cython_build import cython_setup  # noqa: E402

package_name = 'predict_path'

setup(
    name=package_name,
    version='0.0.1',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='cdr2026',
    maintainer_email='anthropic@arakeri.net',
    description='Nœud ROS 2 de planification de chemin A*',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'predict_path = predict_path.predict_path:main',
        ],
    },
    **cython_setup(package_name, ['astar', 'zones_config', 'predict_path']),
)
