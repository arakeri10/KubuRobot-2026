import os
import sys

from setuptools import setup

# Helper Cython partagé (racine du workspace) : livre le code en .so.
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from cython_build import cython_setup  # noqa: E402

package_name = 'match_engine'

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
    maintainer_email='github@arakeri.net',
    description="Logique principale (moteur d'exécution) + protocole Command, partagés par cmd_txt et cmd_auto",
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
    **cython_setup(package_name, ['command', 'constants', 'engine']),
)
