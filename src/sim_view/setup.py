import os
import sys

from setuptools import setup

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from cython_build import cython_setup  # noqa: E402

package_name = 'sim_view'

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
    description='Visualisation graphique (Tkinter) de la simulation CDR2026 : table, robot, '
                'adversaire déplaçable, chemin A*, actions et timer.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_view = sim_view.sim_view:main',
        ],
    },
    **cython_setup(package_name, ['sim_view']),
)
