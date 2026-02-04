from setuptools import find_packages, setup

package_name = 'cmd_txt'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Arakeri10',
    maintainer_email='eceborg@arakeri.net',
    description='Main package for CDR 2025 robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_txt = cmd_txt.cmd_txt:main',
        ],
    },
)
