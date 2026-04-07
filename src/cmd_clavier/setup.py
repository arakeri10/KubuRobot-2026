from setuptools import find_packages, setup

package_name = 'cmd_clavier'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eceborg',
    maintainer_email='github@arakeri.net',
    description='Main package with keyboard input for CDR 2026 robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_clavier = cmd_clavier.cmd_clavier:main',
        ],
    },
)
