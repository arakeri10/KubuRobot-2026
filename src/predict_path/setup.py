from setuptools import setup

package_name = 'predict_path'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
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
)
