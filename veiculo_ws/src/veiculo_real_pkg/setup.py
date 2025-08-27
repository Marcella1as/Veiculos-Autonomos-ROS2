from setuptools import find_packages, setup

package_name = 'veiculo_real_pkg'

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
    maintainer='marcella-almeida-santos',
    maintainer_email='marcellaalmeidasantos0@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder_node = veiculo_real_pkg.encoder_node:main',
            'servos_node = veiculo_real_pkg.servos_node:main',
            'camera_node = veiculo_real_pkg.camera_node:main',
            'mission_node = veiculo_real_pkg.mission_node:main',

        ],
    },
)
