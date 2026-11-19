from setuptools import find_packages, setup

package_name = 'taller_final'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['README.md']),
        ('share/' + package_name + '/launch', ['launch/trabajo_final.launch.py']),
        ('share/' + package_name + '/urdf', ['urdf/burger_antenna.urdf.xacro']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'detector = taller_final.detector:main',
            'explorador = taller_final.explorador:main',
            'comparador = taller_final.comparador:main',
        ],
    },
)
