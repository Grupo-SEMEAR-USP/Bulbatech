"""Configuracao de instalacao do pacote ROS 2 percepcao."""

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'percepcao'


def package_files(directory):
    """Mapeia recursivamente todos os arquivos de um diretorio para share/."""
    paths = []
    for path, _, filenames in os.walk(directory):
        for filename in filenames:
            paths.append((
                os.path.join('share', package_name, path),
                [os.path.join(path, filename)],
            ))
    return paths


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ] + package_files('weights'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lucas',
    maintainer_email='souza.lucas2@usp.br',
    description='Subsistema de visao computacional e controle visual do Bulbatech.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'no_camera = percepcao.no_camera:main',
            'no_detector = percepcao.no_detector:main',
            'no_controlador = percepcao.no_controlador:main',
            'no_localizador = percepcao.no_localizador:main',
        ],
    },
)
