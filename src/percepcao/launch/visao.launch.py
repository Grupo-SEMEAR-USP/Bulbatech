"""Launch da visao: camera, detector, controlador e localizador."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Monta a descricao de launch com os quatro nos de percepcao."""
    config = os.path.join(
        get_package_share_directory('percepcao'), 'config', 'visao.yaml'
    )

    def no(executable):
        return Node(
            package='percepcao',
            executable=executable,
            name=executable,
            parameters=[config],
            output='screen',
        )

    return LaunchDescription([
        no('no_camera'),
        no('no_detector'),
        no('no_controlador'),
        no('no_localizador'),
    ])
