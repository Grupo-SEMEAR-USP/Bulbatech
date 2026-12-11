"""Utilitarios de resolucao de caminhos para o pacote percepcao."""

import os

from ament_index_python.packages import get_package_share_directory


def resolve_path(path: str) -> str:
    """Resolve caminhos absolutos, com '~' ou relativos a share/percepcao."""
    expanded = os.path.expanduser(path)
    if os.path.isabs(expanded):
        return expanded
    return os.path.join(get_package_share_directory('percepcao'), expanded)
