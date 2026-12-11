"""
Testes unitários da função pura ``deteccao_valida``.

Cobrem detecções válidas de ``NUVEM`` e ``SOL`` em diferentes
distâncias e ângulos, além da rejeição por proporção, área mínima,
posição vertical (ROI superior) e dimensões inválidas.
"""

from percepcao.no_detector import deteccao_valida

LARGURA = 640
ALTURA = 480
ASPECT_MIN = 0.60
ASPECT_MAX = 1.65
AREA_MIN = 0.0004
Y_MIN = 0.05


def _valida(x_min, y_min, x_max, y_max):
    """Chama ``deteccao_valida`` com os limites padrão do teste."""
    return deteccao_valida(
        x_min,
        y_min,
        x_max,
        y_max,
        LARGURA,
        ALTURA,
        ASPECT_MIN,
        ASPECT_MAX,
        AREA_MIN,
        Y_MIN,
    )


def test_nuvem_valida_proxima():
    """Aceita uma NUVEM grande e centralizada (objeto próximo)."""
    assert _valida(260, 180, 380, 300) is True


def test_sol_valido_distante():
    """Aceita um SOL pequeno porém acima da área mínima (distante)."""
    assert _valida(300, 200, 318, 218) is True


def test_sol_valido_angulo_lateral():
    """Aceita um SOL deslocado para a lateral (ângulo diferente)."""
    assert _valida(500, 240, 560, 300) is True


def test_rejeita_proporcao_horizontal():
    """Rejeita caixa larga demais (caso d2c2bd05)."""
    assert _valida(100, 200, 400, 260) is False


def test_rejeita_proporcao_vertical():
    """Rejeita caixa alta e estreita (proporção abaixo do mínimo)."""
    assert _valida(300, 150, 330, 360) is False


def test_rejeita_area_minima():
    """Rejeita caixa pequena demais (caso c9d6a63d)."""
    assert _valida(320, 240, 328, 248) is False


def test_aceita_borda_vertical_exata():
    """Aceita caixa cuja borda superior está exatamente em 0.05."""
    assert _valida(300, 24, 360, 84) is True


def test_rejeita_roi_vertical_superior():
    """Rejeita caixa um pixel antes da borda vertical mínima."""
    assert _valida(300, 23, 360, 83) is False


def test_rejeita_largura_invalida():
    """Rejeita caixa com largura não positiva."""
    assert _valida(300, 200, 300, 260) is False


def test_rejeita_altura_invalida():
    """Rejeita caixa com altura não positiva."""
    assert _valida(300, 200, 360, 200) is False


def test_rejeita_dimensoes_quadro_invalidas():
    """Rejeita quando as dimensões do quadro não são positivas."""
    assert (
        deteccao_valida(
            260, 180, 380, 300, 0, 0, ASPECT_MIN, ASPECT_MAX, AREA_MIN, Y_MIN
        )
        is False
    )
