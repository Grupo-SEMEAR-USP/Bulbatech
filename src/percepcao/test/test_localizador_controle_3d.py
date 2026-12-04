"""Testes das funcoes puras do localizador e do controle 3D."""

from types import SimpleNamespace

from percepcao.no_controlador import comando_seguindo_3d
from percepcao.no_localizador import estima_pose_garra
from percepcao.no_localizador import seleciona_deteccao
import pytest

FOCO_PX = 600.0
LADO_REAL_M = 0.03
CENTRO_X_PX = 320.0
CENTRO_Y_PX = 240.0


def _deteccao(classe, score):
    """Cria uma deteccao falsa com uma hipotese (classe, score)."""
    hipotese = SimpleNamespace(class_id=classe, score=score)
    resultado = SimpleNamespace(hypothesis=hipotese)
    return SimpleNamespace(results=[resultado])


def _pose(cx_px, size_px, offset_x=0.0, offset_y=0.0, offset_z=0.0):
    """Chama estima_pose_garra com a camera padrao do teste."""
    return estima_pose_garra(
        cx_px, CENTRO_Y_PX, size_px, size_px,
        LADO_REAL_M, FOCO_PX, CENTRO_X_PX, CENTRO_Y_PX,
        offset_x, offset_y, offset_z,
    )


def test_seleciona_sol_mesmo_com_nuvem_de_score_maior():
    """Escolhe SOL quando a NUVEM tem score maior."""
    sol = _deteccao('SOL', 0.75)
    nuvem = _deteccao('NUVEM', 0.95)
    assert seleciona_deteccao([nuvem, sol], 'SOL') is sol


def test_seleciona_nuvem_mesmo_com_sol_de_score_maior():
    """Escolhe NUVEM quando o SOL tem score maior."""
    sol = _deteccao('SOL', 0.95)
    nuvem = _deteccao('NUVEM', 0.75)
    assert seleciona_deteccao([sol, nuvem], 'NUVEM') is nuvem


def test_seleciona_maior_score_da_classe():
    """Entre duas da mesma classe, escolhe a de maior score."""
    fraca = _deteccao('SOL', 0.71)
    forte = _deteccao('SOL', 0.90)
    assert seleciona_deteccao([fraca, forte], 'SOL') is forte


def test_seleciona_none_sem_classe_alvo_presente():
    """Retorna None quando a classe buscada nao aparece."""
    nuvem = _deteccao('NUVEM', 0.95)
    assert seleciona_deteccao([nuvem], 'SOL') is None


def test_seleciona_none_sem_deteccoes():
    """Retorna None para lista vazia."""
    assert seleciona_deteccao([], 'SOL') is None


def test_seleciona_qualquer_classe_com_alvo_vazio():
    """Aceita qualquer classe quando classe_alvo e vazia."""
    sol = _deteccao('SOL', 0.75)
    nuvem = _deteccao('NUVEM', 0.95)
    assert seleciona_deteccao([sol, nuvem], '') is nuvem


def test_seleciona_qualquer_classe_com_alvo_none():
    """Aceita qualquer classe quando classe_alvo e None."""
    sol = _deteccao('SOL', 0.95)
    nuvem = _deteccao('NUVEM', 0.75)
    assert seleciona_deteccao([sol, nuvem], None) is sol


def test_seleciona_ignora_deteccao_sem_resultados():
    """Ignora deteccoes sem hipoteses."""
    vazia = SimpleNamespace(results=[])
    sol = _deteccao('SOL', 0.80)
    assert seleciona_deteccao([vazia, sol], 'SOL') is sol


def test_pose_pinhole_valores_conhecidos():
    """Projeta um cubo de 30 px, 100 px a direita do centro."""
    x, y, z = _pose(420.0, 30.0)
    assert z == pytest.approx(0.6)
    assert x == pytest.approx(0.1)
    assert y == pytest.approx(0.0)


def test_pose_aplica_offsets_da_garra():
    """Subtrai exatamente os offsets da garra."""
    x, y, z = _pose(420.0, 30.0, 0.02, 0.01, 0.05)
    assert x == pytest.approx(0.08)
    assert y == pytest.approx(-0.01)
    assert z == pytest.approx(0.55)


def test_pose_none_com_foco_nao_calibrado():
    """Retorna None quando foco_px <= 0.0."""
    pose = estima_pose_garra(
        420.0, 240.0, 30.0, 30.0, LADO_REAL_M, 0.0, CENTRO_X_PX, CENTRO_Y_PX)
    assert pose is None


def test_pose_none_com_lado_nao_calibrado():
    """Retorna None quando lado_real_m <= 0.0."""
    pose = estima_pose_garra(
        420.0, 240.0, 30.0, 30.0, 0.0, FOCO_PX, CENTRO_X_PX, CENTRO_Y_PX)
    assert pose is None


def test_pose_none_com_caixa_vazia():
    """Retorna None quando a caixa tem tamanho zero."""
    assert _pose(420.0, 0.0) is None


def test_comando_3d_alvo_a_direita_gira_negativo():
    """Alvo a direita da garra gera angular_z negativo."""
    linear_x, angular_z = comando_seguindo_3d(0.1, 0.5, 1.0, 0.1)
    assert linear_x == pytest.approx(0.1)
    assert angular_z == pytest.approx(-0.2)


def test_comando_3d_alvo_a_esquerda_gira_positivo():
    """Alvo a esquerda da garra gera angular_z positivo."""
    linear_x, angular_z = comando_seguindo_3d(-0.1, 0.5, 1.0, 0.1)
    assert linear_x == pytest.approx(0.1)
    assert angular_z == pytest.approx(0.2)


def test_comando_3d_dentro_da_zona_morta_nao_gira():
    """Dentro da zona morta, angular_z e zero."""
    linear_x, angular_z = comando_seguindo_3d(0.1, 0.5, 1.0, 0.1, 0.15)
    assert linear_x == pytest.approx(0.1)
    assert angular_z == 0.0


def test_comando_3d_fora_da_zona_morta_gira():
    """Fora da zona morta, o giro volta a ser proporcional."""
    linear_x, angular_z = comando_seguindo_3d(0.2, 0.5, 1.0, 0.1, 0.15)
    assert angular_z == pytest.approx(-0.4)


def test_comando_3d_z_zero_nao_divide_por_zero():
    """Com z = 0, usa o minimo de 1e-3 m no divisor."""
    linear_x, angular_z = comando_seguindo_3d(0.001, 0.0, 1.0, 0.1)
    assert angular_z == pytest.approx(-1.0)
