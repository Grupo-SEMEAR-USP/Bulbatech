"""Testes do localizador, do controle 3D, dos timeouts e da resolucao."""

from types import SimpleNamespace

from percepcao.no_controlador import comando_seguindo_2d
from percepcao.no_controlador import comando_seguindo_3d
from percepcao.no_controlador import NoControlador
from percepcao.no_localizador import centro_efetivo_px
from percepcao.no_localizador import estima_pose_garra
from percepcao.no_localizador import NoLocalizadorAlvo
from percepcao.no_localizador import seleciona_deteccao
import pytest
import rclpy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D
from vision_msgs.msg import Detection2DArray
from vision_msgs.msg import ObjectHypothesisWithPose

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


class RelogioFalso:
    """Controla o tempo lido pelo controlador nos testes."""

    def __init__(self):
        """Inicia o relogio em zero segundo."""
        self.agora_s = 0.0

    def agora(self):
        """Retorna o tempo simulado em segundos."""
        return self.agora_s


class LoggerFalso:
    """Guarda logs informativos e avisos."""

    def __init__(self):
        """Inicia as listas de logs vazias."""
        self.infos = []
        self.avisos = []

    def info(self, mensagem, **opcoes):
        """Guarda um log informativo."""
        self.infos.append(mensagem)

    def warning(self, mensagem, **opcoes):
        """Guarda um aviso."""
        self.avisos.append(mensagem)

    def retorna_logger(self):
        """Retorna este logger no lugar do logger do no."""
        return self


class PublicadorFalso:
    """Guarda as mensagens publicadas."""

    def __init__(self):
        """Inicia sem mensagens."""
        self.mensagens = []

    def publish(self, msg):
        """Guarda uma mensagem publicada."""
        self.mensagens.append(msg)


@pytest.fixture
def ros():
    """Inicia e encerra o contexto ROS 2 de cada teste."""
    rclpy.init()
    yield
    rclpy.shutdown()


def _mensagem_deteccoes(classe=None, cx_px=320.0, lado_px=40.0):
    """Monta /visao/deteccoes vazia ou com uma deteccao."""
    msg = Detection2DArray()
    if classe is None:
        return msg
    deteccao = Detection2D()
    deteccao.bbox.center.position.x = cx_px
    deteccao.bbox.center.position.y = 240.0
    deteccao.bbox.size_x = lado_px
    deteccao.bbox.size_y = lado_px
    hipotese = ObjectHypothesisWithPose()
    hipotese.hypothesis.class_id = classe
    hipotese.hypothesis.score = 0.9
    deteccao.results.append(hipotese)
    msg.detections.append(deteccao)
    return msg


def _controlador_em_busca():
    """Cria um controlador com relogio falso buscando SOL."""
    no = NoControlador()
    relogio = RelogioFalso()
    no._agora_s = relogio.agora
    no._inicia_busca('SOL')
    return no, relogio


def _trava_no_sol(no, relogio):
    """Envia deteccoes validas ate o controlador travar."""
    for _ in range(no.deteccoes_para_travar):
        no.ao_receber_deteccoes(_mensagem_deteccoes('SOL'))
        no.verifica_seguranca()
        relogio.agora_s += 0.2


def _envia_listas_vazias(no, relogio, segundos):
    """Envia [] a cada 0.2 s e roda o timer de seguranca."""
    passos = int(round(segundos / 0.2))
    for _ in range(passos):
        no.ao_receber_deteccoes(_mensagem_deteccoes())
        no.verifica_seguranca()
        relogio.agora_s += 0.2


def test_listas_vazias_soltam_seguindo_para_procurando(ros):
    """Solta o alvo apos 2.0 s de [] e volta a PROCURANDO."""
    no, relogio = _controlador_em_busca()
    no.perdidos_para_soltar = 1000
    _trava_no_sol(no, relogio)
    assert no.modo == 'SEGUINDO'

    _envia_listas_vazias(no, relogio, 1.6)
    assert no.modo == 'SEGUINDO'

    _envia_listas_vazias(no, relogio, 1.0)
    assert no.modo == 'PROCURANDO'
    assert no.travado is False
    assert no.cx_filtrado is None
    no.destroy_node()


def test_listas_vazias_nao_param_procurando(ros):
    """Mantem PROCURANDO enquanto chegam [] por mais de 2.0 s."""
    no, relogio = _controlador_em_busca()
    _envia_listas_vazias(no, relogio, 4.0)
    assert no.modo == 'PROCURANDO'
    no.destroy_node()


def test_silencio_do_sensor_entra_em_parado(ros):
    """Para quando /visao/deteccoes fica em silencio por mais de 2.0 s."""
    no, relogio = _controlador_em_busca()
    _trava_no_sol(no, relogio)
    relogio.agora_s += 2.2
    no.verifica_seguranca()
    assert no.modo == 'PARADO'
    no.destroy_node()


def test_comando_2d_usa_largura_real():
    """Usa o centro de 1280 px para calcular o erro."""
    linear_x, angular_z = comando_seguindo_2d(960.0, 1280.0, 1.0, 0.1)
    assert linear_x == pytest.approx(0.1)
    assert angular_z == pytest.approx(-0.5)


def test_comando_2d_largura_invalida_nao_divide_por_zero():
    """Nao gera ZeroDivisionError com largura <= 0."""
    linear_x, angular_z = comando_seguindo_2d(0.0, 0.0, 1.0, 0.1)
    assert linear_x == pytest.approx(0.1)
    assert angular_z == pytest.approx(1.0)


def test_controlador_le_resolucao_e_ignora_invalida(ros):
    """Troca para 1280x720 e mantem o valor com dimensoes <= 0."""
    no = NoControlador()
    assert no.largura_imagem_px == pytest.approx(640.0)
    assert no.altura_imagem_px == pytest.approx(480.0)
    no.ao_receber_imagem(Image(width=1280, height=720))
    no.ao_receber_imagem(Image(width=0, height=0))
    assert no.largura_imagem_px == pytest.approx(1280.0)
    assert no.altura_imagem_px == pytest.approx(720.0)
    no.destroy_node()


def test_centro_efetivo_escala_para_1280x720():
    """Escala o centro 320x240 para 640x360."""
    centro = centro_efetivo_px(320.0, 240.0, 1280.0, 720.0)
    assert centro == pytest.approx((640.0, 360.0))


def test_centro_efetivo_fallback_com_dimensao_invalida():
    """Mantem o centro configurado com dimensoes <= 0."""
    assert centro_efetivo_px(320.0, 240.0, 0.0, 720.0) == (320.0, 240.0)
    assert centro_efetivo_px(320.0, 240.0, 1280.0, -1.0) == (320.0, 240.0)


def test_localizador_usa_centro_da_resolucao_real(ros):
    """Calcula x = 0.32 m para cx = 960 em um quadro 1280x720."""
    no = NoLocalizadorAlvo()
    no.lado_real_m = LADO_REAL_M
    no.foco_px = FOCO_PX
    no.pub_pose = PublicadorFalso()
    no.ao_receber_imagem(Image(width=1280, height=720))
    no.ao_receber_imagem(Image(width=0, height=0))
    no.ao_receber_deteccoes(_mensagem_deteccoes('SOL', 960.0, 30.0))
    posicao = no.pub_pose.mensagens[0].pose.position
    assert posicao.x == pytest.approx(0.32)
    assert posicao.z == pytest.approx(0.6)
    no.destroy_node()


def test_localizador_nome_e_aviso_sem_foco(ros, monkeypatch):
    """Usa o nome no_localizador e avisa que o fallback 2D segue ativo."""
    logger = LoggerFalso()
    monkeypatch.setattr(NoLocalizadorAlvo, 'get_logger', logger.retorna_logger)
    no = NoLocalizadorAlvo()
    assert no.get_name() == 'no_localizador'
    assert no.foco_px == pytest.approx(0.0)
    assert len(logger.avisos) == 1
    assert '/alvo/pose' in logger.avisos[0]
    assert 'fallback 2D' in logger.avisos[0]
    no.ao_receber_deteccoes(_mensagem_deteccoes('SOL'))
    no.destroy_node()


def test_controlador_avisa_sem_distancia_captura(ros, monkeypatch):
    """Avisa que a captura 3D esta inativa e segue no fallback 2D."""
    logger = LoggerFalso()
    monkeypatch.setattr(NoControlador, 'get_logger', logger.retorna_logger)
    no = NoControlador()
    assert no.distancia_captura_m == pytest.approx(0.0)
    assert len(logger.avisos) == 1
    assert 'Captura 3D inativa' in logger.avisos[0]
    assert 'fallback 2D' in logger.avisos[0]
    no.destroy_node()
