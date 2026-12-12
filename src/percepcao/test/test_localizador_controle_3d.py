"""Testes do localizador, do controle, dos timeouts e da captura com a ESP32."""

import math
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped
from percepcao.no_controlador import calcula_avanco_cego
from percepcao.no_controlador import calcula_correcao_angular
from percepcao.no_controlador import comando_seguindo_2d
from percepcao.no_controlador import comando_seguindo_3d
from percepcao.no_controlador import mediana_pose
from percepcao.no_controlador import monta_servos
from percepcao.no_controlador import NoControlador
from percepcao.no_controlador import pose_no_gatilho
from percepcao.no_localizador import centro_efetivo_px
from percepcao.no_localizador import estima_pose_garra
from percepcao.no_localizador import NoLocalizadorAlvo
from percepcao.no_localizador import seleciona_deteccao
import pytest
import rclpy
from rclpy.qos import HistoryPolicy
from rclpy.qos import ReliabilityPolicy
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


def test_listas_vazias_soltam_aproximando_para_procurando(ros):
    """Solta o alvo apos 2.0 s de [], zera /cmd_vel e volta a PROCURANDO."""
    no, relogio = _controlador_em_busca()
    no.perdidos_para_soltar = 1000
    _trava_no_sol(no, relogio)
    assert no.modo == 'APROXIMANDO'

    _envia_listas_vazias(no, relogio, 1.6)
    assert no.modo == 'APROXIMANDO'

    no.pub_cmd = PublicadorFalso()
    relogio.agora_s += 1.0
    no.verifica_seguranca()
    assert no.modo == 'PROCURANDO'
    assert no.travado is False
    assert no.cx_filtrado is None
    assert no.pub_cmd.mensagens[-1].linear.x == 0.0
    assert no.pub_cmd.mensagens[-1].angular.z == 0.0
    no.destroy_node()


def test_fallback_2d_alinha_sem_avancar(ros):
    """Sem pose 3D, APROXIMANDO so gira pela caixa 2D e nunca trava."""
    no, relogio = _controlador_em_busca()
    no.pub_cmd = PublicadorFalso()
    for _ in range(no.deteccoes_para_travar):
        no.ao_receber_deteccoes(_mensagem_deteccoes('SOL', cx_px=480.0))
        relogio.agora_s += 0.2
    assert no.modo == 'APROXIMANDO'
    ultimo = no.pub_cmd.mensagens[-1]
    assert ultimo.linear.x == 0.0
    assert ultimo.angular.z == pytest.approx(-0.5)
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
    no.offset_garra_x_m = 0.0
    no.offset_garra_y_m = 0.0
    no.offset_garra_z_m = 0.0
    no.pub_pose = PublicadorFalso()
    no.ao_receber_imagem(Image(width=1280, height=720))
    no.ao_receber_imagem(Image(width=0, height=0))
    no.ao_receber_deteccoes(_mensagem_deteccoes('SOL', 960.0, 30.0))
    posicao = no.pub_pose.mensagens[0].pose.position
    assert posicao.x == pytest.approx(0.32)
    assert posicao.z == pytest.approx(0.6)
    no.destroy_node()


def test_localizador_nome_e_calibracao_padrao(ros, monkeypatch):
    """Usa o nome no_localizador e a calibracao 640x480 sem aviso."""
    logger = LoggerFalso()
    monkeypatch.setattr(NoLocalizadorAlvo, 'get_logger', logger.retorna_logger)
    no = NoLocalizadorAlvo()
    assert no.get_name() == 'no_localizador'
    assert no.foco_px == pytest.approx(880.0)
    assert no.lado_real_m == pytest.approx(0.03)
    assert (no.offset_garra_x_m, no.offset_garra_y_m, no.offset_garra_z_m) == (
        pytest.approx(0.0689), pytest.approx(0.0489), pytest.approx(0.026)
    )
    assert logger.avisos == []
    no.destroy_node()


def test_localizador_guarda_com_foco_zero(ros, monkeypatch):
    """Com foco_px = 0.0 avisa o fallback 2D e nao publica pose."""
    logger = LoggerFalso()
    monkeypatch.setattr(NoLocalizadorAlvo, 'get_logger', logger.retorna_logger)
    no = NoLocalizadorAlvo()
    no.foco_px = 0.0
    no._registra_parametros()
    assert len(logger.avisos) == 1
    assert '/alvo/pose' in logger.avisos[0]
    assert 'fallback 2D' in logger.avisos[0]
    no.pub_pose = PublicadorFalso()
    no.pub_visivel = PublicadorFalso()
    no.ao_receber_deteccoes(_mensagem_deteccoes('SOL'))
    assert no.pub_pose.mensagens == []
    assert no.pub_visivel.mensagens[-1].data is False
    no.destroy_node()


def test_controlador_avisa_velocidades_nao_medidas(ros, monkeypatch):
    """Avisa que o avanco cego esta inativo com velocidades efetivas 0.0."""
    logger = LoggerFalso()
    monkeypatch.setattr(NoControlador, 'get_logger', logger.retorna_logger)
    no = NoControlador()
    assert no.vel_linear_efetiva_mps == pytest.approx(0.0)
    assert len(logger.avisos) == 1
    assert 'Avanço cego inativo' in logger.avisos[0]
    assert 'TRAVANDO_ALVO' in logger.avisos[0]
    no.destroy_node()


FOCO_CALIBRADO_PX = 880.0
OFFSET_GARRA = (0.0689, 0.0489, 0.026)


def test_offset_cad_camera_para_garra():
    """Converte a pose da camera para a garra e preserva z_cam."""
    # Cubo de 3 cm com 132 px de lado a 880 px de foco fica a 0.20 m da lente.
    x, y, z = estima_pose_garra(
        320.0, 240.0, 132.0, 132.0,
        LADO_REAL_M, FOCO_CALIBRADO_PX, CENTRO_X_PX, CENTRO_Y_PX,
        OFFSET_GARRA[0], OFFSET_GARRA[1], OFFSET_GARRA[2],
    )
    assert x == pytest.approx(-0.0689)
    assert y == pytest.approx(-0.0489)
    assert z == pytest.approx(0.174)
    assert z + OFFSET_GARRA[2] == pytest.approx(0.20)


def test_gatilho_da_trava_na_zona_de_deteccao():
    """Trava so entre 0.18 e 0.20 m de z_cam e com |x| <= 0.012 m."""
    assert pose_no_gatilho(0.0, 0.18, 0.18, 0.20, 0.012) is True
    assert pose_no_gatilho(0.012, 0.20, 0.18, 0.20, 0.012) is True
    assert pose_no_gatilho(0.0, 0.179, 0.18, 0.20, 0.012) is False
    assert pose_no_gatilho(0.0, 0.201, 0.18, 0.20, 0.012) is False
    assert pose_no_gatilho(0.013, 0.19, 0.18, 0.20, 0.012) is False


def test_mediana_pose_ignora_amostra_ruim():
    """Usa a mediana de x e de z separadamente."""
    assert mediana_pose([(0.01, 0.16), (0.50, 0.90), (0.02, 0.17)]) == (0.02, 0.17)
    assert mediana_pose([]) is None


def test_correcao_angular_sentido_e_tolerancia():
    """Calcula theta = atan2(x, z) fora da tolerancia de 0.004 m."""
    theta, tempo = calcula_correcao_angular(0.01, 0.164, 0.004, 0.5)
    assert theta == pytest.approx(math.atan2(0.01, 0.164))
    assert tempo == pytest.approx(abs(theta) / 0.5)
    assert calcula_correcao_angular(0.003, 0.164, 0.004, 0.5) == (0.0, 0.0)


def test_avanco_cego_desconta_margem():
    """Desconta a margem do fundo e nunca gera distancia negativa."""
    distancia, tempo = calcula_avanco_cego(0.0, 0.105, 0.005, 0.05)
    assert distancia == pytest.approx(0.10)
    assert tempo == pytest.approx(2.0)
    assert calcula_avanco_cego(0.0, 0.003, 0.005, 0.05) == (0.0, 0.0)


def test_monta_servos_envia_tres_inteiros():
    """Envia [braco_grande, garra, servo_sensor] limitados a 0..180."""
    angulos = monta_servos(90, 200.7, -5)
    assert angulos == [90, 180, 0]
    for angulo in angulos:
        assert isinstance(angulo, int)


def test_qos_best_effort_compativel_com_micro_ros(ros):
    """Publica /cmd_vel e /esp32/servos com BEST_EFFORT e KEEP_LAST 1."""
    no = NoControlador()
    for publicador, topico in ((no.pub_cmd, '/cmd_vel'), (no.pub_servos, '/esp32/servos')):
        assert publicador.topic_name == topico
        qos = publicador.qos_profile
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos.history == HistoryPolicy.KEEP_LAST
        assert qos.depth == 1
    no.destroy_node()


def _controlador_com_falsos():
    """Cria um controlador com relogio e publicadores falsos."""
    no = NoControlador()
    relogio = RelogioFalso()
    no._agora_s = relogio.agora
    no.pub_cmd = PublicadorFalso()
    no.pub_servos = PublicadorFalso()
    no.pub_status = PublicadorFalso()
    no.pub_perto = PublicadorFalso()
    return no, relogio


def _mensagem_pose(x_garra_m, z_garra_m):
    """Monta /alvo/pose no referencial da garra."""
    msg = PoseStamped()
    msg.pose.position.x = x_garra_m
    msg.pose.position.z = z_garra_m
    return msg


def _roda_ciclos(no, relogio, segundos, passo_s=0.05):
    """Avanca o relogio e roda o timer de controle."""
    for _ in range(int(round(segundos / passo_s))):
        relogio.agora_s += passo_s
        no.ciclo_controle()


def _aproxima_ate_travar(no, relogio):
    """Busca SOL, trava pela visao e envia poses ate a zona de deteccao."""
    no._inicia_busca('SOL')
    _trava_no_sol(no, relogio)
    assert no.modo == 'APROXIMANDO'
    no.ao_receber_pose(_mensagem_pose(0.02, 0.224))
    assert no.modo == 'APROXIMANDO'
    # z_cam = 0.164 + 0.026 = 0.19 m e |x| = 0.010 m: dispara a trava.
    no.ao_receber_pose(_mensagem_pose(0.010, 0.164))
    assert no.modo == 'TRAVANDO_ALVO'
    # Com o robo parado, novas poses completam a janela de 3 amostras.
    no.ao_receber_pose(_mensagem_pose(0.010, 0.164))
    no.ao_receber_pose(_mensagem_pose(0.010, 0.164))
    assert no.modo == 'TRAVANDO_ALVO'


def test_busca_abre_garra_com_tres_inteiros(ros):
    """Envia [braco, garra aberta, sensor] ao iniciar a busca."""
    no, _ = _controlador_com_falsos()
    no._inicia_busca('SOL')
    assert list(no.pub_servos.mensagens[-1].data) == [90, 30, 90]
    no.destroy_node()


def test_trava_de_pose_zera_cmd_vel(ros):
    """Ao entrar na zona de 0.18-0.20 m, para o robo em TRAVANDO_ALVO."""
    no, relogio = _controlador_com_falsos()
    _aproxima_ate_travar(no, relogio)
    ultimo = no.pub_cmd.mensagens[-1]
    assert ultimo.linear.x == 0.0
    assert ultimo.angular.z == 0.0
    no.destroy_node()


def test_velocidades_nao_medidas_seguram_em_travando(ros):
    """Com velocidades efetivas 0.0, fica parado em TRAVANDO_ALVO."""
    no, relogio = _controlador_com_falsos()
    _aproxima_ate_travar(no, relogio)
    _roda_ciclos(no, relogio, 3.0)
    assert no.modo == 'TRAVANDO_ALVO'
    assert no.latch == pytest.approx((0.010, 0.164))
    for cmd in no.pub_cmd.mensagens[-10:]:
        assert cmd.linear.x == 0.0
        assert cmd.angular.z == 0.0
    no.destroy_node()


def test_captura_completa_imune_a_perda_de_visao(ros):
    """Corrige, avanca as cegas, fecha a garra e passa por CHEGOU ate PARADO."""
    no, relogio = _controlador_com_falsos()
    no.vel_angular_efetiva_radps = 0.5
    no.vel_linear_efetiva_mps = 0.05
    _aproxima_ate_travar(no, relogio)
    _roda_ciclos(no, relogio, 0.25)
    assert no.modo == 'CORRECAO_ANGULAR'
    assert no.pub_cmd.mensagens[-1].angular.z == pytest.approx(-0.35)

    _roda_ciclos(no, relogio, 0.15)
    assert no.modo == 'AVANCO_CEGO'
    inicio_avanco = len(no.pub_cmd.mensagens)
    # Avanco de ~3.2 s: maior que os timeouts de visao de 2.0 s, sem nenhuma deteccao.
    _roda_ciclos(no, relogio, 3.0)
    assert no.modo == 'AVANCO_CEGO'
    no.ao_receber_deteccoes(_mensagem_deteccoes())
    assert no.modo == 'AVANCO_CEGO'
    avancos = no.pub_cmd.mensagens[inicio_avanco:]
    assert len(avancos) >= 55
    for cmd in avancos:
        assert cmd.linear.x == pytest.approx(0.30)
        assert cmd.angular.z == 0.0

    _roda_ciclos(no, relogio, 0.3)
    assert no.modo == 'FECHANDO_GARRA'
    assert list(no.pub_servos.mensagens[-1].data) == [90, 110, 90]
    assert no.pub_cmd.mensagens[-1].linear.x == 0.0

    _roda_ciclos(no, relogio, 1.6)
    estados = [msg.data for msg in no.pub_status.mensagens]
    assert estados[-2:] == ['CHEGOU', 'PARADO']
    prontos = [msg.data for msg in no.pub_perto.mensagens]
    assert prontos[-2:] == [True, False]
    assert no.modo == 'PARADO'
    no.destroy_node()


def test_parar_interrompe_avanco_cego(ros):
    """O comando PARAR zera /cmd_vel mesmo durante o avanco cego."""
    no, relogio = _controlador_com_falsos()
    no.vel_angular_efetiva_radps = 0.5
    no.vel_linear_efetiva_mps = 0.05
    _aproxima_ate_travar(no, relogio)
    _roda_ciclos(no, relogio, 0.5)
    assert no.modo == 'AVANCO_CEGO'
    no.ao_receber_comando(SimpleNamespace(data='PARAR'))
    assert no.modo == 'PARADO'
    assert no.pub_cmd.mensagens[-1].linear.x == 0.0
    no.destroy_node()
