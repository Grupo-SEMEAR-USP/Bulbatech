"""No controlador de percepcao: busca, aproxima e captura o alvo com a ESP32."""

import math
import statistics

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_msgs.msg import Int32MultiArray
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

ESTADOS_COM_VISAO = ('PROCURANDO', 'APROXIMANDO')


def comando_seguindo_3d(x_m, z_m, ganho_angular_3d, velocidade_linear, zona_morta_x_m=0.0):
    """Calcula (linear_x, angular_z) a partir da posicao (x, z) relativa a garra."""
    if abs(x_m) <= zona_morta_x_m:
        return (velocidade_linear, 0.0)
    # Erro angular aproximado por x / z (tangente do angulo ate o alvo).
    erro_angular = x_m / max(z_m, 1e-3)
    return (velocidade_linear, -ganho_angular_3d * erro_angular)


def comando_seguindo_2d(cx_px, largura_img_px, ganho_angular, velocidade_linear):
    """Calcula o comando 2D usando a largura real do quadro."""
    largura_segura = max(float(largura_img_px), 1.0)
    erro = (cx_px - largura_segura / 2.0) / (largura_segura / 2.0)
    return (velocidade_linear, -ganho_angular * erro)


def limita_unitario(valor):
    """Limita um comando ao intervalo -1.0..1.0 aceito pelo firmware."""
    return max(-1.0, min(1.0, float(valor)))


def pose_no_gatilho(x_garra_m, z_cam_m, zona_min_m, zona_max_m, tolerancia_lateral_m):
    """Indica se a pose esta na zona de deteccao e alinhada com a garra."""
    if z_cam_m < zona_min_m or z_cam_m > zona_max_m:
        return False
    return abs(x_garra_m) <= tolerancia_lateral_m


def mediana_pose(amostras):
    """Retorna a mediana (x, z) de uma lista de amostras (x, z), ou None."""
    if not amostras:
        return None
    lista_x = []
    lista_z = []
    for x_m, z_m in amostras:
        lista_x.append(x_m)
        lista_z.append(z_m)
    return (statistics.median(lista_x), statistics.median(lista_z))


def calcula_correcao_angular(x_latch_m, z_latch_m, tolerancia_m, vel_efetiva_radps):
    """Retorna (theta, tempo_s) do giro que alinha a garra ao alvo travado."""
    if abs(x_latch_m) <= tolerancia_m:
        return (0.0, 0.0)
    theta = math.atan2(x_latch_m, z_latch_m)
    if vel_efetiva_radps <= 0.0:
        return (theta, 0.0)
    return (theta, abs(theta) / vel_efetiva_radps)


def calcula_avanco_cego(x_latch_m, z_latch_m, margem_m, vel_efetiva_mps):
    """Retorna (distancia_m, tempo_s) do avanco em linha reta ate o alvo."""
    distancia = max(0.0, math.hypot(x_latch_m, z_latch_m) - margem_m)
    if vel_efetiva_mps <= 0.0:
        return (distancia, 0.0)
    return (distancia, distancia / vel_efetiva_mps)


def monta_servos(braco_graus, garra_graus, sensor_graus):
    """Monta [braco_grande, garra, servo_sensor] em inteiros de 0 a 180 graus."""
    angulos = []
    for valor in (braco_graus, garra_graus, sensor_graus):
        angulos.append(min(180, max(0, int(valor))))
    return angulos


class NoControlador(Node):
    """Controla busca, aproximacao, avanco cego e captura do alvo."""

    def __init__(self):
        """Declara parâmetros e inicia o controlador."""
        super().__init__('no_controlador')
        self._declara_parametros()
        self._declara_parametros_captura()
        self._carrega_parametros()
        self._carrega_parametros_captura()
        self._inicia_estado()
        self._cria_comunicacao()
        self._registra_parametros()

    def _declara_parametros(self):
        """Declara os parâmetros de busca, aproximação e timeouts."""
        self.declare_parameter('largura_imagem_px', 640.0)
        self.declare_parameter('altura_imagem_px', 480.0)
        self.declare_parameter('periodo_controle_s', 0.05)
        self.declare_parameter('alfa_ema', 0.4)
        self.declare_parameter('deteccoes_para_travar', 3)
        self.declare_parameter('perdidos_para_soltar', 5)
        self.declare_parameter('timeout_seguranca_s', 2.0)
        self.declare_parameter('timeout_deteccao_s', 2.0)
        self.declare_parameter('usar_pose_3d', True)
        self.declare_parameter('offset_garra_z_m', 0.026)
        self.declare_parameter('vel_angular_busca_radps', 0.35)
        self.declare_parameter('velocidade_linear', 0.1)
        self.declare_parameter('ganho_angular', 1.0)
        self.declare_parameter('ganho_angular_3d', 1.0)

    def _declara_parametros_captura(self):
        """Declara os parâmetros da trava de pose, do avanço cego e dos servos."""
        self.declare_parameter('janela_latch_amostras', 3)
        self.declare_parameter('zona_deteccao_min_m', 0.18)
        self.declare_parameter('zona_deteccao_max_m', 0.20)
        self.declare_parameter('tolerancia_lateral_latch_m', 0.012)
        self.declare_parameter('tempo_estabilizacao_s', 0.20)
        self.declare_parameter('tolerancia_angular_lateral_m', 0.004)
        self.declare_parameter('margem_fundo_garra_m', 0.005)
        self.declare_parameter('vel_angular_correcao_cmd', 0.35)
        self.declare_parameter('vel_avanco_cego_mps', 0.30)
        self.declare_parameter('vel_angular_efetiva_radps', 0.0)
        self.declare_parameter('vel_linear_efetiva_mps', 0.0)
        self.declare_parameter('servo_braco_angulo', 90)
        self.declare_parameter('servo_sensor_angulo', 90)
        self.declare_parameter('servo_garra_aberta_angulo', 30)
        self.declare_parameter('servo_garra_fechada_angulo', 110)
        self.declare_parameter('tempo_fechamento_garra_s', 1.5)

    def _valor(self, nome):
        """Retorna o valor de um parâmetro declarado."""
        return self.get_parameter(nome).value

    def _carrega_parametros(self):
        """Lê os parâmetros de busca, aproximação e timeouts."""
        self.largura_imagem_px = float(self._valor('largura_imagem_px'))
        self.altura_imagem_px = float(self._valor('altura_imagem_px'))
        if self.largura_imagem_px <= 0.0:
            self.largura_imagem_px = 640.0
        if self.altura_imagem_px <= 0.0:
            self.altura_imagem_px = 480.0
        self.periodo_controle_s = float(self._valor('periodo_controle_s'))
        if self.periodo_controle_s <= 0.0:
            self.periodo_controle_s = 0.05
        self.alfa_ema = float(self._valor('alfa_ema'))
        self.deteccoes_para_travar = int(self._valor('deteccoes_para_travar'))
        self.perdidos_para_soltar = int(self._valor('perdidos_para_soltar'))
        self.timeout_seguranca_s = float(self._valor('timeout_seguranca_s'))
        self.timeout_deteccao_s = float(self._valor('timeout_deteccao_s'))
        self.usar_pose_3d = bool(self._valor('usar_pose_3d'))
        self.offset_garra_z_m = float(self._valor('offset_garra_z_m'))
        self.vel_angular_busca_radps = float(self._valor('vel_angular_busca_radps'))
        self.velocidade_linear = float(self._valor('velocidade_linear'))
        self.ganho_angular = float(self._valor('ganho_angular'))
        self.ganho_angular_3d = float(self._valor('ganho_angular_3d'))

    def _carrega_parametros_captura(self):
        """Lê os parâmetros da trava de pose, do avanço cego e dos servos."""
        self.janela_latch_amostras = max(1, int(self._valor('janela_latch_amostras')))
        self.zona_deteccao_min_m = float(self._valor('zona_deteccao_min_m'))
        self.zona_deteccao_max_m = float(self._valor('zona_deteccao_max_m'))
        self.tolerancia_lateral_latch_m = float(self._valor('tolerancia_lateral_latch_m'))
        self.tempo_estabilizacao_s = float(self._valor('tempo_estabilizacao_s'))
        self.tolerancia_angular_lateral_m = float(
            self._valor('tolerancia_angular_lateral_m')
        )
        self.margem_fundo_garra_m = float(self._valor('margem_fundo_garra_m'))
        self.vel_angular_correcao_cmd = float(self._valor('vel_angular_correcao_cmd'))
        self.vel_avanco_cego_mps = float(self._valor('vel_avanco_cego_mps'))
        self.vel_angular_efetiva_radps = float(self._valor('vel_angular_efetiva_radps'))
        self.vel_linear_efetiva_mps = float(self._valor('vel_linear_efetiva_mps'))
        self.servo_braco_angulo = int(self._valor('servo_braco_angulo'))
        self.servo_sensor_angulo = int(self._valor('servo_sensor_angulo'))
        self.servo_garra_aberta_angulo = int(self._valor('servo_garra_aberta_angulo'))
        self.servo_garra_fechada_angulo = int(self._valor('servo_garra_fechada_angulo'))
        self.tempo_fechamento_garra_s = float(self._valor('tempo_fechamento_garra_s'))

    def _cria_comunicacao(self):
        """Cria publicadores, assinaturas e o timer de controle."""
        # Mesmo perfil do rclc_subscription_init_best_effort do firmware.
        qos_esp32 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', qos_esp32)
        self.pub_servos = self.create_publisher(Int32MultiArray, '/esp32/servos', qos_esp32)
        self.pub_perto = self.create_publisher(Bool, '/alvo/pronto_para_garra', 1)
        self.pub_status = self.create_publisher(String, '/controle/status', 1)
        self.assinatura = self.create_subscription(
            Detection2DArray, '/visao/deteccoes', self.ao_receber_deteccoes, 1
        )
        self.assinatura_comando = self.create_subscription(
            String, '/controle/comando', self.ao_receber_comando, 1
        )
        self.assinatura_pose = self.create_subscription(
            PoseStamped, '/alvo/pose', self.ao_receber_pose, 1
        )
        self.assinatura_imagem = self.create_subscription(
            Image, '/camera/imagem', self.ao_receber_imagem, 1
        )
        self.timer_controle = self.create_timer(self.periodo_controle_s, self.ciclo_controle)

    def _registra_parametros(self):
        """Registra os parâmetros carregados e avisa sobre velocidades não medidas."""
        self.get_logger().info(
            f'Controle: resolucao={self.largura_imagem_px:.0f}x'
            f'{self.altura_imagem_px:.0f}, periodo={self.periodo_controle_s:.2f}s, '
            f'timeout_sensor={self.timeout_seguranca_s:.1f}s, '
            f'timeout_alvo={self.timeout_deteccao_s:.1f}s, '
            f'busca={self.vel_angular_busca_radps:.2f}, '
            f'zona=[{self.zona_deteccao_min_m:.3f}, {self.zona_deteccao_max_m:.3f}]m, '
            f'tol_latch={self.tolerancia_lateral_latch_m:.3f}m, '
            f'tol_giro={self.tolerancia_angular_lateral_m:.3f}m, '
            f'giro_cmd={self.vel_angular_correcao_cmd:.2f}, '
            f'avanco_cmd={self.vel_avanco_cego_mps:.2f}, '
            f'giro_real={self.vel_angular_efetiva_radps:.3f}rad/s, '
            f'avanco_real={self.vel_linear_efetiva_mps:.3f}m/s, '
            f'servos=[{self.servo_braco_angulo}, {self.servo_garra_aberta_angulo}/'
            f'{self.servo_garra_fechada_angulo}, {self.servo_sensor_angulo}]'
        )
        if not self._velocidades_medidas():
            self.get_logger().warning(
                'Avanço cego inativo: vel_angular_efetiva_radps ou '
                'vel_linear_efetiva_mps <= 0.0; o robô para em TRAVANDO_ALVO.'
            )

    def _velocidades_medidas(self):
        """Indica se as velocidades reais do robô foram medidas."""
        return self.vel_angular_efetiva_radps > 0.0 and self.vel_linear_efetiva_mps > 0.0

    def _inicia_estado(self):
        """Zera o estado interno e inicia no modo PARADO."""
        self.modo = None
        self._altera_modo('PARADO')
        self.classe_alvo = None
        self._limpa_alvo()
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        self.ultima_deteccao_s = agora
        self.pose_3d = None
        self.ultima_pose_s = 0.0
        self.inicio_etapa_s = agora
        self.duracao_etapa_s = 0.0
        self.theta_correcao = 0.0
        self.aviso_bloqueio_emitido = False

    def _limpa_alvo(self):
        """Limpa trava, filtro e amostras de pose do alvo."""
        self.cx_filtrado = None
        self.tamanho_filtrado = None
        self.consecutivas = 0
        self.perdidas = 0
        self.travado = False
        self.amostras_pose = []
        self.latch = None

    def _agora_s(self):
        """Retorna o tempo atual em segundos."""
        return self.get_clock().now().nanoseconds / 1e9

    def _altera_modo(self, novo_modo):
        """Altera o modo e registra a transição."""
        modo_anterior = self.modo
        if modo_anterior == novo_modo:
            return
        self.modo = novo_modo
        if modo_anterior is None:
            self.get_logger().info(f'Estado inicial: {novo_modo}')
            return
        self.get_logger().info(
            f'Transição de estado: {modo_anterior} -> {novo_modo}'
        )

    def ao_receber_pose(self, msg):
        """Guarda a pose do alvo na garra e verifica o gatilho da trava."""
        self.pose_3d = msg.pose.position
        self.ultima_pose_s = self._agora_s()
        if self.modo == 'APROXIMANDO':
            self._guarda_amostra_pose()
            self._verifica_gatilho()
        elif self.modo == 'TRAVANDO_ALVO':
            self._guarda_amostra_pose()

    def ao_receber_imagem(self, msg):
        """Atualiza as dimensões reais do quadro quando forem válidas."""
        if msg.width > 0:
            self.largura_imagem_px = float(msg.width)
        if msg.height > 0:
            self.altura_imagem_px = float(msg.height)

    def _pose_3d_ativa(self):
        """Indica se ha uma pose 3D recente e valida para usar no controle."""
        if not self.usar_pose_3d or self.pose_3d is None:
            return False
        if self.pose_3d.z <= 0.0:
            return False
        agora = self._agora_s()
        return (agora - self.ultima_pose_s) <= self.timeout_seguranca_s

    def _guarda_amostra_pose(self):
        """Guarda (x_garra, z_garra) na janela deslizante de amostras."""
        if not self._pose_3d_ativa():
            return
        self.amostras_pose.append((self.pose_3d.x, self.pose_3d.z))
        while len(self.amostras_pose) > self.janela_latch_amostras:
            self.amostras_pose.pop(0)

    def _verifica_gatilho(self):
        """Vai para TRAVANDO_ALVO quando a pose entra na zona de deteccao."""
        if not self._pose_3d_ativa():
            return
        z_cam = self.pose_3d.z + self.offset_garra_z_m
        if pose_no_gatilho(
            self.pose_3d.x, z_cam,
            self.zona_deteccao_min_m, self.zona_deteccao_max_m,
            self.tolerancia_lateral_latch_m,
        ):
            self._publica_cmd(0.0, 0.0)
            self._inicia_etapa('TRAVANDO_ALVO', self.tempo_estabilizacao_s)

    def ao_receber_comando(self, msg):
        """Trata PARAR, BUSCAR:SOL e BUSCAR:NUVEM em /controle/comando."""
        comando = msg.data.strip().upper()
        self.get_logger().info(
            f'Comando recebido em /controle/comando: {comando}'
        )
        if comando == 'PARAR':
            self._entra_em_parado()
        elif comando == 'BUSCAR:SOL':
            self._inicia_busca('SOL')
        elif comando == 'BUSCAR:NUVEM':
            self._inicia_busca('NUVEM')
        else:
            self.get_logger().warning(
                f'Comando desconhecido em /controle/comando: {comando}'
            )

    def _inicia_busca(self, classe):
        """Abre a garra, zera o alvo e vai para PROCURANDO."""
        self.classe_alvo = classe
        self._altera_modo('PROCURANDO')
        self._limpa_alvo()
        self.pose_3d = None
        self.aviso_bloqueio_emitido = False
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        self.ultima_deteccao_s = agora
        self._publica_servos(self.servo_garra_aberta_angulo)
        self._publica_status()
        self._publica_pronto(False)

    def _entra_em_parado(self):
        """Zera /cmd_vel e volta ao modo PARADO."""
        self._altera_modo('PARADO')
        self.classe_alvo = None
        self._limpa_alvo()
        self.pose_3d = None
        self._publica_cmd(0.0, 0.0)
        self._publica_status()
        self._publica_pronto(False)

    def ao_receber_deteccoes(self, msg):
        """Atualiza relógios, filtro, travamento e comando do alvo."""
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        if self.modo not in ESTADOS_COM_VISAO:
            return
        deteccoes = self._filtra_por_classe(msg.detections)
        if not deteccoes:
            self.registra_perda()
            return
        self.ultima_deteccao_s = agora
        det = max(deteccoes, key=self._score_deteccao)
        self._atualiza_filtro(det)
        self._atualiza_travamento()
        self.publica_comando()

    def _filtra_por_classe(self, deteccoes):
        """Mantem apenas deteccoes cujo class_id e a classe alvo."""
        resultado = []
        for d in deteccoes:
            if d.results and d.results[0].hypothesis.class_id == self.classe_alvo:
                resultado.append(d)
        return resultado

    def _score_deteccao(self, d):
        """Retorna o score da primeira hipotese de uma deteccao."""
        return d.results[0].hypothesis.score

    def _atualiza_filtro(self, det):
        """Atualiza cx e tamanho filtrados por EMA."""
        cx = det.bbox.center.position.x
        altura_segura = max(self.altura_imagem_px, 1.0)
        tamanho = det.bbox.size_y / altura_segura
        if self.cx_filtrado is None:
            self.cx_filtrado = cx
        else:
            self.cx_filtrado = self.alfa_ema * cx + \
                (1 - self.alfa_ema) * self.cx_filtrado
        if self.tamanho_filtrado is None:
            self.tamanho_filtrado = tamanho
        else:
            self.tamanho_filtrado = self.alfa_ema * tamanho + \
                (1 - self.alfa_ema) * self.tamanho_filtrado

    def _atualiza_travamento(self):
        """Conta deteccoes consecutivas e trava no alvo."""
        self.perdidas = 0
        self.consecutivas += 1
        if self.consecutivas >= self.deteccoes_para_travar:
            self.travado = True

    def registra_perda(self):
        """Conta perdas e solta o alvo apos o limite de perdas."""
        self.consecutivas = 0
        self.perdidas += 1
        if self.perdidas >= self.perdidos_para_soltar:
            self._solta_alvo()
        self.publica_comando()

    def _solta_alvo(self):
        """Limpa a trava e os valores filtrados do alvo."""
        self._limpa_alvo()

    def publica_comando(self):
        """Publica /cmd_vel de PROCURANDO ou APROXIMANDO e o status."""
        if self.travado:
            self._altera_modo('APROXIMANDO')
            linear_x, angular_z = self._comando_aproximando()
        else:
            self._altera_modo('PROCURANDO')
            self.amostras_pose = []
            linear_x = 0.0
            angular_z = self.vel_angular_busca_radps
        self._publica_cmd(linear_x, angular_z)
        self._publica_status()

    def _comando_aproximando(self):
        """Retorna (linear_x, angular_z): 3D pela pose ou alinhamento 2D parado."""
        if self._pose_3d_ativa():
            return comando_seguindo_3d(
                self.pose_3d.x, self.pose_3d.z,
                self.ganho_angular_3d, self.velocidade_linear,
            )
        # Fallback 2D: alinha pela caixa sem avancar, pois nao ha distancia.
        _, angular_z = comando_seguindo_2d(
            self.cx_filtrado,
            self.largura_imagem_px,
            self.ganho_angular,
            self.velocidade_linear,
        )
        return (0.0, angular_z)

    def ciclo_controle(self):
        """Executa os watchdogs de visão ou a etapa temporizada atual."""
        if self.modo in ESTADOS_COM_VISAO:
            self.verifica_seguranca()
        elif self.modo == 'TRAVANDO_ALVO':
            self._ciclo_travando()
        elif self.modo == 'CORRECAO_ANGULAR':
            self._ciclo_correcao()
        elif self.modo == 'AVANCO_CEGO':
            self._ciclo_avanco()
        elif self.modo == 'FECHANDO_GARRA':
            self._ciclo_fechando()

    def _inicia_etapa(self, modo, duracao_s):
        """Entra em uma etapa temporizada e publica o status."""
        self._altera_modo(modo)
        self.inicio_etapa_s = self._agora_s()
        self.duracao_etapa_s = max(0.0, duracao_s)
        self._publica_status()

    def _etapa_terminou(self):
        """Indica se a etapa temporizada atual chegou ao fim."""
        return self._agora_s() - self.inicio_etapa_s >= self.duracao_etapa_s

    def _ciclo_travando(self):
        """Mantém o robô parado e grava a mediana da pose ao fim da estabilização."""
        self._publica_cmd(0.0, 0.0)
        if not self._etapa_terminou():
            return
        if self.latch is None:
            self.latch = mediana_pose(self.amostras_pose)
            if self.latch is None:
                self.get_logger().warning('Trava sem amostras de pose: parando.')
                self._entra_em_parado()
                return
            self.get_logger().info(
                f'Alvo travado: x={self.latch[0]:.4f} m, z={self.latch[1]:.4f} m.'
            )
        if not self._velocidades_medidas():
            self._avisa_bloqueio()
            return
        self._inicia_correcao()

    def _avisa_bloqueio(self):
        """Avisa uma vez que o avanço cego está bloqueado."""
        if self.aviso_bloqueio_emitido:
            return
        self.aviso_bloqueio_emitido = True
        self.get_logger().warning(
            'Avanço cego bloqueado: velocidades efetivas <= 0.0; '
            'robô parado em TRAVANDO_ALVO.'
        )

    def _inicia_correcao(self):
        """Inicia o giro de correção ou pula direto para o avanço cego."""
        theta, tempo_s = calcula_correcao_angular(
            self.latch[0], self.latch[1],
            self.tolerancia_angular_lateral_m, self.vel_angular_efetiva_radps,
        )
        if tempo_s <= 0.0:
            self._inicia_avanco()
            return
        self.theta_correcao = theta
        self._inicia_etapa('CORRECAO_ANGULAR', tempo_s)
        self.get_logger().info(f'Correção angular: {theta:.4f} rad em {tempo_s:.2f} s.')
        self._publica_giro_correcao()

    def _ciclo_correcao(self):
        """Publica o giro de correção até o tempo calculado acabar."""
        if self._etapa_terminou():
            self._inicia_avanco()
            return
        self._publica_giro_correcao()

    def _publica_giro_correcao(self):
        """Publica o giro no sentido do alvo (esquerda > 0 no firmware)."""
        if self.theta_correcao > 0.0:
            self._publica_cmd(0.0, -self.vel_angular_correcao_cmd)
        else:
            self._publica_cmd(0.0, self.vel_angular_correcao_cmd)

    def _inicia_avanco(self):
        """Inicia o avanço cego em linha reta até o fundo da garra."""
        distancia_m, tempo_s = calcula_avanco_cego(
            self.latch[0], self.latch[1],
            self.margem_fundo_garra_m, self.vel_linear_efetiva_mps,
        )
        self._inicia_etapa('AVANCO_CEGO', tempo_s)
        self.get_logger().info(f'Avanço cego: {distancia_m:.4f} m em {tempo_s:.2f} s.')
        if tempo_s <= 0.0:
            self._inicia_fechamento()
            return
        self._publica_cmd(self.vel_avanco_cego_mps, 0.0)

    def _ciclo_avanco(self):
        """Publica o avanço em todo ciclo para não disparar o watchdog da ESP32."""
        if self._etapa_terminou():
            self._inicia_fechamento()
            return
        self._publica_cmd(self.vel_avanco_cego_mps, 0.0)

    def _inicia_fechamento(self):
        """Para o robô e fecha a garra."""
        self._publica_cmd(0.0, 0.0)
        self._inicia_etapa('FECHANDO_GARRA', self.tempo_fechamento_garra_s)
        self._publica_servos(self.servo_garra_fechada_angulo)

    def _ciclo_fechando(self):
        """Mantém o robô parado até a garra terminar de fechar."""
        self._publica_cmd(0.0, 0.0)
        if self._etapa_terminou():
            self._chega_no_alvo()

    def _chega_no_alvo(self):
        """Para o robo, avisa CHEGOU e volta ao modo PARADO."""
        self._publica_cmd(0.0, 0.0)
        self._altera_modo('CHEGOU')
        self._publica_status()
        self._publica_pronto(True)
        self._entra_em_parado()

    def verifica_seguranca(self):
        """Trata silêncio do sensor e perda temporizada do alvo antes da trava."""
        if self.modo not in ESTADOS_COM_VISAO:
            return
        agora = self._agora_s()
        sem_mensagem = agora - self.ultima_msg_visao_s
        if sem_mensagem > self.timeout_seguranca_s:
            self.get_logger().warning(
                'Silêncio do sensor de visão: parando por segurança.'
            )
            self._entra_em_parado()
            return
        if not self._acompanha_alvo():
            return
        sem_alvo = agora - self.ultima_deteccao_s
        if sem_alvo > self.timeout_deteccao_s:
            self._solta_alvo()
            self.get_logger().warning(
                'Perda do alvo por timeout: retornando para PROCURANDO.'
            )
            self._publica_cmd(0.0, 0.0)
            self._altera_modo('PROCURANDO')
            self._publica_status()

    def _acompanha_alvo(self):
        """Indica se existe uma trava ou filtro ativo do alvo."""
        return (
            self.modo == 'APROXIMANDO'
            or self.travado
            or self.cx_filtrado is not None
        )

    def _publica_cmd(self, linear_x, angular_z):
        """Publica /cmd_vel com os comandos limitados a -1.0..1.0."""
        cmd = Twist()
        cmd.linear.x = limita_unitario(linear_x)
        cmd.angular.z = limita_unitario(angular_z)
        self.pub_cmd.publish(cmd)

    def _publica_servos(self, angulo_garra):
        """Publica [braco_grande, garra, servo_sensor] em /esp32/servos."""
        msg = Int32MultiArray()
        msg.data = monta_servos(
            self.servo_braco_angulo, angulo_garra, self.servo_sensor_angulo
        )
        self.pub_servos.publish(msg)

    def _publica_status(self):
        """Publica o modo atual em /controle/status."""
        status = String()
        status.data = self.modo
        self.pub_status.publish(status)

    def _publica_pronto(self, valor):
        """Publica se a garra capturou o alvo."""
        pronto = Bool()
        pronto.data = valor
        self.pub_perto.publish(pronto)


def main(args=None):
    """Inicia o no e mantem o spin ate interrupcao."""
    rclpy.init(args=args)
    no = NoControlador()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
