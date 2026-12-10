"""No controlador de percepcao: busca alvo e segue com controle proporcional."""

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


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


class NoControlador(Node):
    """Controla busca e seguimento de um alvo detectado pela visao."""

    def __init__(self):
        """Declara parâmetros e inicia o controlador."""
        super().__init__('no_controlador')
        self._declara_parametros()
        self._carrega_parametros()
        self._declara_parametros_3d()
        self._inicia_estado()
        self._cria_comunicacao()
        self._registra_parametros()

    def _declara_parametros(self):
        """Declara os parâmetros do controle 2D e dos timeouts."""
        self.declare_parameter('largura_imagem_px', 640.0)
        self.declare_parameter('altura_imagem_px', 480.0)
        self.declare_parameter('alfa_ema', 0.4)
        self.declare_parameter('deteccoes_para_travar', 3)
        self.declare_parameter('perdidos_para_soltar', 5)
        self.declare_parameter('ganho_angular', 1.0)
        self.declare_parameter('velocidade_linear', 0.1)
        self.declare_parameter('limiar_perto_liga', 0.18)
        self.declare_parameter('limiar_perto_desliga', 0.14)
        self.declare_parameter('vel_busca_angular', 0.35)
        self.declare_parameter('timeout_seguranca_s', 2.0)
        self.declare_parameter('timeout_deteccao_s', 2.0)

    def _cria_comunicacao(self):
        """Cria publicadores, assinaturas e timer de segurança."""
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 1)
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
        self.timer_seguranca = self.create_timer(0.2, self.verifica_seguranca)

    def _registra_parametros(self):
        """Registra os parâmetros efetivamente carregados."""
        mensagem = (
            f'Controle: resolucao={self.largura_imagem_px:.0f}x'
            f'{self.altura_imagem_px:.0f}, perto={self.limiar_perto_liga:.2f}/'
            f'{self.limiar_perto_desliga:.2f}, timeout_sensor='
            f'{self.timeout_seguranca_s:.1f}s, timeout_alvo='
            f'{self.timeout_deteccao_s:.1f}s, busca={self.vel_busca_angular:.2f}rad/s, '
            f'ema={self.alfa_ema:.2f}, trava={self.deteccoes_para_travar}, '
            f'perdas={self.perdidos_para_soltar}, ganho2d={self.ganho_angular:.2f}, '
            f'linear={self.velocidade_linear:.2f}, pose3d={self.usar_pose_3d}, '
            f'distancia3d={self.distancia_captura_m:.2f}, '
            f'ganho3d={self.ganho_angular_3d:.2f}, zona={self.zona_morta_x_m:.2f}'
        )
        self.get_logger().info(mensagem)
        if self.distancia_captura_m <= 0.0:
            self.get_logger().warning(
                'Captura 3D inativa: distancia_captura_m <= 0.0; '
                'fallback 2D permanece ativo.'
            )

    def _carrega_parametros(self):
        """Le todos os parametros declarados para atributos."""
        self.largura_imagem_px = self.get_parameter(
            'largura_imagem_px').get_parameter_value().double_value
        self.altura_imagem_px = self.get_parameter(
            'altura_imagem_px').get_parameter_value().double_value
        if self.largura_imagem_px <= 0.0:
            self.largura_imagem_px = 640.0
        if self.altura_imagem_px <= 0.0:
            self.altura_imagem_px = 480.0
        self.alfa_ema = self.get_parameter(
            'alfa_ema').get_parameter_value().double_value
        self.deteccoes_para_travar = self.get_parameter(
            'deteccoes_para_travar').get_parameter_value().integer_value
        self.perdidos_para_soltar = self.get_parameter(
            'perdidos_para_soltar').get_parameter_value().integer_value
        self.ganho_angular = self.get_parameter(
            'ganho_angular').get_parameter_value().double_value
        self.velocidade_linear = self.get_parameter(
            'velocidade_linear').get_parameter_value().double_value
        self.limiar_perto_liga = self.get_parameter(
            'limiar_perto_liga').get_parameter_value().double_value
        self.limiar_perto_desliga = self.get_parameter(
            'limiar_perto_desliga').get_parameter_value().double_value
        self.vel_busca_angular = self.get_parameter(
            'vel_busca_angular').get_parameter_value().double_value
        self.timeout_seguranca_s = self.get_parameter(
            'timeout_seguranca_s').get_parameter_value().double_value
        self.timeout_deteccao_s = self.get_parameter(
            'timeout_deteccao_s').get_parameter_value().double_value

    def _declara_parametros_3d(self):
        """Declara e le os parametros da navegacao 3D por /alvo/pose."""
        self.declare_parameter('usar_pose_3d', True)
        self.declare_parameter('distancia_captura_m', 0.0)
        self.declare_parameter('ganho_angular_3d', 1.0)
        self.declare_parameter('zona_morta_x_m', 0.0)
        self.usar_pose_3d = self.get_parameter(
            'usar_pose_3d').get_parameter_value().bool_value
        self.distancia_captura_m = self.get_parameter(
            'distancia_captura_m').get_parameter_value().double_value
        self.ganho_angular_3d = self.get_parameter(
            'ganho_angular_3d').get_parameter_value().double_value
        self.zona_morta_x_m = self.get_parameter(
            'zona_morta_x_m').get_parameter_value().double_value

    def _inicia_estado(self):
        """Zera o estado interno e inicia no modo PARADO."""
        self.cx_filtrado = None
        self.tamanho_filtrado = None
        self.consecutivas = 0
        self.perdidas = 0
        self.travado = False
        self.perto = False
        self.modo = None
        self._altera_modo('PARADO')
        self.classe_alvo = None
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        self.ultima_deteccao_s = agora
        self.pose_3d = None
        self.ultima_pose_s = 0.0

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
        """Guarda a ultima posicao do alvo relativa a garra vinda de /alvo/pose."""
        self.pose_3d = msg.pose.position
        self.ultima_pose_s = self._agora_s()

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
        """Inicia uma busca por uma classe e vai para PROCURANDO."""
        self.classe_alvo = classe
        self._altera_modo('PROCURANDO')
        self.travado = False
        self.perto = False
        self.cx_filtrado = None
        self.tamanho_filtrado = None
        self.consecutivas = 0
        self.perdidas = 0
        self.pose_3d = None
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        self.ultima_deteccao_s = agora
        self._publica_status()
        self._publica_pronto()

    def _entra_em_parado(self):
        """Zera /cmd_vel e volta ao modo PARADO."""
        self._altera_modo('PARADO')
        self.classe_alvo = None
        self.travado = False
        self.perto = False
        self.pose_3d = None
        self.pub_cmd.publish(Twist())
        self._publica_status()
        self._publica_pronto()

    def ao_receber_deteccoes(self, msg):
        """Atualiza relógios, filtro, travamento e comando do alvo."""
        agora = self._agora_s()
        self.ultima_msg_visao_s = agora
        if self.modo == 'PARADO':
            return
        deteccoes = self._filtra_por_classe(msg.detections)
        if not deteccoes:
            self.registra_perda()
            return
        self.ultima_deteccao_s = agora
        det = max(deteccoes, key=self._score_deteccao)
        self._atualiza_filtro(det)
        self._atualiza_travamento()
        self._atualiza_perto()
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

    def _atualiza_perto(self):
        """Marca se o alvo esta perto pela pose 3D ou pela histerese 2D."""
        if self._pose_3d_ativa() and self.distancia_captura_m > 0.0:
            self.perto = self._perto_por_pose_3d()
            return
        if self.tamanho_filtrado > self.limiar_perto_liga:
            self.perto = True
        elif self.tamanho_filtrado < self.limiar_perto_desliga:
            self.perto = False

    def _perto_por_pose_3d(self):
        """Indica se o alvo esta na distancia de captura e alinhado com a garra."""
        if self.pose_3d.z > self.distancia_captura_m:
            return False
        if self.zona_morta_x_m > 0.0:
            return abs(self.pose_3d.x) <= self.zona_morta_x_m
        return True

    def registra_perda(self):
        """Conta perdas e solta o alvo apos o limite de perdas."""
        self.consecutivas = 0
        self.perdidas += 1
        if self.perdidas >= self.perdidos_para_soltar:
            self._solta_alvo()
        self.publica_comando()

    def _solta_alvo(self):
        """Limpa a trava e os valores filtrados do alvo."""
        self.travado = False
        self.perto = False
        self.cx_filtrado = None
        self.tamanho_filtrado = None
        self.consecutivas = 0
        self.perdidas = 0

    def publica_comando(self):
        """Publica /cmd_vel conforme o modo e atualiza status/pronto."""
        if self.perto and self.travado:
            self._chega_no_alvo()
            return
        cmd = Twist()
        if self.travado:
            self._altera_modo('SEGUINDO')
            cmd = self._comando_seguindo()
        else:
            self._altera_modo('PROCURANDO')
            cmd.angular.z = self.vel_busca_angular
        self.pub_cmd.publish(cmd)
        self._publica_status()
        self._publica_pronto()

    def _comando_seguindo(self):
        """Monta o Twist com controle proporcional angular e avanco linear (3D ou 2D)."""
        cmd = Twist()
        if self._pose_3d_ativa():
            linear_x, angular_z = comando_seguindo_3d(
                self.pose_3d.x, self.pose_3d.z, self.ganho_angular_3d,
                self.velocidade_linear, self.zona_morta_x_m)
            cmd.linear.x = linear_x
            cmd.angular.z = angular_z
            return cmd
        linear_x, angular_z = comando_seguindo_2d(
            self.cx_filtrado,
            self.largura_imagem_px,
            self.ganho_angular,
            self.velocidade_linear,
        )
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        return cmd

    def _chega_no_alvo(self):
        """Para o robo, avisa CHEGOU e volta ao modo PARADO."""
        self.pub_cmd.publish(Twist())
        self._altera_modo('CHEGOU')
        self._publica_status()
        self._publica_pronto()
        self._entra_em_parado()

    def verifica_seguranca(self):
        """Trata silêncio do sensor e perda temporizada do alvo."""
        if self.modo not in ('PROCURANDO', 'SEGUINDO'):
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
            self.publica_comando()

    def _acompanha_alvo(self):
        """Indica se existe uma trava ou filtro ativo do alvo."""
        return (
            self.modo == 'SEGUINDO'
            or self.travado
            or self.cx_filtrado is not None
        )

    def _publica_status(self):
        """Publica o modo atual em /controle/status."""
        status = String()
        status.data = self.modo
        self.pub_status.publish(status)

    def _publica_pronto(self):
        """Publica se o alvo esta travado e perto."""
        pronto = Bool()
        pronto.data = self.travado and self.perto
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
