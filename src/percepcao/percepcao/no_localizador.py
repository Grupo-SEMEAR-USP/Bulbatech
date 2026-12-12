"""No ROS 2 que estima a pose 3D do alvo no referencial da garra."""

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2DArray


def seleciona_deteccao(deteccoes, classe_alvo):
    """Retorna a deteccao de maior score filtrada por classe_alvo (se definida)."""
    melhor = None
    melhor_score = None
    for d in deteccoes:
        if not d.results:
            continue
        hipotese = d.results[0].hypothesis
        if classe_alvo and hipotese.class_id != classe_alvo:
            continue
        if melhor is None or hipotese.score > melhor_score:
            melhor = d
            melhor_score = hipotese.score
    return melhor


def estima_pose_garra(
    cx_px, cy_px, size_x_px, size_y_px,
    lado_real_m, foco_px, centro_x_px, centro_y_px,
    offset_x_m=0.0, offset_y_m=0.0, offset_z_m=0.0,
):
    """Calcula (x, y, z) do alvo no referencial da garra; z_cam = z + offset_z_m."""
    lado_px = (size_x_px + size_y_px) / 2.0
    if lado_real_m <= 0.0 or foco_px <= 0.0 or lado_px <= 0.0:
        return None
    # Modelo pinhole: z = f * L / l; x e y por semelhanca de triangulos.
    z_cam = (foco_px * lado_real_m) / lado_px
    x_cam = ((cx_px - centro_x_px) * z_cam) / foco_px
    y_cam = ((cy_px - centro_y_px) * z_cam) / foco_px
    # Translacao do centro otico da camera para o centroide entre os dentes da garra.
    return (x_cam - offset_x_m, y_cam - offset_y_m, z_cam - offset_z_m)


def centro_efetivo_px(
    centro_x_px, centro_y_px, largura_real, altura_real,
    largura_base=640.0, altura_base=480.0,
):
    """Retorna o centro optico escalado para a resolucao real do quadro."""
    if largura_real <= 0.0 or altura_real <= 0.0:
        return (centro_x_px, centro_y_px)
    if largura_base <= 0.0 or altura_base <= 0.0:
        return (centro_x_px, centro_y_px)
    escala_x = largura_real / largura_base
    escala_y = altura_real / altura_base
    return (centro_x_px * escala_x, centro_y_px * escala_y)


class NoLocalizadorAlvo(Node):
    """Publica /alvo/pose e /alvo/visivel para a classe alvo ativa."""

    def __init__(self):
        """Declara parametros, publishers e assinaturas."""
        super().__init__('no_localizador')
        self._declara_parametros()
        self._le_parametros()
        self.largura_real_px = 0.0
        self.altura_real_px = 0.0
        self._registra_parametros()
        self._cria_comunicacao()

    def _declara_parametros(self):
        """Declara os parametros de calibracao e do alvo."""
        self.declare_parameter('lado_real_m', 0.03)
        self.declare_parameter('foco_px', 880.0)
        self.declare_parameter('centro_x_px', 320.0)
        self.declare_parameter('centro_y_px', 240.0)
        self.declare_parameter('classe_alvo_padrao', '')
        self.declare_parameter('offset_garra_x_m', 0.0689)
        self.declare_parameter('offset_garra_y_m', 0.0489)
        self.declare_parameter('offset_garra_z_m', 0.026)

    def _le_parametros(self):
        """Le os parametros declarados para atributos."""
        self.lado_real_m = self.get_parameter('lado_real_m').value
        self.foco_px = self.get_parameter('foco_px').value
        self.centro_x_px = self.get_parameter('centro_x_px').value
        self.centro_y_px = self.get_parameter('centro_y_px').value
        self.classe_alvo_padrao = self.get_parameter('classe_alvo_padrao').value
        self.offset_garra_x_m = self.get_parameter('offset_garra_x_m').value
        self.offset_garra_y_m = self.get_parameter('offset_garra_y_m').value
        self.offset_garra_z_m = self.get_parameter('offset_garra_z_m').value
        self.classe_alvo = self.classe_alvo_padrao

    def _registra_parametros(self):
        """Registra os parametros carregados e avisa sobre calibracao pendente."""
        self.get_logger().info(
            f'Localizador: lado_real_m={self.lado_real_m:.3f}, '
            f'foco_px={self.foco_px:.1f}, centro=({self.centro_x_px:.1f}, '
            f'{self.centro_y_px:.1f}), classe_padrao={self.classe_alvo_padrao!r}, '
            f'offsets_garra=({self.offset_garra_x_m:.4f}, '
            f'{self.offset_garra_y_m:.4f}, {self.offset_garra_z_m:.4f})'
        )
        if self.lado_real_m <= 0.0 or self.foco_px <= 0.0:
            self.get_logger().warning(
                'Pose 3D inativa: lado_real_m ou foco_px nao calibrados (<= 0.0); '
                '/alvo/pose nao sera publicado e o fallback 2D permanece ativo.'
            )

    def _cria_comunicacao(self):
        """Cria publicadores e assinaturas do no."""
        self.pub_pose = self.create_publisher(PoseStamped, '/alvo/pose', 1)
        self.pub_visivel = self.create_publisher(Bool, '/alvo/visivel', 1)
        self.assinatura = self.create_subscription(
            Detection2DArray, '/visao/deteccoes', self.ao_receber_deteccoes, 1
        )
        self.assinatura_comando = self.create_subscription(
            String, '/controle/comando', self.ao_receber_comando, 10
        )
        self.assinatura_imagem = self.create_subscription(
            Image, '/camera/imagem', self.ao_receber_imagem, 1
        )

    def ao_receber_imagem(self, msg):
        """Guarda a largura e a altura reais do quadro quando forem validas."""
        if msg.width > 0:
            self.largura_real_px = float(msg.width)
        if msg.height > 0:
            self.altura_real_px = float(msg.height)

    def ao_receber_comando(self, msg):
        """Atualiza a classe alvo com PARAR, BUSCAR:SOL e BUSCAR:NUVEM."""
        comando = msg.data.strip()
        if comando == 'PARAR':
            self.classe_alvo = self.classe_alvo_padrao
        elif comando == 'BUSCAR:SOL':
            self.classe_alvo = 'SOL'
        elif comando == 'BUSCAR:NUVEM':
            self.classe_alvo = 'NUVEM'

    def ao_receber_deteccoes(self, msg):
        """Publica a pose da deteccao da classe alvo ou marca o alvo como invisivel."""
        det = seleciona_deteccao(msg.detections, self.classe_alvo)
        if det is None:
            self._publica_visivel(False)
            return

        posicao = self._estima_posicao(det)
        if posicao is None:
            self._publica_visivel(False)
            return

        self._publica_visivel(True)
        self.pub_pose.publish(self._monta_pose(msg.header, posicao))

    def _estima_posicao(self, det):
        """Estima a posicao do alvo usando o centro optico da resolucao real."""
        centro_x, centro_y = centro_efetivo_px(
            self.centro_x_px, self.centro_y_px,
            self.largura_real_px, self.altura_real_px,
        )
        return estima_pose_garra(
            det.bbox.center.position.x, det.bbox.center.position.y,
            det.bbox.size_x, det.bbox.size_y,
            self.lado_real_m, self.foco_px, centro_x, centro_y,
            self.offset_garra_x_m, self.offset_garra_y_m, self.offset_garra_z_m,
        )

    def _monta_pose(self, cabecalho, posicao):
        """Monta a mensagem PoseStamped da posicao estimada."""
        pose = PoseStamped()
        pose.header = cabecalho
        pose.pose.position.x = float(posicao[0])
        pose.pose.position.y = float(posicao[1])
        pose.pose.position.z = float(posicao[2])
        pose.pose.orientation.w = 1.0
        return pose

    def _publica_visivel(self, valor):
        """Publica se o alvo foi localizado."""
        visivel = Bool()
        visivel.data = valor
        self.pub_visivel.publish(visivel)


def main(args=None):
    """Inicia o no localizador."""
    rclpy.init(args=args)
    no = NoLocalizadorAlvo()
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
