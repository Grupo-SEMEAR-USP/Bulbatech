"""No ROS 2 que estima a pose 3D do alvo no referencial da garra."""

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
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
    """Calcula (x, y, z) em metros do alvo no referencial da garra."""
    lado_px = (size_x_px + size_y_px) / 2.0
    if lado_real_m <= 0.0 or foco_px <= 0.0 or lado_px <= 0.0:
        return None
    # Modelo pinhole: z = f * L / l; x e y por semelhanca de triangulos.
    z_cam = (foco_px * lado_real_m) / lado_px
    x_cam = ((cx_px - centro_x_px) * z_cam) / foco_px
    y_cam = ((cy_px - centro_y_px) * z_cam) / foco_px
    # Translacao do centro otico da camera para o centroide entre os dentes da garra.
    return (x_cam - offset_x_m, y_cam - offset_y_m, z_cam - offset_z_m)


class NoLocalizadorAlvo(Node):
    """Publica /alvo/pose e /alvo/visivel para a classe alvo ativa."""

    def __init__(self):
        """Declara parametros, publishers e assinaturas."""
        super().__init__('no_localizador_alvo')
        self.declare_parameter('lado_real_m', 0.0)
        self.declare_parameter('foco_px', 0.0)
        self.declare_parameter('centro_x_px', 320.0)
        self.declare_parameter('centro_y_px', 240.0)
        self.declare_parameter('classe_alvo_padrao', '')
        self.declare_parameter('offset_x_m', 0.0)
        self.declare_parameter('offset_y_m', 0.0)
        self.declare_parameter('offset_z_m', 0.0)
        self._le_parametros()

        if self.lado_real_m <= 0.0 or self.foco_px <= 0.0:
            self.get_logger().warning(
                'lado_real_m ou foco_px não calibrados (<= 0.0); /alvo/pose não será publicado.'
            )

        self.pub_pose = self.create_publisher(PoseStamped, '/alvo/pose', 1)
        self.pub_visivel = self.create_publisher(Bool, '/alvo/visivel', 1)
        self.assinatura = self.create_subscription(
            Detection2DArray, '/visao/deteccoes', self.ao_receber_deteccoes, 1
        )
        self.assinatura_comando = self.create_subscription(
            String, '/controle/comando', self.ao_receber_comando, 10
        )

    def _le_parametros(self):
        self.lado_real_m = self.get_parameter('lado_real_m').value
        self.foco_px = self.get_parameter('foco_px').value
        self.centro_x_px = self.get_parameter('centro_x_px').value
        self.centro_y_px = self.get_parameter('centro_y_px').value
        self.classe_alvo_padrao = self.get_parameter('classe_alvo_padrao').value
        self.offset_x_m = self.get_parameter('offset_x_m').value
        self.offset_y_m = self.get_parameter('offset_y_m').value
        self.offset_z_m = self.get_parameter('offset_z_m').value
        self.classe_alvo = self.classe_alvo_padrao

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

        posicao = estima_pose_garra(
            det.bbox.center.position.x, det.bbox.center.position.y,
            det.bbox.size_x, det.bbox.size_y,
            self.lado_real_m, self.foco_px, self.centro_x_px, self.centro_y_px,
            self.offset_x_m, self.offset_y_m, self.offset_z_m,
        )
        if posicao is None:
            self._publica_visivel(False)
            return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = float(posicao[0])
        pose.pose.position.y = float(posicao[1])
        pose.pose.position.z = float(posicao[2])
        pose.pose.orientation.w = 1.0

        self._publica_visivel(True)
        self.pub_pose.publish(pose)

    def _publica_visivel(self, valor):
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
