"""
Nó ROS 2 de detecção visual.

Lê quadros de ``/camera/imagem``, roda o detector YOLOv5 e publica as
detecções válidas em ``/visao/deteccoes``. Um filtro geométrico de
pós-detecção descarta caixas com proporção, área ou posição vertical
fora dos limites esperados para os alvos ``NUVEM`` e ``SOL``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)


def deteccao_valida(
    x_min,
    y_min,
    x_max,
    y_max,
    largura_img,
    altura_img,
    aspect_ratio_min,
    aspect_ratio_max,
    area_min_norm,
    y_min_norm,
):
    """
    Decide se uma caixa delimitadora passa no filtro geométrico.

    Recebe a caixa em pixels (``xyxy``) e as dimensões do quadro e
    retorna ``True`` apenas quando a detecção respeita todos os limites:
    proporção largura/altura entre ``aspect_ratio_min`` e
    ``aspect_ratio_max``, área normalizada (fração do quadro) de no
    mínimo ``area_min_norm`` e borda superior abaixo de ``y_min_norm``.
    Caixas com largura, altura ou dimensões do quadro não positivas são
    sempre rejeitadas.

    :param x_min: Coordenada X da borda esquerda, em pixels.
    :param y_min: Coordenada Y da borda superior, em pixels.
    :param x_max: Coordenada X da borda direita, em pixels.
    :param y_max: Coordenada Y da borda inferior, em pixels.
    :param largura_img: Largura do quadro, em pixels.
    :param altura_img: Altura do quadro, em pixels.
    :param aspect_ratio_min: Proporção largura/altura mínima aceita.
    :param aspect_ratio_max: Proporção largura/altura máxima aceita.
    :param area_min_norm: Área mínima como fração da área do quadro.
    :param y_min_norm: Borda superior mínima como fração da altura.
    :returns: ``True`` se a detecção for válida, ``False`` caso contrário.
    """
    largura = x_max - x_min
    altura = y_max - y_min
    if largura <= 0 or altura <= 0:
        return False
    if largura_img <= 0 or altura_img <= 0:
        return False

    proporcao = largura / altura
    if proporcao < aspect_ratio_min or proporcao > aspect_ratio_max:
        return False

    area_norm = (largura * altura) / (largura_img * altura_img)
    if area_norm < area_min_norm:
        return False

    borda_superior_norm = y_min / altura_img
    if borda_superior_norm < y_min_norm:
        return False

    return True


class NoDetector(Node):
    """
    Nó que publica detecções visuais filtradas em ``/visao/deteccoes``.

    Declara os parâmetros do detector YOLOv5 e do filtro geométrico de
    pós-detecção, instancia o :class:`DetectorYolo` e, a cada quadro
    recebido, publica somente as caixas que passam em
    :func:`deteccao_valida`.
    """

    def __init__(self):
        """Declara parâmetros, cria o detector e os tópicos do nó."""
        super().__init__('no_detector')
        self.bridge = CvBridge()
        pkg_share = get_package_share_directory('percepcao')
        pesos_padrao = os.path.join(pkg_share, 'weights', 'best.pt')
        repo_padrao = os.environ.get(
            'YOLOV5_REPO', os.path.expanduser('~/yolov5')
        )

        self.declare_parameter('caminho_repo', repo_padrao)
        self.declare_parameter('caminho_pesos', pesos_padrao)
        self.declare_parameter('confianca_minima', 0.60)
        self.declare_parameter('iou_minimo', 0.45)
        self.declare_parameter('classes_aceitas', ['NUVEM', 'SOL'])
        self.declare_parameter('aspect_ratio_min', 0.60)
        self.declare_parameter('aspect_ratio_max', 1.65)
        self.declare_parameter('area_min_norm', 0.0004)
        self.declare_parameter('y_min_norm', 0.20)

        caminho_repo = (
            self.get_parameter('caminho_repo')
            .get_parameter_value()
            .string_value
        )
        caminho_pesos = (
            self.get_parameter('caminho_pesos')
            .get_parameter_value()
            .string_value
        )
        confianca_minima = (
            self.get_parameter('confianca_minima')
            .get_parameter_value()
            .double_value
        )
        iou_minimo = (
            self.get_parameter('iou_minimo')
            .get_parameter_value()
            .double_value
        )
        classes_aceitas = (
            self.get_parameter('classes_aceitas')
            .get_parameter_value()
            .string_array_value
        )

        self.aspect_ratio_min = (
            self.get_parameter('aspect_ratio_min')
            .get_parameter_value()
            .double_value
        )
        self.aspect_ratio_max = (
            self.get_parameter('aspect_ratio_max')
            .get_parameter_value()
            .double_value
        )
        self.area_min_norm = (
            self.get_parameter('area_min_norm')
            .get_parameter_value()
            .double_value
        )
        self.y_min_norm = (
            self.get_parameter('y_min_norm')
            .get_parameter_value()
            .double_value
        )

        from percepcao.detector_yolo import DetectorYolo

        self.detector = DetectorYolo(
            caminho_repo,
            caminho_pesos,
            confianca_minima,
            iou_minimo,
            classes_aceitas,
        )

        self.publicador = self.create_publisher(
            Detection2DArray, '/visao/deteccoes', 1
        )
        self.assinatura = self.create_subscription(
            Image, '/camera/imagem', self.ao_receber_quadro, 1
        )

    def ao_receber_quadro(self, msg):
        """
        Processa um quadro e publica as detecções válidas.

        Converte a imagem para OpenCV, roda o detector e monta uma
        mensagem :class:`Detection2DArray` apenas com as caixas aprovadas
        pelo filtro geométrico de pós-detecção.

        :param msg: Mensagem de imagem recebida em ``/camera/imagem``.
        """
        quadro = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        altura_img, largura_img = quadro.shape[:2]
        deteccoes = self.detector.detecta(quadro)

        saida = Detection2DArray()
        saida.header = msg.header
        for x_min, y_min, x_max, y_max, confianca, nome in deteccoes:
            if not deteccao_valida(
                x_min,
                y_min,
                x_max,
                y_max,
                largura_img,
                altura_img,
                self.aspect_ratio_min,
                self.aspect_ratio_max,
                self.area_min_norm,
                self.y_min_norm,
            ):
                continue

            det = Detection2D()
            det.bbox.center.position.x = (x_max + x_min) / 2
            det.bbox.center.position.y = (y_max + y_min) / 2
            det.bbox.center.theta = 0.0
            det.bbox.size_x = abs(x_max - x_min)
            det.bbox.size_y = abs(y_max - y_min)

            hipotese = ObjectHypothesisWithPose()
            hipotese.hypothesis.class_id = nome
            hipotese.hypothesis.score = confianca

            det.results.append(hipotese)
            saida.detections.append(det)

        self.publicador.publish(saida)


def main(args=None):
    """
    Inicializa o ROS 2, roda o :class:`NoDetector` e encerra ao sair.

    :param args: Argumentos de linha de comando repassados ao ``rclpy``.
    """
    rclpy.init(args=args)
    no = NoDetector()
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
