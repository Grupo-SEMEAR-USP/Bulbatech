"""Publica detecções visuais válidas usando o detector YOLOv5."""

import os

from cv_bridge import CvBridge
from percepcao.visao_tools import resolve_path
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
    """Retorna se uma caixa passa pelo filtro geométrico."""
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
    """Publica detecções filtradas em ``/visao/deteccoes``."""

    def __init__(self):
        """Declara parâmetros e inicia o detector."""
        super().__init__('no_detector')
        self.bridge = CvBridge()
        self._declara_parametros()
        parametros = self._carrega_parametros()
        self._registra_parametros()
        self._cria_detector(*parametros)
        self._cria_comunicacao()

    def _declara_parametros(self):
        """Declara os parâmetros do detector e do filtro."""
        self.declare_parameter('caminho_repo', '')
        self.declare_parameter('caminho_pesos', 'weights/best.pt')
        self.declare_parameter('confianca_minima', 0.60)
        self.declare_parameter('iou_minimo', 0.45)
        self.declare_parameter('classes_aceitas', ['NUVEM', 'SOL'])
        self.declare_parameter('aspect_ratio_min', 0.60)
        self.declare_parameter('aspect_ratio_max', 1.65)
        self.declare_parameter('area_min_norm', 0.0004)
        self.declare_parameter('y_min_norm', 0.05)
        self.declare_parameter('intervalo_log_s', 2.0)

    def _valor_parametro(self, nome):
        """Retorna o valor ROS 2 de um parâmetro."""
        return self.get_parameter(nome).get_parameter_value()

    def _carrega_parametros(self):
        """Carrega os parâmetros usados pelo detector."""
        caminho_repo = self._valor_parametro('caminho_repo').string_value
        caminho_pesos = self._valor_parametro('caminho_pesos').string_value
        repo_bruto = caminho_repo or os.environ.get('YOLOV5_REPO', '~/yolov5')
        self.caminho_repo = resolve_path(repo_bruto)
        self.caminho_pesos = resolve_path(caminho_pesos)
        self.confianca_minima = self._valor_parametro('confianca_minima').double_value
        self.iou_minimo = self._valor_parametro('iou_minimo').double_value
        classes = self._valor_parametro('classes_aceitas').string_array_value
        self.classes_aceitas = list(classes)
        self.aspect_ratio_min = self._valor_parametro('aspect_ratio_min').double_value
        self.aspect_ratio_max = self._valor_parametro('aspect_ratio_max').double_value
        self.area_min_norm = self._valor_parametro('area_min_norm').double_value
        self.y_min_norm = self._valor_parametro('y_min_norm').double_value
        self.intervalo_log_s = self._valor_parametro('intervalo_log_s').double_value
        return (
            self.caminho_repo,
            self.caminho_pesos,
            self.confianca_minima,
            self.iou_minimo,
            self.classes_aceitas,
        )

    def _registra_parametros(self):
        """Registra os parâmetros efetivamente carregados."""
        mensagem = (
            f'Detector: repo={self.caminho_repo}, pesos={self.caminho_pesos}, '
            f'confianca={self.confianca_minima:.2f}, IoU={self.iou_minimo:.2f}, '
            f'classes={self.classes_aceitas}, '
            f'proporcao={self.aspect_ratio_min:.2f}-{self.aspect_ratio_max:.2f}, '
            f'area={self.area_min_norm:.4f}, y_min={self.y_min_norm:.2f}, '
            f'intervalo_log={self.intervalo_log_s:.1f}s'
        )
        self.get_logger().info(mensagem)

    def _cria_detector(
        self,
        caminho_repo,
        caminho_pesos,
        confianca_minima,
        iou_minimo,
        classes_aceitas,
    ):
        """Cria o detector YOLOv5."""
        from percepcao.detector_yolo import DetectorYolo

        self.detector = DetectorYolo(
            caminho_repo,
            caminho_pesos,
            confianca_minima,
            iou_minimo,
            classes_aceitas,
        )

    def _cria_comunicacao(self):
        """Cria o publicador e a assinatura do nó."""
        self.publicador = self.create_publisher(
            Detection2DArray, '/visao/deteccoes', 1
        )
        self.assinatura = self.create_subscription(
            Image, '/camera/imagem', self.ao_receber_quadro, 1
        )

    def ao_receber_quadro(self, msg):
        """Processa um quadro e publica as detecções válidas."""
        quadro = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        altura_img, largura_img = quadro.shape[:2]
        deteccoes = self.detector.detecta(quadro)
        validas, descartadas = self._filtra_deteccoes(
            deteccoes, largura_img, altura_img
        )

        saida = Detection2DArray()
        saida.header = msg.header
        for dados in validas:
            saida.detections.append(self._monta_deteccao(dados))
        self.publicador.publish(saida)
        self._registra_resultado(validas, descartadas)

    def _filtra_deteccoes(self, deteccoes, largura_img, altura_img):
        """Separa as detecções válidas e conta descartes."""
        validas = []
        descartadas = 0
        for dados in deteccoes:
            x_min, y_min, x_max, y_max, _, _ = dados
            valida = deteccao_valida(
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
            )
            if valida:
                validas.append(dados)
            else:
                descartadas += 1
        return validas, descartadas

    def _monta_deteccao(self, dados):
        """Monta uma mensagem para uma detecção válida."""
        x_min, y_min, x_max, y_max, confianca, nome = dados
        deteccao = Detection2D()
        deteccao.bbox.center.position.x = (x_max + x_min) / 2
        deteccao.bbox.center.position.y = (y_max + y_min) / 2
        deteccao.bbox.center.theta = 0.0
        deteccao.bbox.size_x = abs(x_max - x_min)
        deteccao.bbox.size_y = abs(y_max - y_min)

        hipotese = ObjectHypothesisWithPose()
        hipotese.hypothesis.class_id = nome
        hipotese.hypothesis.score = confianca
        deteccao.results.append(hipotese)
        return deteccao

    def _registra_resultado(self, validas, descartadas):
        """Registra o resumo das detecções com limite de frequência."""
        if validas:
            melhor = validas[0]
            for deteccao in validas[1:]:
                if deteccao[4] > melhor[4]:
                    melhor = deteccao
            mensagem = (
                f'{len(validas)} detecções válidas publicadas; '
                f'melhor: {melhor[5]} ({melhor[4]:.2f})'
            )
        else:
            mensagem = '0 detecções válidas publicadas; melhor: nenhuma'

        self.get_logger().info(
            mensagem, throttle_duration_sec=self.intervalo_log_s
        )
        if descartadas > 0:
            self.get_logger().warning(
                f'{descartadas} caixas brutas descartadas pelo filtro geométrico',
                throttle_duration_sec=self.intervalo_log_s,
            )


def main(args=None):
    """Inicia o nó detector e encerra o ROS 2 ao sair."""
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
