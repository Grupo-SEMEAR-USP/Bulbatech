"""No ROS 2 que publica os quadros da camera em /camera/imagem."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2 as cv
from cv_bridge import CvBridge


class NoCamera(Node):
    """Captura quadros da camera e publica como sensor_msgs/Image."""

    def __init__(self):
        """Declara parametros, abre a camera e cria o publisher e o timer."""
        super().__init__("no_camera")
        self.declare_parameter("indice_camera", 0)
        self.declare_parameter("largura", 640)
        self.declare_parameter("altura", 480)
        self.declare_parameter("fps", 30.0)

        indice = (
            self.get_parameter("indice_camera").get_parameter_value().integer_value
        )
        largura = self.get_parameter("largura").get_parameter_value().integer_value
        altura = self.get_parameter("altura").get_parameter_value().integer_value
        fps = self.get_parameter("fps").get_parameter_value().double_value

        self.captura = cv.VideoCapture(indice)
        self.captura.set(cv.CAP_PROP_FRAME_WIDTH, largura)
        self.captura.set(cv.CAP_PROP_FRAME_HEIGHT, altura)

        if not self.captura.isOpened():
            self.get_logger().error(f"Nao foi possivel abrir a camera {indice}.")

        self.publisher = self.create_publisher(Image, '/camera/imagem', 1)
        self.timer = self.create_timer(1.0 / fps, self.publica)
        self.bridge = CvBridge()

    def publica(self):
        """Le um quadro da camera e publica em /camera/imagem."""
        ok, quadro = self.captura.read()
        if not ok:
            self.get_logger().warning("Falha ao ler quadro da câmera")
            return

        msg = self.bridge.cv2_to_imgmsg(quadro, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_frame'
        self.publisher.publish(msg)


def main(args=None):
    """Inicia o no da camera e libera a captura ao sair."""
    rclpy.init(args=args)
    no = NoCamera()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.captura.release()
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
