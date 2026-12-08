"""Testa o aviso sobre a resolução real da câmera."""

import cv2 as cv
from percepcao.no_camera import NoCamera


class CapturaFalsa:
    """Simula a leitura da resolução entregue pela câmera."""

    def __init__(self, largura, altura):
        """Guarda a largura e a altura simuladas."""
        self.largura = largura
        self.altura = altura

    def get(self, propriedade):
        """Retorna a dimensão pedida pelo OpenCV."""
        if propriedade == cv.CAP_PROP_FRAME_WIDTH:
            return self.largura
        return self.altura


class LoggerFalso:
    """Guarda os logs feitos durante o teste."""

    def __init__(self):
        """Inicia as listas de logs vazias."""
        self.infos = []
        self.avisos = []

    def info(self, mensagem):
        """Guarda um log informativo."""
        self.infos.append(mensagem)

    def warning(self, mensagem):
        """Guarda um aviso."""
        self.avisos.append(mensagem)


class CameraFalsa:
    """Fornece captura e logger ao método testado."""

    def __init__(self, largura, altura):
        """Monta a câmera falsa com a resolução pedida."""
        self.captura = CapturaFalsa(largura, altura)
        self.logger = LoggerFalso()

    def get_logger(self):
        """Retorna o logger falso."""
        return self.logger


def test_resolucao_float_igual_nao_gera_aviso():
    """Aceita valores float iguais aos inteiros configurados."""
    camera = CameraFalsa(640.0, 480.0)

    NoCamera._registra_resolucao(camera, 640, 480)

    assert camera.logger.infos == [
        'Resolução configurada: 640x480; real: 640x480.'
    ]
    assert camera.logger.avisos == []


def test_altura_real_diferente_gera_aviso():
    """Avisa quando a altura real muda a proporção do quadro."""
    camera = CameraFalsa(640.0, 360.0)

    NoCamera._registra_resolucao(camera, 640, 480)

    assert camera.logger.infos == []
    assert camera.logger.avisos == [
        'Resolução configurada: 640x480; real: 640x360.'
    ]
