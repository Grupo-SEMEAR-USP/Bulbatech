"""Testa os novos logs dos nós detector e controlador."""

from percepcao.no_controlador import NoControlador
from percepcao.no_detector import NoDetector


class LoggerFalso:
    """Guarda logs informativos e avisos."""

    def __init__(self):
        """Inicia as listas de logs vazias."""
        self.infos = []
        self.avisos = []

    def info(self, mensagem, **opcoes):
        """Guarda um log informativo e suas opções."""
        self.infos.append((mensagem, opcoes))

    def warning(self, mensagem, **opcoes):
        """Guarda um aviso e suas opções."""
        self.avisos.append((mensagem, opcoes))


class NoFalso:
    """Fornece o logger aos métodos testados."""

    def __init__(self, modo='PARADO'):
        """Inicia o nó falso no modo informado."""
        self.logger = LoggerFalso()
        self.intervalo_log_s = 2.0
        self.modo = modo

    def get_logger(self):
        """Retorna o logger falso."""
        return self.logger


class ControladorComandoFalso(NoFalso):
    """Guarda o comando tratado pelo controlador."""

    def __init__(self):
        """Inicia sem comando tratado."""
        super().__init__()
        self.comando_tratado = None

    def _entra_em_parado(self):
        """Guarda o comando PARAR."""
        self.comando_tratado = 'PARAR'

    def _inicia_busca(self, classe):
        """Guarda a classe buscada."""
        self.comando_tratado = f'BUSCAR:{classe}'


class MensagemFalsa:
    """Simula uma mensagem String do ROS 2."""

    def __init__(self, texto):
        """Guarda o texto da mensagem."""
        self.data = texto


def test_detector_registra_melhor_deteccao_e_descartes():
    """Registra quantidade, melhor detecção e descartes com throttle."""
    no = NoFalso()
    validas = [
        (0, 0, 10, 10, 0.75, 'SOL'),
        (0, 0, 20, 20, 0.92, 'NUVEM'),
    ]

    NoDetector._registra_resultado(no, validas, 3)

    throttle = {'throttle_duration_sec': 2.0}
    assert no.logger.infos == [
        ('2 detecções válidas publicadas; melhor: NUVEM (0.92)', throttle)
    ]
    assert no.logger.avisos == [
        ('3 caixas brutas descartadas pelo filtro geométrico', throttle)
    ]


def test_controlador_registra_todas_as_transicoes():
    """Registra cada estado novo sem repetir o estado atual."""
    no = NoFalso()

    for modo in ['PROCURANDO', 'SEGUINDO', 'CHEGOU', 'PARADO', 'PARADO']:
        NoControlador._altera_modo(no, modo)

    mensagens = [mensagem for mensagem, _ in no.logger.infos]
    assert mensagens == [
        'Transição de estado: PARADO -> PROCURANDO',
        'Transição de estado: PROCURANDO -> SEGUINDO',
        'Transição de estado: SEGUINDO -> CHEGOU',
        'Transição de estado: CHEGOU -> PARADO',
    ]


def test_controlador_registra_comando_recebido():
    """Registra o comando normalizado antes de tratá-lo."""
    no = ControladorComandoFalso()
    mensagem = MensagemFalsa(' buscar:sol ')

    NoControlador.ao_receber_comando(no, mensagem)

    assert no.logger.infos == [
        ('Comando recebido em /controle/comando: BUSCAR:SOL', {})
    ]
    assert no.comando_tratado == 'BUSCAR:SOL'
