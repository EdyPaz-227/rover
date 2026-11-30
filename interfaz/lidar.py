"""Pestaña lidar: escaneo 2D del TF-Luna (espejo fijo), ajuste del 0 de la torreta y esquive autónomo.
Flujo L (también enciende el stepper). El rover barre ±LIDAR_BARRIDO al frente (ida y vuelta)."""
import time

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets

from calibrar_chi import PERIODO_V
from interfaz.motores import de_config

ESCALA_MAX_CM = 400   # rango inicial de la vista


def xy(pts):
    """[(ángulo°, dist cm)] -> x, y [cm]. x = frente del rover, y = izquierda."""
    if not pts:
        return np.empty(0), np.empty(0)
    a = np.array(pts, float)
    r = np.radians(a[:, 0])
    return a[:, 1] * np.cos(r), a[:, 1] * np.sin(r)


class Barrido:
    """Junta puntos y separa pasadas: cuando el ángulo cambia de sentido (barrido de ida y vuelta)
    o da la vuelta (+180 -> -180, vuelta completa)."""

    def __init__(self):
        self.actual, self.anterior = [], []
        self.ang_ant = None
        self.sentido = 0
        self.vueltas = 0

    def _nueva(self):
        self.anterior, self.actual = self.actual, []
        self.vueltas += 1

    def meter(self, ang, dist):
        if self.ang_ant is not None:
            d = ang - self.ang_ant
            if d < -180 or d > 180:                 # dio la vuelta
                self._nueva()
            elif d:
                s = 1 if d > 0 else -1
                if self.sentido and s != self.sentido:
                    self._nueva()
                self.sentido = s
        self.ang_ant = ang
        self.actual.append((ang, dist))


class Lidar(QtWidgets.QWidget):
    TITULO = "Lidar / esquive"
    FLUJO = "L"

    def __init__(self, enlace):
        super().__init__()
        self.enlace = enlace
        self.barrido = Barrido()
        self.n, self.t0, self.tasa = 0, time.time(), 0.0
        self.nuevo = False

        info = QtWidgets.QLabel("Al abrir esta pestaña el stepper arranca (rampa de 1 s); al salir se estaciona en 0 "
                                "y se apaga. X = frente (línea verde), arriba = izquierda. Si un objeto a la izquierda "
                                "sale abajo, cambia DIR_LIDAR en config.h.")
        info.setWordWrap(True)
        self.estado = QtWidgets.QLabel("sin datos")
        self.estado.setStyleSheet("font-size:16px;font-weight:bold")

        # --- torreta: poner el 0 a mano ---
        caja_t = QtWidgets.QGroupBox("Torreta: poner el 0 (frente)")
        self.pasos = QtWidgets.QSpinBox(minimum=1, maximum=100, value=5, suffix=" pulsos")
        b_izq = QtWidgets.QPushButton("◀ Izquierda")
        b_der = QtWidgets.QPushButton("Derecha ▶")
        b_cero = QtWidgets.QPushButton("Fijar 0 aquí")
        b_seguir = QtWidgets.QPushButton("Reanudar barrido")
        b_izq.clicked.connect(lambda: self.enlace.enviar(f"J {self.pasos.value()}"))
        b_der.clicked.connect(lambda: self.enlace.enviar(f"J {-self.pasos.value()}"))
        b_cero.clicked.connect(lambda: self.enlace.enviar("Z"))
        b_seguir.clicked.connect(lambda: self.enlace.enviar("J"))
        for b in (b_izq, b_der):
            b.setToolTip("Pausa el barrido y mueve la torreta (el Luna sigue midiendo en ese ángulo)")
        lt = QtWidgets.QHBoxLayout(caja_t)
        for w in (self.pasos, b_izq, b_der, b_cero, b_seguir):
            lt.addWidget(w)

        # --- autonomía ---
        caja_e = QtWidgets.QGroupBox("Autonomía (A)")
        self.esq = QtWidgets.QCheckBox("Activo: avanza manteniendo el rumbo y esquiva")
        self.esq.setToolTip("Manda 'A <pwm>' cada PERIODO_V. Lo ves y lo controlas desde la PC: puedes cambiar de"
                            " pestaña sin que se detenga; Esc, quitar la casilla o un mando manual lo paran.\n"
                            "Al activarlo mide el bias 1 s: el rover debe estar quieto.\n"
                            "Parámetros ESQ_*, AUTO_*, MOV_* en config.h. Mensajes '# auto:' en la bitácora.")
        self.esq.toggled.connect(lambda on: None if on else self.enlace.enviar("S"))
        self.completo = QtWidgets.QCheckBox("Completamente autónomo (sigue aunque se pierda el enlace)")
        self.completo.setToolTip("Sin marcar = supervisado: si el rover deja de oír a la PC 1 s, para.\n"
                                 "Marcada = 'A <pwm> 1': sigue solo sin PC. El botón BOOT del rover arranca así.\n"
                                 "Se puede cambiar con el rover andando. Esc o cerrar el panel lo siguen parando.")
        self.esq_pwm = QtWidgets.QSpinBox(minimum=0, maximum=255, value=200)
        le = QtWidgets.QHBoxLayout(caja_e)
        le.addWidget(self.esq)
        le.addWidget(QtWidgets.QLabel("PWM"))
        le.addWidget(self.esq_pwm)
        le.addWidget(self.completo)
        le.addStretch(1)
        self.latido = QtCore.QTimer(self, interval=int(PERIODO_V * 1000), timeout=self._latido)
        self.latido.start()

        # --- gráfica ---
        self.plot = pg.PlotWidget(title="Escaneo 2D [cm]  (gris = pasada anterior, rojo = actual, "
                                        "azul = pasillo del esquive)")
        self.plot.setAspectLocked(True)
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setRange(xRange=(-50, ESCALA_MAX_CM), yRange=(-ESCALA_MAX_CM / 2, ESCALA_MAX_CM / 2))
        for r in (100, 200, 400, 800):
            c = QtWidgets.QGraphicsEllipseItem(-r, -r, 2 * r, 2 * r)
            c.setPen(pg.mkPen("#bbb", style=QtCore.Qt.DotLine))
            self.plot.addItem(c)
        self.plot.plot([0, 30], [0, 0], pen=pg.mkPen("#2ca02c", width=3))
        try:   # pasillo: ancho del rover + margen, largo ESQ_DIST (zona roja hasta ESQ_PARO)
            w = (de_config("B_DEL") / 2 + de_config("ESQ_MARGEN")) * 100
            lx, px = de_config("ESQ_DIST") * 100, de_config("ESQ_PARO") * 100
            self.plot.plot([0, lx, lx, 0], [w, w, -w, -w], pen=pg.mkPen("#1f77b4", width=2))
            self.plot.plot([px, px], [w, -w], pen=pg.mkPen("#d62728", width=2, style=QtCore.Qt.DashLine))
        except (AttributeError, OSError):
            pass
        self.sc_ant = pg.ScatterPlotItem(size=4, pen=None, brush=pg.mkBrush(140, 140, 140, 160))
        self.sc_act = pg.ScatterPlotItem(size=5, pen=None, brush=pg.mkBrush(214, 39, 40, 220))
        self.plot.addItem(self.sc_ant)
        self.plot.addItem(self.sc_act)

        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(info)
        lay.addWidget(self.estado)
        lay.addWidget(caja_t)
        lay.addWidget(caja_e)
        lay.addWidget(self.plot, 1)

    @property
    def autonomo(self):
        """True mientras la autonomía está activa: el panel no detiene el rover al cambiar de pestaña."""
        return self.esq.isChecked()

    def _latido(self):
        if self.esq.isChecked():   # también con otra pestaña a la vista
            self.enlace.enviar(f"A {self.esq_pwm.value()} {int(self.completo.isChecked())}")

    @staticmethod
    def _marcar(caja, on):
        caja.blockSignals(True)   # sin mandar nada: solo refleja lo que reporta el rover
        caja.setChecked(on)
        caja.blockSignals(False)

    def detener(self):
        self._marcar(self.esq, False)   # el panel ya manda S

    def recibir(self, tipo, d):
        if tipo == "#":   # sincroniza las casillas con lo que reporta el rover (p. ej. si arrancó con BOOT)
            if d.startswith("# auto:"):
                self._marcar(self.esq, "apagado" not in d)
                if "COMPLETAMENTE" in d or "supervisado" in d:
                    self._marcar(self.completo, "COMPLETAMENTE" in d)
            elif "PARO" in d:
                self._marcar(self.esq, False)
            return
        if tipo != "L":
            return
        for k in range(0, len(d) - 1, 2):
            self.barrido.meter(d[k] / 10, d[k + 1])
        self.n += len(d) // 2
        self.nuevo = True

    def refrescar(self):
        if (dt := time.time() - self.t0) >= 1:
            self.tasa, self.n, self.t0 = self.n / dt, 0, time.time()
        if not self.nuevo:
            return
        self.nuevo = False
        b = self.barrido
        self.estado.setText(f"{self.tasa:.0f} puntos/s   pasadas: {b.vueltas}   puntos por pasada: {len(b.anterior)}")
        self.sc_ant.setData(*xy(b.anterior))
        self.sc_act.setData(*xy(b.actual))


if __name__ == "__main__":
    b = Barrido()                                   # vuelta completa (-180..180)
    for _ in range(2):
        for ang in range(-180, 180, 10):
            b.meter(ang, 100)
    assert b.vueltas == 1 and len(b.anterior) == 36 and len(b.actual) == 36, (b.vueltas, len(b.anterior))
    b = Barrido()                                   # ida y vuelta ±60
    ida = list(range(-60, 61, 5))
    for ang in ida + ida[::-1][1:] + ida[1:]:
        b.meter(ang, 100)
    assert b.vueltas == 2 and len(b.anterior) == len(ida) - 1, (b.vueltas, len(b.anterior))
    b.meter(60, 100)                                # ángulo repetido (torreta pausada): no parte la pasada
    assert b.vueltas == 2
    x, y = xy([(0, 100), (90, 100)])
    from PySide6 import QtWidgets as _Qw
    app = _Qw.QApplication.instance() or _Qw.QApplication([])

    class _E:
        enviados = []

        def enviar(self, c):
            self.enviados.append(c)

    e = _E()
    w = Lidar(e)
    w.recibir("#", "# auto: esperando lidar, COMPLETAMENTE AUTONOMO")      # arrancó con BOOT
    assert w.autonomo and w.completo.isChecked() and e.enviados == []
    w._latido()
    assert e.enviados[-1] == "A 200 1", e.enviados
    w.completo.setChecked(False)
    w._latido()
    assert e.enviados[-1] == "A 200 0", e.enviados
    w.recibir("#", "# PARO: no avanza")
    assert not w.autonomo and e.enviados[-1] == "A 200 0"                  # sin mandar S de más
    assert np.allclose(x, [100, 0]) and np.allclose(y, [0, 100])
    print("lidar: ok")
