## @file calibrar_magnetometro.py
# @version 1.0.3
# @brief Captura por USB y ajuste del magnetómetro del ExploraBot.
"""Calibración de hierro duro y blando del magnetómetro — pyqtgraph.

Lee del ESP32 (firmware ExploraBot_Final) líneas

    t_ms,mx,my,mz,cx,cy,cz,rumbo_crudo,rumbo_cal

y usa solo el campo crudo (mx, my, mz). Dibuja la nube de puntos en sus tres
proyecciones (XY, XZ, YZ) mientras la tarjeta se gira en todas las orientaciones.

  Botón "Capturar" (tecla Espacio): inicia o detiene la captura.
  Botón "Extremos":   b = (máx + mín)/2 por eje; A diagonal que iguala los tres radios.
  Botón "Elipsoide":  ajuste de un elipsoide por mínimos cuadrados; A es una matriz 3×3 completa.
  Botón "Guardar calibracion.h": escribe los coeficientes listos para copiar a
        ExploraBot_Final/src/, y la nube cruda en captura_AAAAMMDD_HHMMSS.csv.

Después de calcular, la nube corregida se dibuja en verde junto con el círculo de
radio R. El panel inferior reporta la dispersión de |B|: en una esfera perfecta,
|B| es el mismo en cualquier orientación.

Modelo:  m_cal = A · (m_crudo − b)

Requiere:  pip install pyqtgraph PyQt5 pyserial numpy
Uso:       python calibrar_magnetometro.py COM6     (o cambiar PUERTO abajo)
"""
from pathlib import Path
from datetime import datetime
import argparse
import sys
import time

import numpy as np
import serial
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

PUERTO = "COM3"                       # cambiar por el puerto real de cada equipo
BAUDIOS = 115200
MAX_PUNTOS = 6000                     # dos minutos a 50 Hz
COBERTURA_MIN = 0.6                   # rango del eje más corto / rango del más largo


# ---------------------------------------------------------------------
#  Los dos métodos de calibración
# ---------------------------------------------------------------------
def ajuste_extremos(P):
    """Centro por extremos y escala por eje.

    b_i = (máx_i + mín_i)/2       r_i = (máx_i − mín_i)/2
    A   = diag(R / r_i), con R el promedio de los tres radios.
    Corrige hierro duro y la parte del hierro blando alineada con los ejes.
    """
    mn, mx = P.min(axis=0), P.max(axis=0)
    b = (mx + mn) / 2
    r = (mx - mn) / 2
    R = r.mean()
    return b, np.diag(R / r), R


def ajuste_elipsoide(P):
    """Ajuste algebraico de un elipsoide por mínimos cuadrados.

    Se buscan los nueve coeficientes de
        a x² + b y² + c z² + 2d xy + 2e xz + 2f yz + 2g x + 2h y + 2i z = 1
    que mejor cumplen la ecuación con todos los puntos (lstsq).
    En forma matricial:  mᵀ Q m + 2 uᵀ m = 1.
    Centro:  b = −Q⁻¹ u.   Forma:  (m − b)ᵀ M (m − b) = 1,  con M = Q / (1 + bᵀ Q b).
    A = R · M^½ convierte el elipsoide en una esfera de radio R.
    """
    x, y, z = P.T
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z])
    v, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    Q = np.array([[v[0], v[3], v[4]],
                  [v[3], v[1], v[5]],
                  [v[4], v[5], v[2]]])
    u = v[6:9]
    b = -np.linalg.solve(Q, u)
    M = Q / (1.0 + b @ Q @ b)
    w, V = np.linalg.eigh(M)
    if np.any(w <= 0):
        raise ValueError("los puntos no forman un elipsoide: falta girar en más orientaciones")
    radios = 1.0 / np.sqrt(w)
    R = radios.mean()
    A = R * (V @ np.diag(np.sqrt(w)) @ V.T)
    return b, A, R


def aplicar(P, b, A):
    return (P - b) @ A.T


def dispersion(P):
    """|B| de cada punto: promedio y desviación relativa (%)."""
    n = np.linalg.norm(P, axis=1)
    return n.mean(), 100.0 * n.std() / n.mean()


# ---------------------------------------------------------------------
#  Ventana
# ---------------------------------------------------------------------
class Calibrador(QtWidgets.QWidget):
    PARES = [(0, 1, "XY  (giro sobre la mesa)"), (0, 2, "XZ"), (1, 2, "YZ")]
    EJES = "xyz"

    def __init__(self, puerto, base=False):
        super().__init__()
        self.setWindowTitle("Calibración del magnetómetro")
        self.ser = serial.serial_for_url(puerto, BAUDIOS, timeout=0)
        self.base = base
        self.proximo_latido = self.proxima_solicitud = 0
        self.esperando_guardado = 0
        self.buffer = b""
        self.solicitar_modo = True
        self.modo_activo = False
        self.ultima_muestra = None
        self.capturando = False
        self.puntos = []                          # campo crudo, µT
        self.ultimo = None
        self.cal = None                           # (metodo, b, A, R)

        pg.setConfigOptions(antialias=True, foreground='k')
        graficas = QtWidgets.QHBoxLayout()
        self.crudos, self.corregidos, self.circulos = [], [], []
        for i, j, titulo in self.PARES:
            p = pg.PlotWidget(background='w', title=titulo)
            p.setAspectLocked(True)                # 1 µT en un eje mide lo mismo que en el otro
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setLabel('bottom', f"m{self.EJES[i]} (µT)")
            p.setLabel('left', f"m{self.EJES[j]} (µT)")
            p.addLine(x=0, pen=pg.mkPen('#999', width=1))
            p.addLine(y=0, pen=pg.mkPen('#999', width=1))
            crudo = pg.ScatterPlotItem(size=4, pen=None, brush=pg.mkBrush(90, 90, 90, 120))
            corr = pg.ScatterPlotItem(size=4, pen=None, brush=pg.mkBrush(44, 122, 90, 160))
            circ = pg.PlotDataItem(pen=pg.mkPen('#C0392B', width=2, style=QtCore.Qt.DashLine))
            for it in (crudo, corr, circ):
                p.addItem(it)
            self.crudos.append(crudo)
            self.corregidos.append(corr)
            self.circulos.append(circ)
            graficas.addWidget(p)

        fuente = QtWidgets.QApplication.font()
        fuente.setFamily("Consolas")
        fuente.setPointSize(11)
        self.estado = QtWidgets.QLabel("Esperando datos…")
        self.estado.setFont(fuente)
        self.resultado = QtWidgets.QLabel("")
        self.resultado.setFont(fuente)
        self.resultado.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)

        self.b_capturar = QtWidgets.QPushButton("Capturar (Espacio)")
        self.b_capturar.clicked.connect(self.alternar_captura)
        b_limpiar = QtWidgets.QPushButton("Limpiar")
        b_limpiar.clicked.connect(self.limpiar)
        b_ext = QtWidgets.QPushButton("Extremos")
        b_ext.clicked.connect(lambda: self.calcular("extremos"))
        b_eli = QtWidgets.QPushButton("Elipsoide")
        b_eli.clicked.connect(lambda: self.calcular("elipsoide"))
        b_guardar = QtWidgets.QPushButton("Guardar calibracion.h")
        b_guardar.clicked.connect(self.guardar)
        barra = QtWidgets.QHBoxLayout()
        barra.addWidget(self.estado, 1)
        for b in (self.b_capturar, b_limpiar, b_ext, b_eli, b_guardar):
            b.setFocusPolicy(QtCore.Qt.NoFocus)    # la barra espaciadora sigue llegando a la ventana
            barra.addWidget(b)

        if base:
            self.b_aplicar = QtWidgets.QPushButton("Aplicar al robot")
            self.b_aplicar.clicked.connect(self.aplicar_radio)
            barra.addWidget(self.b_aplicar)

        capa = QtWidgets.QVBoxLayout(self)
        capa.addLayout(graficas, 1)
        capa.addLayout(barra)
        capa.addWidget(self.resultado)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.leer_serial)
        self.timer.start(20)
        self.timer_dibujo = QtCore.QTimer()
        self.timer_dibujo.timeout.connect(self.dibujar)
        self.timer_dibujo.start(100)               # redibujar 10 veces por segundo basta
        self.resize(1400, 620)

    # -----------------------------------------------------------------
    def leer_serial(self):
        try:
            ahora = time.monotonic()
            if self.base and self.modo_activo and ahora >= self.proximo_latido:
                self.ser.write(b"LATIDO\n")
                self.proximo_latido = ahora + 0.25
            if self.esperando_guardado and ahora >= self.esperando_guardado:
                self.esperando_guardado = 0
                self.resultado.setText("Sin confirmación del robot. Comprueba el enlace y vuelve a aplicar.")
            self.buffer += self.ser.read(self.ser.in_waiting or 1)
        except serial.SerialException as e:
            self.estado.setText(f"Error del puerto: {e}")
            return
        *lineas, self.buffer = self.buffer.split(b"\n")
        for linea in lineas:
            texto = linea.decode(errors="ignore").strip()
            if not texto or texto.startswith("#"):
                continue
            if self.base:
                if texto.startswith("CALR "):
                    self.esperando_guardado = 0
                    mensaje = texto[5:]
                    self.resultado.setText("Calibración confirmada y guardada en el robot." if mensaje=="GUARDADA"
                                           else f"Respuesta del robot: {mensaje}")
                    continue
                if texto.startswith("EB1,"):
                    campos = texto.split(",")
                    if len(campos) < 11:
                        continue
                    modo, motivo = campos[9:11]
                    if modo == "CAL_MAG" and motivo == "RADIO":
                        self.modo_activo = True
                        self.solicitar_modo = False
                    elif self.modo_activo:
                        self.modo_activo = self.capturando = False
                        self.b_capturar.setText("Capturar (Espacio)")
                        self.resultado.setText(f"Captura finalizada: {modo} {motivo}")
                    elif self.solicitar_modo and modo == "QUIETO" and ahora >= self.proxima_solicitud:
                        self.ser.write(b"CAL_MAG\n")
                        self.proxima_solicitud = ahora + 1
                    continue
                if not texto.startswith("MAG,") or not self.modo_activo:
                    continue
                texto = texto[4:]
            if texto.startswith("EB1,") and self.solicitar_modo:
                self.ser.write(b"CAL_MAG\n")
                self.solicitar_modo = False
            if texto == "CAL_MAG ESPERA":
                self.solicitar_modo = True
            elif texto == "CAL_MAG SIN_QMC":
                self.resultado.setText("QMC no disponible. Comprueba el sensor y reinicia el robot.")
            elif texto == "CAL_MAG OCUPADO":
                self.resultado.setText("El robot está ocupado. Abre el calibrador desde QUIETO.")
            elif texto == "CAL_MAG USB":
                self.modo_activo = True
            elif texto == "QUIETO ALTO":
                self.modo_activo = False
                self.capturando = False
                self.b_capturar.setText("Capturar (Espacio)")
                self.resultado.setText("Captura detenida por ALTO.")
            campos = texto.split(",")
            if len(campos) != (4 if self.base else 9):
                continue
            try:
                instante = int(campos[0])
                m = [float(c) for c in campos[1:4]]
            except ValueError:
                continue
            if not np.all(np.isfinite(m)) or instante == self.ultima_muestra:
                continue
            self.ultima_muestra = instante
            self.modo_activo = True
            self.solicitar_modo = False
            self.ultimo = m
            if self.capturando and len(self.puntos) < MAX_PUNTOS:
                self.puntos.append(m)
                self.cal = None

    def dibujar(self):
        n = len(self.puntos)
        texto = "CAPTURANDO" if self.capturando else "detenido"
        if self.ultimo:
            mx, my, mz = self.ultimo
            texto += f"   puntos: {n:5d}   último: ({mx:7.2f}, {my:7.2f}, {mz:7.2f}) µT"
        if n > 10:
            P = np.asarray(self.puntos)
            rango = P.max(axis=0) - P.min(axis=0)
            cobertura = rango.min() / rango.max() if rango.max() > 0 else 0
            texto += f"   cobertura: {cobertura:4.2f}"
            for k, (i, j, _) in enumerate(self.PARES):
                self.crudos[k].setData(P[:, i], P[:, j])
        self.estado.setText(texto)
        if self.capturando and n >= MAX_PUNTOS:
            self.alternar_captura()

    def alternar_captura(self):
        self.capturando = not self.capturando
        self.b_capturar.setText("Detener (Espacio)" if self.capturando else "Capturar (Espacio)")

    def limpiar(self):
        self.puntos = []
        self.cal = None
        for it in self.crudos + self.corregidos + self.circulos:
            it.clear()
        self.resultado.setText("")

    def calcular(self, metodo):
        if self.capturando:
            self.alternar_captura()
        self.cal = None
        if len(self.puntos) < 200:
            self.resultado.setText("Faltan puntos: capturar al menos 200 en distintas orientaciones.")
            return
        P = np.asarray(self.puntos)
        rango = P.max(axis=0) - P.min(axis=0)
        if rango.min() <= 0 or np.linalg.matrix_rank(P - P.mean(axis=0)) < 3:
            self.resultado.setText("Faltan orientaciones. Inclina también el chasis.")
            return
        aviso = ""
        if rango.min() / rango.max() < COBERTURA_MIN:
            aviso = (f"AVISO: cobertura {rango.min() / rango.max():.2f}. El eje {self.EJES[int(rango.argmin())]} "
                     "casi no cambió; girar la tarjeta también de canto y boca abajo.\n")
        try:
            b, A, R = ajuste_extremos(P) if metodo == "extremos" else ajuste_elipsoide(P)
        except (ValueError, np.linalg.LinAlgError) as e:
            self.resultado.setText(aviso + f"No se pudo ajustar: {e}")
            return
        if not (np.isfinite(A).all() and np.isfinite(b).all() and np.isfinite(R) and R > 0):
            self.resultado.setText("Ajuste inválido. Repite la captura.")
            return
        self.cal = (metodo, b, A, R)
        C = aplicar(P, b, A)

        t = np.linspace(0, 2 * np.pi, 200)
        for k, (i, j, _) in enumerate(self.PARES):
            self.corregidos[k].setData(C[:, i], C[:, j])
            self.circulos[k].setData(R * np.cos(t), R * np.sin(t))

        b0, d0 = dispersion(P)
        b1, d1 = dispersion(C)
        filas = "  ".join(f"[{A[i, 0]:6.3f} {A[i, 1]:6.3f} {A[i, 2]:6.3f}]" for i in range(3))
        self.resultado.setText(
            aviso +
            f"Método: {metodo}   b = ({b[0]:.2f}, {b[1]:.2f}, {b[2]:.2f}) µT   R = {R:.2f} µT\n"
            f"A = {filas}\n"
            f"|B| crudo: {b0:6.2f} µT ± {d0:5.2f} %      |B| calibrado: {b1:6.2f} µT ± {d1:5.2f} %")

    def aplicar_radio(self):
        if not self.modo_activo or self.cal is None:
            self.resultado.setText("Captura y calcula el ajuste con el robot en calibración.")
            return
        if self.esperando_guardado:
            return
        _, b, A, _ = self.cal
        magnitudes = np.linalg.norm(aplicar(np.asarray(self.puntos), b, A), axis=1)
        limites = [np.floor(magnitudes.min()*10)/10, np.ceil(magnitudes.max()*10)/10]
        datos = np.asarray([*b, *A.ravel(), *limites], dtype="<f4")
        try:
            self.ser.write(b"MAGSET " + datos.tobytes().hex().encode("ascii") + b"\n")
        except serial.SerialException as exc:
            self.resultado.setText(f"Error al enviar: {exc}")
            return
        self.esperando_guardado = time.monotonic() + 3
        self.resultado.setText("Esperando confirmación de guardado del robot.")

    def guardar(self):
        if not self.puntos:
            self.resultado.setText("Captura muestras antes de guardar.")
            return
        sello = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        carpeta = Path("capturas") / sello
        carpeta.mkdir(parents=True)
        if self.puntos:
            np.savetxt(carpeta / "captura.csv", np.asarray(self.puntos), delimiter=",",
                       header="mx,my,mz", comments="", fmt="%.2f")
        if self.cal is None:
            self.resultado.setText(f"Nube guardada en {carpeta}/captura.csv. Falta calcular la calibración.")
            return
        metodo, b, A, R = self.cal
        filas = ",\n".join("    { " + ", ".join(f"{a:.5f}f" for a in A[i]) + " }" for i in range(3))
        magnitudes = np.linalg.norm(aplicar(np.asarray(self.puntos), b, A), axis=1)
        minimo = np.floor(magnitudes.min() * 10) / 10
        maximo = np.ceil(magnitudes.max() * 10) / 10
        with open(carpeta / "calibracion.h", "w", encoding="utf-8") as f:
            f.write(
                "/**\n * @file calibracion.h\n * @version 1.0.3\n * @brief Calibración del QMC5883P en microteslas.\n */\n"
                "// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)\n"
                f"// Generado por calibrar_magnetometro.py el {time.strftime('%Y-%m-%d %H:%M')}\n"
                f"// {len(self.puntos)} puntos · radio de la esfera R = {R:.2f} µT\n"
                "#pragma once\n\n"
                f'#define CAL_METODO  "{metodo}"\n\n'
                f"#define CAL_RADIO_UT {R:.4f}f\n"
                f"#define CAL_CAMPO_MIN_UT {minimo:.1f}f\n"
                f"#define CAL_CAMPO_MAX_UT {maximo:.1f}f\n\n"
                "// Hierro duro: centro de la nube de puntos, en µT\n"
                f"static const float CAL_B[3] = {{ {b[0]:.3f}f, {b[1]:.3f}f, {b[2]:.3f}f }};\n\n"
                "// Hierro blando: matriz que convierte el elipsoide en una esfera\n"
                f"static const float CAL_A[3][3] = {{\n{filas},\n}};\n")
        self.resultado.setText(self.resultado.text() +
                               f"\nGuardados calibracion.h y captura.csv en {carpeta}. "
                               + ("Pulsa Aplicar al robot para guardar el ajuste por radio." if self.base else
                                  "Copiar calibracion.h a ExploraBot_Final/src/ y volver a subir el firmware."))

    def closeEvent(self, ev):
        """Finaliza la captura del ESP32 y libera el puerto."""
        try:
            if self.modo_activo:
                self.ser.write(b"ALTO\n")
                self.ser.flush()
        except serial.SerialException:
            pass
        finally:
            self.ser.close()
        ev.accept()

    def keyPressEvent(self, ev):
        if ev.key() == QtCore.Qt.Key_Space:
            self.alternar_captura()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("puerto", nargs="?", default=PUERTO)
    parser.add_argument("--base", action="store_true", help="Calibrar por ESP-NOW usando el USB de la estación")
    args = parser.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    ventana = Calibrador(args.puerto, args.base)
    ventana.show()
    sys.exit(app.exec())
