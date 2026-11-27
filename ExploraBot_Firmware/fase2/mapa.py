"""Mapa de la estación terrena. Ejecutar con COM4 o --demo."""
import argparse
from collections import deque
import math
import time
import threading
import numpy as np

MASK = 0xffffffff
# Montaje (avance mm, izquierda mm, ángulo hacia la izquierda en grados).
# Sustituir los ceros por la posición de cada centro óptico respecto al eje.
MONTAJE_TOF = ((0, 0, 45), (0, 0, -45))
EDAD_TOF_MS = 250  # Límite de frescura de side() en el robot.
TOLERANCIA_TOF_MM = 35
ALCANCE_TOF_MM = 2000
MINIMO_TOF_MM = (38, 48)  # Mínimos observados en este montaje: izquierda, derecha.
RADIO_PASO_MM = 70  # Margen conservador alrededor del centro del eje.


class PuntosObstaculo:
    """Conserva las mediciones y una máscara independiente para su presentación."""
    def __init__(self, capacidad=6000):
        self.xy = np.empty((capacidad, 2))
        self.cruzados = np.zeros(capacidad, dtype=bool)
        self.siguiente = self.cantidad = 0

    def append(self, punto):
        self.xy[self.siguiente] = punto
        self.cruzados[self.siguiente] = False
        self.cantidad = min(self.cantidad + 1, len(self.xy))
        self.siguiente = (self.siguiente + 1) % len(self.xy)

    def marcar_paso(self, inicio, fin):
        x, y = inicio
        dx, dy = fin[0]-x, fin[1]-y
        longitud2 = dx*dx + dy*dy
        # Evita interpretar un salto de origen u odometría como terreno recorrido.
        if not 0 < longitud2 <= 100**2:
            return
        px, py = self.xy[:self.cantidad].T
        t = np.clip(((px-x)*dx + (py-y)*dy)/longitud2, 0, 1)
        self.cruzados[:self.cantidad] |= (px-x-t*dx)**2 + (py-y-t*dy)**2 <= RADIO_PASO_MM**2

    def vista(self, filtrar):
        indices = (np.arange(self.cantidad) + self.siguiente-self.cantidad) % len(self.xy)
        puntos = self.xy[indices]
        if filtrar:
            puntos[self.cruzados[indices]] = np.nan
        return puntos


CELDA_RENDER_MM = 40


def fusionar_observaciones(nubes):
    """Agrupa impactos en una rejilla fija al origen. Devuelve centros y clase de evidencia."""
    celdas = []
    sensores = []
    for sensor, nube in enumerate(nubes):
        puntos = nube[np.isfinite(nube).all(axis=1)]
        celdas.append(np.floor(puntos / CELDA_RENDER_MM).astype(np.int64))
        sensores.append(np.full(len(puntos), sensor))
    indices, inversa, impactos = np.unique(np.concatenate(celdas), axis=0,
                                           return_inverse=True, return_counts=True)
    presentes = np.zeros((len(indices), len(nubes)), dtype=bool)
    presentes[inversa.ravel(), np.concatenate(sensores).astype(int)] = True
    clases = np.where(presentes.sum(axis=1) >= 2, 2, np.where(impactos >= 2, 1, 0))
    return (indices + 0.5) * CELDA_RENDER_MM, clases


class Mapa:
    def __init__(self):
        self.camino = deque(maxlen=6000)
        self.ecos = PuntosObstaculo()
        self.tof = [PuntosObstaculo() for _ in MONTAJE_TOF]
        self.haces = [deque(maxlen=6000) for _ in MONTAJE_TOF]
        self.historial = deque(maxlen=10)
        self.ultima_tof = [None, None]
        self.ultimo = self.eco = self.pose = None
        self.salud = "NNNNNNNN"
        self.modo = ""
        self.rumbo = math.nan
        self.estado = "Esperando telemetría"

    def pose_en(self, instante):
        anterior = None
        for tiempo, pose in self.historial:
            delta = (tiempo-instante) & MASK
            if delta == 0:
                return pose
            if delta < 2**31:
                if anterior is None:
                    return None
                t0, (x, y, a) = anterior
                intervalo = (tiempo-t0) & MASK
                if not 0 < intervalo <= 150:
                    return None
                k = 1 - delta/intervalo
                x1, y1, a1 = pose
                return x+k*(x1-x), y+k*(y1-y), a+k*((a1-a+180)%360-180)
            anterior = tiempo, pose
        return None

    def ubicar_tof(self, distancia, montaje, ms, instante=None):
        # EB1 omite la hora individual del ToF. Comprobar cuánto se movería
        # el punto durante toda la ventana en que esa lectura pudo adquirirse.
        avance, lateral, grados = montaje
        haz = math.radians(grados)
        dx = avance + distancia * math.cos(haz)
        dy = lateral + distancia * math.sin(haz)
        if instante is not None:
            pose = self.pose_en(instante)
            if pose is None:
                return None
            x, y, rumbo = pose
            a = math.radians(rumbo)
            return -y-dx*math.sin(a)-dy*math.cos(a), x+dx*math.cos(a)-dy*math.sin(a)
        x, y, _ = self.pose
        actual = None
        for tiempo, (_, _, rumbo) in reversed(self.historial):
            a = math.radians(rumbo)
            punto = (-y-dx*math.sin(a)-dy*math.cos(a),
                     x+dx*math.cos(a)-dy*math.sin(a))
            if actual is None:
                actual = punto
            elif math.dist(punto, actual) > TOLERANCIA_TOF_MM:
                return None
            if ((ms-tiempo) & MASK) >= EDAD_TOF_MS:
                return actual
        return None

    def recibe(self, linea):
        f = linea.split(",")
        if len(f) not in (17, 19, 20) or f[0] != "EB1":
            return False
        try:
            seq, ms = map(int, f[1:3])
            pose = tuple(map(float, f[3:6]))
            frente, izq, der = map(int, f[6:9])
            offset, eco = map(int, f[14:16])
            tiempos = tuple(map(int, f[17:19]))
        except ValueError:
            return False
        if self.ultimo:
            anterior, tiempo = self.ultimo
            paso = (seq - anterior) & MASK
            if paso >= 2**31 and ((ms - tiempo) & MASK) >= 2**31:
                self.__init__()
            elif paso == 0 or paso >= 2**31:
                return False
            elif paso > 1:
                self.camino.append((math.nan, math.nan))
                self.historial.clear()
        self.ultimo = seq, ms
        self.salud = f[19] if len(f)==20 and len(f[19])==8 and set(f[19])<=set("GARN") else "NNNNNNNN"
        self.modo = f[9]
        self.rumbo = pose[2]
        self.estado = f"{f[9]} · {f[10]}     Frente {frente}   Izq {izq}   Der {der} mm"
        if not all(map(math.isfinite, pose)):
            if self.pose:
                self.camino.append((math.nan, math.nan))
            self.pose = None
            self.historial.clear()
            self.estado += "     Posición sin referencia"
            return True
        x, y, rumbo = pose
        punto = -y, x
        if self.historial and self.pose and 0 < ((ms-self.historial[-1][0]) & MASK) <= 150:
            inicio = -self.pose[1], self.pose[0]
            for nube in (self.ecos, *self.tof):
                nube.marcar_paso(inicio, punto)
        self.pose = pose
        if not self.camino or self.camino[-1] != punto:
            self.camino.append(punto)
        self.historial.append((ms, pose))
        for i, distancia_mm in enumerate((izq, der)):
            if MINIMO_TOF_MM[i] <= distancia_mm <= ALCANCE_TOF_MM:
                instante = None
                if tiempos:
                    t = tiempos[i]
                    if not t or self.ultima_tof[i] == t or ((ms-t) & MASK) > EDAD_TOF_MS:
                        continue
                    self.ultima_tof[i] = t
                    instante = (t-16) & MASK  # Centro aproximado de los 33 ms de medición.
                punto_tof = self.ubicar_tof(distancia_mm, MONTAJE_TOF[i], ms, instante)
                if punto_tof is not None:
                    self.tof[i].append(punto_tof)
                    pose = self.pose if instante is None else self.pose_en(instante)
                    azimut = math.radians(pose[2] + MONTAJE_TOF[i][2])
                    origen = (punto_tof[0]+distancia_mm*math.sin(azimut),
                              punto_tof[1]-distancia_mm*math.cos(azimut))
                    self.haces[i].append((origen, distancia_mm, pose[2], seq))
        if frente > 0 and eco and self.eco != eco and ((ms-eco) & MASK) <= 220:
            pose_eco = self.pose_en(eco)
            if pose_eco is not None:
                x, y, rumbo = pose_eco
                a = math.radians(rumbo)
                self.ecos.append((-y-(offset+frente)*math.sin(a),
                                  x+(offset+frente)*math.cos(a)))
                self.eco = eco
        return True


def demo(n):
    a = n * 0.025
    return (f"EB1,{n},{70*n},{300*math.sin(a)},{300*(1-math.cos(a))},"
            f"{math.degrees(a)},350,180,130,AVANCE,DEMO,nan,nan,nan,81,{70*n},0")


class Enlace:
    """Atiende el USB y los latidos independientemente del dibujo en Tk."""
    def __init__(self, conexion):
        self.conexion = conexion
        self.cierre = threading.Event()
        self.lock = threading.Lock()
        self.pendientes = deque(maxlen=512)
        self.activo = False
        self.ultima = -math.inf
        self.ultimo_seq = None
        self.fallo = ""
        self.hilo = threading.Thread(target=self.atender, daemon=True)
        self.hilo.start()

    def escribir(self, orden):
        self.conexion.write((orden+"\n").encode("ascii"))

    def ordenar(self, orden):
        with self.lock:
            if orden != "ALTO" and (self.fallo or time.monotonic()-self.ultima >= 1):
                return
            try:
                self.escribir(orden)
                if orden == "ALTO":
                    self.activo = False
                elif orden != "ORIGEN" and not orden.startswith("POTENCIA "):
                    self.activo = True
            except OSError:
                self.activo = False
                self.fallo = "Error de escritura USB"

    def atender(self):
        buffer = bytearray()
        siguiente = 0
        try:
            while not self.cierre.wait(0.02):
                buffer.extend(self.conexion.read(self.conexion.in_waiting))
                while b"\n" in buffer:
                    fin = buffer.index(10)
                    linea = buffer[:fin].decode("ascii", "replace").strip()
                    del buffer[:fin+1]
                    f = linea.split(",")
                    if len(f) not in (17, 19, 20) or f[0] != "EB1" or not f[1].isdigit():
                        continue
                    with self.lock:
                        if f[1] != self.ultimo_seq:
                            self.ultima = time.monotonic()
                            self.ultimo_seq = f[1]
                            if f[9] == "ALTO":
                                self.activo = False
                            self.pendientes.append(linea)
                if len(buffer) > 4096:
                    buffer.clear()
                with self.lock:
                    ahora = time.monotonic()
                    if self.activo and ahora-self.ultima >= 1:
                        self.activo = False
                        self.escribir("ALTO")
                    elif self.activo and ahora >= siguiente:
                        self.escribir("LATIDO")
                        siguiente = ahora + 0.25
        except OSError:
            with self.lock:
                self.activo = False
                self.fallo = "USB desconectado"

    def recibir(self):
        with self.lock:
            lineas = list(self.pendientes)
            self.pendientes.clear()
            return lineas, self.ultima, self.fallo

    def cerrar(self):
        self.cierre.set()
        self.hilo.join()
        if self.activo:
            self.ordenar("ALTO")
        self.conexion.close()


def ejecutar(puerto):
    import tkinter as tk
    from tkinter import ttk, messagebox
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
    from matplotlib.transforms import Affine2D

    conexion = None
    if puerto:
        import serial
        conexion = serial.Serial(puerto, 115200, timeout=0, write_timeout=0.1)
    root = tk.Tk()
    root.title("ExploraBot · " + (puerto or "Demostración"))
    fondo, panel, cian = "#08151e", "#102632", "#41e8ef"
    claro, tenue, borde = "#e4f6fa", "#a6c2cc", "#325563"
    root.configure(background=fondo)
    estilo = ttk.Style(root)
    estilo.theme_use("clam")
    estilo.configure(".", background=fondo, foreground=claro, bordercolor=borde)
    estilo.configure("TButton", background=panel, padding=(10, 4))
    estilo.map("TButton", background=[("active", "#205061")],
               foreground=[("disabled", "#73909c"), ("!disabled", claro)])
    estilo.configure("Alto.TButton", foreground="#ff9a87")
    estilo.map("Alto.TButton", foreground=[("!disabled", "#ff9a87")])
    estilo.configure("TNotebook.Tab", padding=(14, 4))
    estilo.map("TNotebook.Tab", foreground=[("selected", cian)],
               background=[("selected", panel)])
    estilo.configure("TCheckbutton", indicatorbackground=panel)
    estilo.map("TCheckbutton", indicatorbackground=[("selected", cian)],
               background=[("active", panel)])
    fig = Figure(figsize=(10, 6), facecolor=fondo, layout="constrained")
    rejilla = fig.add_gridspec(1, 2, width_ratios=(3.5, 1.25))
    ax = fig.add_subplot(rejilla[0])
    brujula = fig.add_subplot(rejilla[1], projection="polar")
    brujula.set_theta_zero_location("N")
    brujula.set_theta_direction(-1)
    for eje in (ax, brujula):
        eje.set_facecolor(panel)
        eje.tick_params(colors=tenue)
        eje.xaxis.label.set_color(tenue)
        eje.yaxis.label.set_color(tenue)
        for marco in eje.spines.values():
            marco.set_color(borde)
    cardinales = ("N", "NE", "E", "SE", "S", "SO", "O", "NO")
    nombres = ("Norte", "Noreste", "Este", "Sureste", "Sur", "Suroeste", "Oeste", "Noroeste")
    brujula.set_xticks(np.arange(8)*math.pi/4, cardinales)
    brujula.get_xticklabels()[0].set_color(cian)
    brujula.set_ylim(0, 1)
    brujula.set_yticks([.5, .9], labels=["", ""])
    brujula.grid(color=borde, linewidth=.7)
    for grados in range(0, 360, 10):
        ang = math.radians(grados)
        brujula.plot([ang, ang], [.92, 1], color=tenue, linewidth=.8)
    brujula.set_title("Brújula magnética", color=cian, pad=20)
    aguja = brujula.annotate("", xy=(0, .86), xytext=(0, 0),
                             arrowprops=dict(arrowstyle="-|>", color=cian, lw=3, mutation_scale=19))
    aguja.set_visible(False)
    ubicacion = brujula.text(.5, -.34, "Esperando rumbo", transform=brujula.transAxes,
                             ha="center", va="top", fontsize=11, color=claro)
    ax.set(xlabel="Este (mm)", ylabel="Norte magnético (mm)", aspect="equal")
    ax.set_title("ExploraBot  /  Recorrido y obstáculos", color=cian, loc="left", pad=12)
    ax.grid(color=borde, alpha=.55)
    ruta, = ax.plot([], [], color=cian, label="Trayectoria")
    ecos, = ax.plot([], [], ".", color="coral", label="HC-SR04 frontal")
    izquierdo, = ax.plot([], [], ".", color="#6ed58c", label="ToF izquierdo")
    derecho, = ax.plot([], [], ".", color="#bd9bff", label="ToF derecho")
    camara = Affine2D()
    mundo_a_pantalla = camara + ax.transData
    etiqueta_inicio = ax.annotate("Inicio (0, 0)", (0, 0), xycoords=mundo_a_pantalla, xytext=(5, 6), textcoords="offset points", fontsize=8, color=claro)
    marca_inicio, = ax.plot(0, 0, "+", color=claro)
    haz_seleccionado, = ax.plot([], [], "--", color=tenue, linewidth=1)
    for capa in (ruta, ecos, izquierdo, derecho, marca_inicio, haz_seleccionado):
        capa.set_transform(mundo_a_pantalla)
    flecha = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                         xycoords=mundo_a_pantalla, textcoords=mundo_a_pantalla,
                         arrowprops=dict(arrowstyle="-|>", color=cian, lw=2))
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, facecolor=panel, edgecolor=borde, labelcolor=claro)
    canvas = FigureCanvasTkAgg(fig, master=root)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    controles = ttk.Frame(root)
    controles.pack()
    pestanas = ttk.Notebook(root)
    pestanas.pack()
    barra = ttk.Frame(pestanas)
    filtros = ttk.Frame(pestanas)
    pestanas.add(barra, text="Mapa")
    pestanas.add(filtros, text="Filtros")
    estado = tk.StringVar(value="Esperando telemetría")
    ttk.Label(root, textvariable=estado).pack()
    fila_salud = ttk.Frame(root)
    fila_salud.pack()
    indicadores = []
    for nombre in ("MPU", "Mag QMC", "HC-SR04", "ToF izq.", "ToF der.", "BME", "Enc. izq.", "Enc. der."):
        etiqueta = ttk.Label(fila_salud, text=nombre, padding=(5, 0))
        etiqueta.pack(side="left")
        indicadores.append(etiqueta)
    colores_salud = {"G":"#66dd74", "A":"#ffd166", "R":"#ff8278", "N":"#a6aeb5"}
    mapa = Mapa()
    centrar = tk.BooleanVar(value=False)
    seguir = tk.BooleanVar(value=True)
    relativa = tk.BooleanVar(value=False)
    depurar = tk.BooleanVar(value=True)
    enlace = Enlace(conexion) if conexion else None
    n = 0

    def enviar(orden):
        if enlace:
            enlace.ordenar(orden)

    inicio = ttk.Button(controles, text="INICIAR", state="disabled", command=lambda: enviar("INICIAR"))
    inicio.pack(side="left")
    ttk.Button(controles, text="ALTO", style="Alto.TButton", state="normal" if puerto else "disabled",
              command=lambda: enviar("ALTO")).pack(side="left")

    mando = ttk.Frame(pestanas)
    pestanas.add(mando, text="Movimiento")
    botones = []
    filas = (
        (("Adelante","ADELANTE"), ("Atrás","ATRAS"), ("Rotar izquierda","IZQUIERDA"), ("Rotar derecha","DERECHA")),
        (("Adelante continuo","ADEL_CONT"), ("Atrás continuo","ATRAS_CONT"), ("90° izquierda","GIRO 90"), ("90° derecha","GIRO -90")),
        (("Norte","APUNTAR NORTE"), ("Sur","APUNTAR SUR"), ("Este","APUNTAR ESTE"), ("Oeste","APUNTAR OESTE")),
        (("Potencia 70%","POTENCIA 70"), ("Potencia 85%","POTENCIA 85"), ("Potencia 100%","POTENCIA 100"), ("Fijar origen","ORIGEN")),
    )
    def pulsar(orden):
        if orden != "ORIGEN" or messagebox.askyesno("Origen", "¿Fijar aquí el origen del robot?"):
            enviar(orden)

    for fila, acciones in enumerate(filas):
        for col, (nombre, orden) in enumerate(acciones):
            boton = ttk.Button(mando, text=nombre, state="disabled", command=lambda o=orden: pulsar(o))
            boton.grid(row=fila, column=col, sticky="ew")
            botones.append((boton, orden))

    def dibuja():
        local = relativa.get()
        sin_posicion = local and mapa.pose is None
        marca_inicio.set_visible(not sin_posicion)
        etiqueta_inicio.set_visible(not sin_posicion)
        haz_seleccionado.set_visible(not sin_posicion)
        camara.clear()
        if local and mapa.pose is not None:
            x, y, rumbo = mapa.pose
            camara.translate(y, -x).rotate_deg(-rumbo)
        ax.set_xlabel("Derecha (mm)" if local else "Este (mm)")
        ax.set_ylabel("Frente (mm)" if local else "Norte magnético (mm)")
        if mapa.camino and not sin_posicion:
            ruta.set_data(*zip(*mapa.camino))
        else:
            ruta.set_data([], [])
        for serie, datos in ((ecos, mapa.ecos),
                             (izquierdo, mapa.tof[0]), (derecho, mapa.tof[1])):
            if sin_posicion:
                serie.set_data([], [])
            else:
                serie.set_data(*datos.vista(depurar.get()).T)
        ax.relim(visible_only=True)
        flecha.set_visible((local and mapa.ultimo is not None) or (mapa.pose is not None and ruta.get_visible()))
        if sin_posicion:
            flecha.set_position((0, 0))
            flecha.xy = (0, 80)
        elif flecha.get_visible():
            x, y, rumbo = mapa.pose
            a = math.radians(rumbo)
            flecha.set_position((-y, x))
            flecha.xy = -y-80*math.sin(a), x+80*math.cos(a)
            ax.update_datalim([(-y-100, x-100), (-y+100, x+100)])
        valido = math.isfinite(mapa.rumbo)
        aguja.set_visible(valido)
        if valido:
            # EB1 aumenta hacia el oeste. El azimut de brújula aumenta hacia el este.
            azimut = (-mapa.rumbo) % 360
            aguja.xy = math.radians(azimut), .86
            texto = f"{nombres[int((azimut+22.5)//45) % 8]}  ·  {round(azimut, 1) % 360:.1f}°"
        else:
            texto = "Sin rumbo"
        if mapa.pose:
            x, y, _ = mapa.pose
            texto += f"\nEste {-y:.0f} mm\nNorte {x:.0f} mm"
        elif mapa.ultimo is not None:
            texto += "\nSin posición en el mapa\nMovimiento → Fijar origen"
        ubicacion.set_text(texto)
        if local:
            ax.set_xlim(-900, 900)
            ax.set_ylim(-900, 900)
        elif seguir.get() and mapa.pose:
            ax.set_xlim(-y-900, -y+900)
            ax.set_ylim(x-900, x+900)
        elif centrar.get() and mapa.camino:
            puntos = [(e, n) for e, n in mapa.camino if math.isfinite(e) and math.isfinite(n)]
            if puntos:
                este, norte = zip(*puntos)
                ax.set_xlim(min(este)-350, max(este)+350)
                ax.set_ylim(min(norte)-350, max(norte)+350)
        else:
            ax.set_autoscale_on(True)
            ax.autoscale_view()
        canvas.draw_idle()

    lectura = tk.StringVar(value="Clic en un punto ToF para ver el haz.")
    ttk.Label(root, textvariable=lectura).pack()

    def inspeccionar(evento):
        if evento.inaxes != ax or (relativa.get() and mapa.pose is None):
            return
        candidatos = []
        for i, serie in enumerate((izquierdo, derecho)):
            if not serie.get_visible():
                continue
            _, info = serie.contains(evento)
            for j in info.get("ind", []):
                punto = serie.get_xydata()[j]
                pixel = mundo_a_pantalla.transform(punto)
                candidatos.append((math.dist(pixel, (evento.x, evento.y)), i, j))
        if candidatos:
            _, i, j = min(candidatos)
            punto = (izquierdo, derecho)[i].get_xydata()[j]
            origen, mm, rumbo, seq = mapa.haces[i][j]
            haz_seleccionado.set_data(*zip(origen, punto))
            lado = ("izquierdo", "derecho")[i]
            lectura.set(f"ToF {lado} · {mm} mm · rumbo {rumbo:.1f}° · trama {seq}")
        else:
            haz_seleccionado.set_data([], [])
            lectura.set("Clic en un punto ToF para ver el haz.")
        canvas.draw_idle()

    canvas.mpl_connect("button_press_event", inspeccionar)

    capas = {serie: tk.BooleanVar(value=True) for serie in (ruta, ecos, izquierdo, derecho)}

    def aplicar_filtros():
        for serie, mostrar in capas.items():
            serie.set_visible(mostrar.get())
        haz_seleccionado.set_data([], [])
        lectura.set("Clic en un punto ToF para ver el haz.")
        visibles = [serie for serie in capas if serie.get_visible()]
        if ax.get_legend():
            ax.get_legend().remove()
        if visibles:
            ax.legend(handles=visibles, loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, facecolor=panel, edgecolor=borde, labelcolor=claro)
        dibuja()

    for serie, mostrar in capas.items():
        ttk.Checkbutton(filtros, text=serie.get_label(), variable=mostrar,
                        command=aplicar_filtros).pack(side="left")
    ttk.Checkbutton(filtros, text="Ocultar puntos atravesados", variable=depurar,
                    command=aplicar_filtros).pack(side="left")

    def ciclo():
        nonlocal n
        nuevo = False
        fallo = ""
        if enlace:
            lineas, ultima, fallo = enlace.recibir()
            for linea in lineas:
                nuevo |= mapa.recibe(linea)
            reciente = not fallo and time.monotonic()-ultima < 1
        else:
            n += 1
            nuevo = mapa.recibe(demo(n))
            reciente = True
        for etiqueta, sensor in zip(indicadores, mapa.salud if reciente else "NNNNNNNN"):
            etiqueta.configure(foreground=colores_salud[sensor])
        if nuevo:
            estado.set(mapa.estado)
            dibuja()
        listo = conexion and reciente and mapa.modo == "QUIETO"
        inicio.config(state="normal" if listo else "disabled")
        for boton, orden in botones:
            habilitado = conexion and reciente and (listo or (mapa.modo != "ALTO" and orden.startswith("POTENCIA ")))
            boton.config(state="normal" if habilitado else "disabled")
        if not reciente:
            aguja.set_visible(False)
            ubicacion.set_text("Sin telemetría")
            canvas.draw_idle()
        if not reciente:
            estado.set(fallo or "Sin telemetría reciente")
        root.after(120, ciclo)

    def guardar(figura=fig, nombre="ExploraBot-mapa.png"):
        from tkinter.filedialog import asksaveasfilename
        ruta_png = asksaveasfilename(defaultextension=".png", filetypes=[("Imagen PNG", "*.png")],
                                     initialfile=nombre)
        if ruta_png:
            figura.savefig(ruta_png, dpi=180, bbox_inches="tight", pad_inches=0.12)

    def renderizar():
        nubes = [nube.vista(depurar.get()) for nube in (mapa.ecos, *mapa.tof)]
        centros, clases = fusionar_observaciones(nubes)
        if not len(centros):
            messagebox.showinfo("Mapa final", "Aún no hay impactos disponibles para renderizar.")
            return
        from matplotlib.collections import PolyCollection

        ventana = tk.Toplevel(root)
        ventana.title("ExploraBot · Mapa final")
        final = Figure(figsize=(8, 7), facecolor=fondo, layout="constrained")
        eje = final.subplots()
        eje.set_facecolor(panel)
        eje.set_aspect("equal")
        eje.set(xlabel="Este (mm)", ylabel="Norte magnético (mm)")
        eje.set_title(f"Mapa final · Celdas de {CELDA_RENDER_MM} mm", color=cian)
        eje.tick_params(colors=tenue)
        eje.xaxis.label.set_color(tenue)
        eje.yaxis.label.set_color(tenue)
        esquinas = np.array([[-1,-1], [1,-1], [1,1], [-1,1]]) * (CELDA_RENDER_MM / 2)
        celdas = []
        for clase, color, etiqueta in ((0, "#657e88", "Un impacto"),
                                       (1, "#418fa3", "Repetido por un sensor"),
                                       (2, cian, "Coinciden varios sensores")):
            cuadros = centros[clases == clase, None, :] + esquinas
            if len(cuadros):
                capa = PolyCollection(cuadros, facecolors=color, edgecolors="none", label=etiqueta)
                eje.add_collection(capa)
                celdas.append((clase, capa))
        camino = np.asarray(mapa.camino).reshape(-1, 2)
        recorrido = camino[np.isfinite(camino).all(axis=1)]
        if len(camino) and ruta.get_visible():
            eje.plot(*camino.T, color=claro, linewidth=.9, label="Trayectoria")
        eje.plot(0, 0, "+", color="coral", label="Inicio")
        eje.set_axisbelow(True)
        eje.grid(color=borde, linewidth=.5, alpha=.4)
        final.supxlabel("El fondo indica ausencia de impactos visibles", fontsize=9, color=tenue)
        lienzo = FigureCanvasTkAgg(final, master=ventana)
        lienzo.get_tk_widget().pack(fill="both", expand=True)
        barra_final = ttk.Frame(ventana)
        barra_final.pack()
        enfocar = tk.BooleanVar(ventana, value=bool(len(recorrido)))
        aislados = tk.BooleanVar(ventana, value=True)

        def actualizar_render():
            for clase, capa in celdas:
                capa.set_visible(clase != 0 or aislados.get())
            if enfocar.get() and len(recorrido):
                puntos, margen = recorrido, 350
            else:
                visibles = centros if aislados.get() else centros[clases != 0]
                puntos = np.vstack((visibles, recorrido, [[0, 0]]))
                margen = max(CELDA_RENDER_MM, np.ptp(puntos, axis=0).max() * .05)
            minimo, maximo = puntos.min(axis=0) - margen, puntos.max(axis=0) + margen
            eje.set_xlim(minimo[0], maximo[0])
            eje.set_ylim(minimo[1], maximo[1])
            elementos, _ = eje.get_legend_handles_labels()
            eje.legend(handles=[e for e in elementos if e.get_visible()], loc="upper center",
                       bbox_to_anchor=(.5, -.10), ncol=2, facecolor=panel, edgecolor=borde,
                       labelcolor=claro)
            lienzo.draw_idle()

        ttk.Checkbutton(barra_final, text="Encuadrar recorrido", variable=enfocar,
                        command=actualizar_render).pack(side="left")
        ttk.Checkbutton(barra_final, text="Mostrar impactos únicos", variable=aislados,
                        command=actualizar_render).pack(side="left")
        ttk.Button(barra_final, text="Guardar PNG",
                   command=lambda: guardar(final, "ExploraBot-final.png")).pack(side="left")
        actualizar_render()

    ttk.Button(barra, text="Renderizar mapa", command=renderizar).pack(side="left")
    ttk.Button(barra, text="Guardar mapa", command=guardar).pack(side="left")
    modos = (("Seguir robot", seguir), ("Encuadrar pista", centrar), ("Robot al centro", relativa))

    def vista(boton):
        if boton.get():
            for _, otro in modos:
                if otro is not boton:
                    otro.set(False)
        dibuja()

    for titulo, boton in modos:
        ttk.Checkbutton(barra, text=titulo, variable=boton,
                        command=lambda b=boton: vista(b)).pack(side="left")

    def cerrar():
        if enlace:
            enlace.cerrar()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", cerrar)
    ciclo()
    root.mainloop()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("puerto", nargs="?")
    g.add_argument("--demo", action="store_true")
    ejecutar(p.parse_args().puerto)
