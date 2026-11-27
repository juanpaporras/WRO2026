from machine import SoftI2C, Pin, PWM
from pyhuskylens import HuskyLens
from pupremote import PUPRemoteSensor, SPIKE_ULTRASONIC
import asyncio
import sys

# =====================================
# CONFIG
# =====================================
FILAS = 3
COLS = 4
N = FILAS * COLS          # 12 casillas
AREA_MIN = 300            # ignora manchas pequeñas (ajusta según tu distancia)
PINES_PROHIBIDOS = (21, 22)   # los usa la HuskyLens (I2C)

# =====================================
# SERVO
# =====================================
# Velocidad de cada servo en grados por segundo. Pin que no esté aquí = salto directo.
VELOCIDAD = {20: 450}   # Calibrar: más bajo = más lento y suave (el servo da máx ~430 °/s a 4.8 V)
PASO_MS = 10            # cada cuánto avanza la rampa

class ServomotorPosicional:
    def __init__(self, pin_num, freq=50):
        self.pwm = PWM(Pin(pin_num), freq=freq)
        self.pulso_min_us = 500
        self.pulso_max_us = 2500
        self.rango_angular = 270.0
        self.vel = VELOCIDAD.get(pin_num, 0)
        self.actual = None      # None = posición desconocida (recién creado o eje suelto)
        self.objetivo = None
        self.pwm.duty_u16(0)

    def _aplicar(self, g):
        pulso_us = self.pulso_min_us + (g / self.rango_angular) * (self.pulso_max_us - self.pulso_min_us)
        self.pwm.duty_u16(int((pulso_us / 20000.0) * 65535))

    def mover_a_posicion(self, grados):
        g = max(0, min(self.rango_angular, grados))
        self.objetivo = g
        # Sin posición conocida o sin rampa: salta directo. Si no, paso() lo lleva poco a poco.
        if self.actual is None or self.vel <= 0:
            self.actual = g
            self._aplicar(g)

    def paso(self):
        """Avanza la rampa un poco hacia el objetivo (lo llama mover_servos)."""
        if self.actual is None or self.objetivo is None or self.actual == self.objetivo:
            return
        d = self.vel * PASO_MS / 1000
        if abs(self.objetivo - self.actual) <= d:
            self.actual = self.objetivo
        elif self.objetivo > self.actual:
            self.actual += d
        else:
            self.actual -= d
        self._aplicar(self.actual)

    def liberar_eje(self):
        self.pwm.duty_u16(0)
        self.actual = None
        self.objetivo = None

servos = {}   # pin -> servo

async def mover_servos():
    while True:
        for m in servos.values():
            m.paso()
        await asyncio.sleep_ms(PASO_MS)

# =====================================
# HUSKYLENS
# =====================================
i2c = SoftI2C(scl=Pin(21), sda=Pin(22), freq=100000)
DIR_HUSKY = 0x32          # dirección I2C de la HuskyLens (50)
husky_ok = 0              # diagnóstico: 0 = la HuskyLens todavía no aparece en el I2C
husky_error = 0           # diagnóstico: 1 = la última lectura de la HuskyLens dio error
hl = None                 # se crea en conectar_husky() cuando la HuskyLens ya arrancó

def conectar_husky():
    """Crea la HuskyLens SOLO si ya responde en el I2C. Con el ESP32 alimentado por el hub,
    el ESP32 arranca antes que la HuskyLens (tarda unos segundos en encender): si se crea
    antes, la HuskyLens nunca contesta. Devuelve True si quedó conectada."""
    global hl, husky_ok
    encontrados = i2c.scan()
    if DIR_HUSKY not in encontrados:
        husky_ok = 0
        return False
    try:
        hl = HuskyLens(i2c)
        hl.mode_color_recognition()   # quita esta línea si ya lo dejas fijo en la HuskyLens
        husky_ok = 1
        print("HuskyLens conectada, I2C:", encontrados)
        return True
    except Exception as e:
        sys.print_exception(e)
        hl = None
        husky_ok = 0
        return False

# Cuadrícula armada casilla por casilla con varios cuadros (0 = casilla aún no vista)
grid = [0] * N
grid_ok = 0   # 1 = ya se vieron las 12 casillas desde el último borrado (se queda en 1)
descartar = 0 # cuadros que se ignoran después de un borrado (pudieron tomarse con el robot en movimiento)
CUADROS_DESCARTE = 1   # Calibrar: súbelo si la lectura sale mal por tomarse justo al frenar
PIN_BORRAR = 200       # orden especial del hub: borrar la lectura (debe ser IGUAL en Funciones_ESP32.py)

def borrar_lectura():
    """El hub la pide cuando el robot ya está quieto frente al mosaico: desde aquí,
    la primera lectura completa queda guardada aunque los siguientes cuadros salgan incompletos."""
    global grid, grid_ok, descartar
    grid = [0] * N
    grid_ok = 0
    descartar = CUADROS_DESCARTE

def attr(b, *names):
    for n in names:
        if hasattr(b, n):
            return int(getattr(b, n))
    return 0

bloques_vistos = 0   # diagnóstico: bloques que pasaron el filtro AREA_MIN en la última lectura
bloques_total = 0    # diagnóstico: bloques que mandó la HuskyLens (sin filtrar)

# Varios tonos por color: en la HuskyLens se aprenden IDs extra (ej. ID6 = el amarillo que se ve
# casi blanco, ID7 = el azul claro de la fila de arriba) y aquí se dice a qué color equivalen.
# 1 = Amarillo, 2 = Azul, 3 = Verde, 4 = Blanco, 5 = Rojo
COLOR_DE_ID = {6: 1, 7: 2, 8: 3, 9: 4}   # Calibrar: ID extra -> color (los que no uses no estorban)

MIN_BLOQUES = 6     # Calibrar: con menos bloques que esto el cuadro no se usa
# Zona de la imagen donde está el mosaico (la HuskyLens da x 0-320, y 0-240).
# Lo que tenga su centro fuera se ignora (partes del robot abajo, bloques de la pista a los lados).
ZONA_X = (0, 320)    # Calibrar: (mínimo, máximo)
ZONA_Y = (0, 240)    # Calibrar: (mínimo, máximo) -> bajar el máximo si detecta partes del robot abajo
SEPARACION = 0.5     # Calibrar: dos centros a más de (SEPARACION x tamaño de un bloque) = filas/columnas distintas
FUERA = 0.6          # Calibrar: bloque en la punta de una fila que se sale de las otras más de FUERA x (espacio entre columnas) = ruido
UNIDOS = 1.5        # Calibrar: bloque más ancho/alto que UNIDOS x lo normal = varios bloques del mismo color juntos

def _mediana(v):
    v = sorted(v)
    return v[len(v) // 2]

def _cortes(valores, separacion):
    """Fronteras entre grupos (filas o columnas): donde hay un salto grande entre centros."""
    v = sorted(valores)
    return [(v[k] + v[k + 1]) / 2 for k in range(len(v) - 1) if v[k + 1] - v[k] > separacion]

def _indice(valor, cortes):
    i = 0
    for c in cortes:
        if valor > c:
            i += 1
    return i

def _quitar_sobrantes(partidos, alto):
    """Hay más de 12 bloques (ruido: partes del robot, bloques de la pista junto al mosaico).
    NO se eligen por tamaño (en perspectiva la fila de arriba se ve más chica que el ruido):
    - Se separan filas por altura; si salen más de 3, se quitan las que tienen menos bloques.
    - En una fila con más de 4, se quita el bloque de la punta que más se sale
      del ancho que ocupan las otras filas."""
    cy = _cortes([t[1] for t in partidos], SEPARACION * alto)
    filas = [[] for _ in range(len(cy) + 1)]
    for t in partidos:
        filas[_indice(t[1], cy)].append(t)
    while len(filas) > FILAS:
        filas.remove(min(filas, key=len))
    for f in filas:
        f.sort(key=lambda t: t[0])
        otras = [t[0] for g in filas if g is not f and len(g) <= COLS for t in g]
        if not otras:
            otras = [t[0] for g in filas if g is not f for t in g]
        while len(f) > COLS:
            if otras:
                fuera_izq = min(otras) - f[0][0]
                fuera_der = f[-1][0] - max(otras)
            else:
                m = _mediana([t[0] for t in f])
                fuera_izq = m - f[0][0]
                fuera_der = f[-1][0] - m
            f.pop(-1 if fuera_der >= fuera_izq else 0)
    # Aunque la fila no tenga de más (puede faltar un bloque real y estar el ruido en su lugar):
    # una punta que se sale del ancho de las otras filas más de FUERA x (espacio entre columnas) es ruido
    # Espacio entre columnas: de las filas con sus 4 bloques (una fila incompleta tiene huecos
    # y daría un espacio doble). Si no hay ninguna, de todas.
    llenas = [f for f in filas if len(f) == COLS] or [f for f in filas if len(f) >= 2]
    saltos = [f[k + 1][0] - f[k][0] for f in llenas for k in range(len(f) - 1)]
    if not saltos:
        return [t for f in filas for t in f]
    paso = _mediana(saltos)
    for f in filas:
        otras = [t[0] for g in filas if g is not f for t in g]
        while f and otras:
            if f[-1][0] - max(otras) > FUERA * paso:
                f.pop()
            elif min(otras) - f[0][0] > FUERA * paso:
                f.pop(0)
            else:
                break
    return [t for f in filas for t in f]

def leer_grid(blocks):
    """Devuelve [(casilla 0-11, color), ...] con las casillas que se ven en este cuadro,
    o None si no se puede saber dónde va cada bloque.
    Ya NO necesita ver las 12: ubica cada bloque por su posición (fila/columna)
    y leer_husky junta varios cuadros hasta completar la cuadrícula."""
    global bloques_vistos, bloques_total
    bloques_total = len(blocks)
    items = []
    for b in blocks:
        x = attr(b, "x")
        y = attr(b, "y")
        w = attr(b, "width", "w")
        h = attr(b, "height", "h")
        i = COLOR_DE_ID.get(attr(b, "ID", "id"), attr(b, "ID", "id"))
        if (w * h >= AREA_MIN and i > 0
                and ZONA_X[0] <= x <= ZONA_X[1] and ZONA_Y[0] <= y <= ZONA_Y[1]):
            items.append((x, y, w, h, i))

    if len(items) < 2:
        bloques_vistos = len(items)
        return None

    # La HuskyLens junta dos bloques iguales pegados en uno solo: se parten según su tamaño
    ancho = _mediana([t[2] for t in items])
    alto = _mediana([t[3] for t in items])
    partidos = []
    for x, y, w, h, i in items:
        nx = max(1, round(w / ancho)) if w > UNIDOS * ancho else 1
        ny = max(1, round(h / alto)) if h > UNIDOS * alto else 1
        for a in range(nx):
            for c in range(ny):
                partidos.append((x - w / 2 + (a + 0.5) * w / nx,
                                 y - h / 2 + (c + 0.5) * h / ny,
                                 w * h / (nx * ny), i))

    bloques_vistos = len(partidos)
    if len(partidos) < MIN_BLOQUES:
        return None

    partidos = _quitar_sobrantes(partidos, alto)
    if len(partidos) < MIN_BLOQUES:
        return None

    if len(partidos) == N:
        # Se ven las 12: como siempre, ordenar por y (4 por fila) y cada fila por x
        partidos.sort(key=lambda t: t[1])
        vistos = []
        for r in range(FILAS):
            fila = sorted(partidos[r * COLS:(r + 1) * COLS], key=lambda t: t[0])
            for c in range(COLS):
                vistos.append((r * COLS + c, min(fila[c][3], 255)))
        return vistos

    # Faltan bloques: filas por los saltos en y. Las columnas NO se sacan de toda la imagen
    # (con la cámara en perspectiva o un poco girada las columnas se ven inclinadas):
    # se toman de las filas que sí tienen sus 4 bloques.
    cy = _cortes([t[1] for t in partidos], SEPARACION * alto)
    if len(cy) != FILAS - 1:
        return None
    filas = [[] for _ in range(FILAS)]
    for t in partidos:
        filas[_indice(t[1], cy)].append(t)

    ref = []   # (y de la fila, [x de sus 4 columnas], tamaño medio de bloque) de las filas completas
    for f in filas:
        if len(f) > COLS:
            return None
        if len(f) == COLS:
            f.sort(key=lambda t: t[0])
            ref.append((sum(t[1] for t in f) / COLS, [t[0] for t in f],
                        sum(t[2] ** 0.5 for t in f) / COLS))
    if not ref:
        return None   # ninguna fila completa: no se sabe dónde están las columnas

    vistos = []
    for r in range(FILAS):
        f = filas[r]
        if len(f) == COLS:
            for c in range(COLS):
                vistos.append((r * COLS + c, min(f[c][3], 255)))
            continue
        if not f:
            continue
        # Centros de columna para esta fila (interpolados entre filas completas si hay dos)
        ym = sum(t[1] for t in f) / len(f)
        if len(ref) == 1 or ref[1][0] == ref[0][0]:
            # Una sola fila completa: sus columnas se agrandan/achican según el tamaño
            # de los bloques de esta fila (en perspectiva, la fila más cercana se ve más ancha)
            esc = (sum(t[2] ** 0.5 for t in f) / len(f)) / ref[0][2]
            medio = sum(ref[0][1]) / COLS
            centros = [medio + (x - medio) * esc for x in ref[0][1]]
        else:
            k = (ym - ref[0][0]) / (ref[1][0] - ref[0][0])
            centros = [a + k * (b - a) for a, b in zip(ref[0][1], ref[1][1])]
        usadas = set()
        for x, y, _, i in f:
            c = min(range(COLS), key=lambda j: abs(x - centros[j]))
            if c in usadas:
                return None   # dos bloques en la misma casilla: cuadro dudoso
            usadas.add(c)
            vistos.append((r * COLS + c, min(i, 255)))
    return vistos

import time
PAUSA_HUSKY_MS = 1500   # Calibrar: tras una orden de servo no se lee la HuskyLens este tiempo
pausa_hasta = 0         # (hl.get() con SoftI2C bloquea el ESP32 y el hub pierde las órdenes)

def pausar_husky():
    global pausa_hasta
    pausa_hasta = time.ticks_add(time.ticks_ms(), PAUSA_HUSKY_MS)

async def leer_husky():
    global grid, grid_ok, husky_error, hl, descartar
    errores_seguidos = 0
    while True:
        if time.ticks_diff(pausa_hasta, time.ticks_ms()) > 0:
            # Se está usando un servo: no bloquear el ESP32 con la cámara
            await asyncio.sleep_ms(20)
            continue
        if hl is None:
            # Todavía no arranca la HuskyLens (o se perdió): reintenta cada 0.5 s
            if not conectar_husky():
                await asyncio.sleep_ms(500)
                continue
        try:
            data = hl.get()
            errores_seguidos = 0
            nuevo = leer_grid(data["blocks"])
            husky_error = 0
            if descartar > 0:
                descartar -= 1   # cuadro posiblemente tomado antes del borrado: no cuenta
            elif nuevo is not None:
                # Cada casilla vista reemplaza su valor; las que no se vieron conservan
                # lo que se leyó en cuadros anteriores (desde el último borrado)
                for casilla, color in nuevo:
                    grid[casilla] = color
                if 0 not in grid:
                    grid_ok = 1
            # grid_ok no vuelve a 0 hasta el próximo borrado
        except Exception as e:
            husky_error = 1
            sys.print_exception(e)
            errores_seguidos += 1
            if errores_seguidos >= 10:   # ~1 s fallando: se vuelve a conectar desde cero
                hl = None
                errores_seguidos = 0
        await asyncio.sleep_ms(100)

# =====================================
# COMANDO ÚNICO "robot"
# Recibe (pin, grados). pin <= 0 = no mover ningún servo.
# Responde (16 bytes, máximo de PUPRemote): (12 casillas, estado, pin_eco, grados_eco)
#   pin_eco, grados_eco = ÚLTIMA orden de servo aplicada (el hub la compara
#                         con lo que mandó y reenvía si no coincide)
#   pin = PIN_BORRAR (200) -> borra la lectura (no mueve servos)
#   estado bit0 = 1 -> hubo una lectura completa desde el último borrado
#   estado bit1 = 1 -> el servo falló
#   estado bits2-5  -> bloques que pasaron el filtro AREA_MIN (0-15)   (diagnóstico)
#   estado bit6 = 1 -> la HuskyLens dio error en la última lectura    (diagnóstico)
#   estado bit7 = 1 -> no se encontró nada en el I2C al arrancar       (diagnóstico)
# =====================================
ultimo_pin = 0
ultimo_grados = 0

async def robot(pin, grados):
    global ultimo_pin, ultimo_grados
    servo_error = 0
    if pin == PIN_BORRAR:
        borrar_lectura()
        ultimo_pin = pin       # eco para que el hub sepa que el borrado llegó
        ultimo_grados = 0
    elif pin > 0:
        pausar_husky()
        try:
            if pin in PINES_PROHIBIDOS:
                raise ValueError("pin no permitido")
            if pin not in servos:
                servos[pin] = ServomotorPosicional(pin)
            if grados < 0:
                servos[pin].liberar_eje()
            else:
                servos[pin].mover_a_posicion(grados)
            ultimo_pin = pin
            ultimo_grados = grados
        except Exception as e:
            sys.print_exception(e)
            servo_error = 1

    estado = (grid_ok + 2 * servo_error + 4 * min(bloques_vistos, 15)
              + 64 * husky_error + 128 * (1 - husky_ok))
    return tuple(grid) + (estado, ultimo_pin, ultimo_grados)

# =====================================
# PUPREMOTE
# =====================================
pr = PUPRemoteSensor(sensor_id=SPIKE_ULTRASONIC, power=True)
pr.add_command("robot", to_hub_fmt="<14Bh", from_hub_fmt="hh")   # debe ser IGUAL en Funciones_ESP32.py

# =====================================
# MAIN
# =====================================
async def main():
    asyncio.create_task(pr.process_async(interval_ms=20))   # revisa al hub cada 20 ms (antes 50)
    asyncio.create_task(leer_husky())
    asyncio.create_task(mover_servos())
    while True:
        print("Conectado:", pr.connected())
        print("Fila 1:", grid[0:4])
        print("Fila 2:", grid[4:8])
        print("Fila 3:", grid[8:12])
        print("Camara completa:", grid_ok, "| casillas vistas:", N - grid.count(0), "de", N)
        # "filtrados" ya cuenta los bloques iguales pegados partidos en varios.
        # Si casi nunca llega a 12: bloques pequeños (bajar AREA_MIN)
        print("Bloques HuskyLens:", bloques_total, "| filtrados (area >=", AREA_MIN, "):", bloques_vistos)
        print("-----")
        await asyncio.sleep(1)

try:
    asyncio.run(main())
finally:
    for m in servos.values():
        m.liberar_eje()
    asyncio.new_event_loop()