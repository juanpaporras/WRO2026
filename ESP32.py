from machine import SoftI2C, Pin, PWM
from pyhuskylens import HuskyLens
from pupremote import PUPRemoteSensor, SPIKE_ULTRASONIC
import asyncio
import sys
import math

# =====================================
# CONFIG
# =====================================
FILAS = 3
COLS = 4
N = FILAS * COLS          # 12 casillas
AREA_MIN = 150            # ignora manchas pequeñas (la fila de arriba mide ~450; ajusta según tu distancia)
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

# Cuadrícula por VOTACIÓN: cada cuadro válido vota un color (o blanco) por casilla y gana el más votado.
# Un cuadro malo (bloque marcado a medias, corrido de columna) queda en minoría y no cambia el resultado.
ROJO = 5
grid = [0] * N             # color ganador de cada casilla (0 = aún sin votos)
votos = [[0] * 6 for _ in range(N)]   # votos[casilla][color 1-5]
grid_ok = 0   # 1 = lectura confiable (ver resolver_grid); desde ahí se congela hasta el próximo borrado
dudosas = 0   # casillas cuyo ganador no llega a CONFIANZA_MIN de los votos
descartar = 0 # cuadros que se ignoran después de un borrado (pudieron tomarse con el robot en movimiento)
cuadros_validos = 0   # cuadros que votaron desde el último borrado (ver CUADROS_MINIMOS)
CUADROS_DESCARTE = 1   # Calibrar: súbelo si la lectura sale mal por tomarse justo al frenar
CUADROS_MINIMOS = 4    # Calibrar: votos mínimos por casilla antes de dar la lectura por buena (~0.1 s c/u)
CONFIANZA_MIN = 0.6    # Calibrar: el ganador de cada casilla necesita esta parte de los votos
LEER_CADA_MS = 70      # Calibrar: pausa entre cuadros de la HuskyLens (menos = más rápido, más carga al ESP32)
PIN_BORRAR = 200       # orden especial del hub: borrar la lectura (debe ser IGUAL en Funciones_ESP32.py)

def borrar_lectura():
    """El hub la pide cuando el robot ya está quieto frente al mosaico: desde aquí se empiezan a juntar votos."""
    global grid, grid_ok, descartar, cuadros_validos, votos, dudosas
    grid = [0] * N
    votos = [[0] * 6 for _ in range(N)]
    grid_ok = 0
    dudosas = 0
    cuadros_validos = 0
    descartar = CUADROS_DESCARTE

def _ganador(v, sin=0):
    """Color (1-5) con más votos, sin contar 'sin'. Empate: gana un color sobre el blanco
    (no ver un bloque es más común que ver uno que no existe)."""
    return max([c for c in range(1, 6) if c != sin], key=lambda c: (v[c], c != BLANCO))

def resolver_grid():
    """Devuelve (grid, dudosas) con el ganador de cada casilla.
    En el mosaico hay EXACTAMENTE un rojo: queda en la casilla con más proporción de votos rojos
    y las demás que ganaron rojo toman su segundo color."""
    g = [0] * N
    for k in range(N):
        if sum(votos[k]):
            g[k] = _ganador(votos[k])
    con_rojo = [k for k in range(N) if votos[k][ROJO] > 0]
    if con_rojo:
        r = max(con_rojo, key=lambda k: votos[k][ROJO] / sum(votos[k]))
        for k in range(N):
            if k == r:
                g[k] = ROJO
            elif g[k] == ROJO:
                g[k] = _ganador(votos[k], sin=ROJO)
    d = 0
    for k in range(N):
        total = sum(votos[k])
        if total and votos[k][g[k]] < CONFIANZA_MIN * total:
            d += 1
    return g, d

def lectura_confiable():
    return (cuadros_validos >= CUADROS_MINIMOS and dudosas == 0
            and 0 not in grid and grid.count(ROJO) == 1)

def attr(b, *names):
    for n in names:
        if hasattr(b, n):
            return int(getattr(b, n))
    return 0

bloques_vistos = 0   # diagnóstico: bloques que pasaron el filtro AREA_MIN en la última lectura
bloques_total = 0    # diagnóstico: bloques que mandó la HuskyLens (sin filtrar)
bloques_diag = []    # diagnóstico: [(x, y, ancho, alto, color, ok)] del último cuadro (ya unidos)
NOMBRE_COLOR = {1: "amarillo", 2: "azul", 3: "verde", 4: "blanco", 5: "rojo"}

# IDs de la HuskyLens: se aprenden en CICLOS de 4 (varios tonos de cada color):
#   ID1 amarillo, ID2 azul, ID3 verde, ID4 rojo, ID5 amarillo, ID6 azul, ID7 verde, ID8 rojo, ...
# El BLANCO NO se aprende: la casilla donde no se ve ningún bloque se pone en blanco por su posición.
# Códigos de color que recibe el hub: 1 = Amarillo, 2 = Azul, 3 = Verde, 4 = Blanco, 5 = Rojo
CICLO_IDS = (1, 2, 3, 5)   # color de ID1, ID2, ID3, ID4 (y se repite)
BLANCO = 4

def color_de_id(id_husky):
    if id_husky <= 0:
        return 0
    return CICLO_IDS[(id_husky - 1) % len(CICLO_IDS)]

MIN_BLOQUES = 4     # Calibrar: con menos bloques (de color) que esto el cuadro no se usa
# Ubicación de casillas SIN ver el blanco: filas y columnas por la posición relativa de los bloques.
PASO_X = 1.5   # Calibrar: distancia entre centros de columnas vecinas / ancho de un bloque (pegados = 1.0)
PASO_Y = 1.7   # Calibrar: distancia entre centros de filas vecinas / alto de un bloque
# Referencia SOLO para desempatar cuando una columna o fila del borde es toda blanca
# (con la posición relativa no se sabe si falta la primera o la última). Calibrar con prueba_camara:
CENTRO_X = 160           # Calibrar: x en la imagen del centro del mosaico (entre la columna 1 y la 2)
FILA_Y = (58, 97, 150)   # Calibrar: y en la imagen del centro de la fila 1, 2 y 3 (estimado de una foto)
# Zona de la imagen donde está el mosaico (la HuskyLens da x 0-320, y 0-240).
# Lo que tenga su centro fuera se ignora (partes del robot abajo, bloques de la pista a los lados).
ZONA_X = (15, 310)   # Calibrar: (mínimo, máximo)
ZONA_Y = (35, 205)   # Calibrar: (mínimo, máximo) -> arriba del mosaico se ve el tapete; abajo, partes del robot
SEPARACION = 0.5     # Calibrar: dos centros a más de (SEPARACION x tamaño de un bloque) = filas/columnas distintas
MARGEN_UNIR = 4     # Calibrar: px; recuadros del MISMO color a esta distancia o menos = pedazos del mismo bloque
                    # (debe ser menor que el espacio entre dos bloques del mosaico en la imagen)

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
    # El ruido en las puntas de una fila (sin que sobren bloques) lo quita _columnas: comparar x crudas
    # entre filas ya no sirve, porque con blancos la fila cercana (más ancha) parece salirse de las otras.
    return [t for f in filas for t in f]

def _unir_recuadros(items):
    """Une los recuadros del MISMO color que se tocan o se enciman (a MARGEN_UNIR px o menos):
    son pedazos de un mismo bloque. items = [(x, y, ancho, alto, color)] con x, y = centro."""
    cajas = [[x - w / 2, y - h / 2, x + w / 2, y + h / 2, i] for x, y, w, h, i in items]
    unido = True
    while unido:
        unido = False
        for a in range(len(cajas)):
            for b in range(a + 1, len(cajas)):
                A = cajas[a]
                B = cajas[b]
                if (A[4] == B[4]
                        and A[0] <= B[2] + MARGEN_UNIR and B[0] <= A[2] + MARGEN_UNIR
                        and A[1] <= B[3] + MARGEN_UNIR and B[1] <= A[3] + MARGEN_UNIR):
                    cajas[a] = [min(A[0], B[0]), min(A[1], B[1]), max(A[2], B[2]), max(A[3], B[3]), A[4]]
                    cajas.pop(b)
                    unido = True
                    break
            if unido:
                break
    return [((c[0] + c[2]) / 2, (c[1] + c[3]) / 2, c[2] - c[0], c[3] - c[1], c[4]) for c in cajas]

def _indices_filas(grupos):
    """grupos = filas detectadas (listas de bloques), de arriba a abajo.
    Devuelve el número de fila (0-2) de cada grupo, o None si no cuadra.
    Un salto de ~2 filas entre dos grupos = en medio hay una fila toda blanca."""
    ys = [sum(t[1] for t in g) / len(g) for g in grupos]
    hs = [sum(t[3] for t in g) / len(g) for g in grupos]
    rel = [0]
    for k in range(1, len(grupos)):
        salto = (ys[k] - ys[k - 1]) / (PASO_Y * (hs[k] + hs[k - 1]) / 2)
        rel.append(rel[-1] + max(1, round(salto)))
    if rel[-1] > FILAS - 1:
        return None
    # Si faltan filas en el borde (todas blancas), se elige el corrimiento más cercano a FILA_Y
    mejor = min(range(FILAS - rel[-1]),
                key=lambda s: sum(abs(ys[k] - FILA_Y[rel[k] + s]) for k in range(len(rel))))
    return [r + mejor for r in rel]

def _columnas(grupos):
    """Devuelve [(grupo, bloque, columna 0-3), ...] o None si no cuadra.
    Cada bloque se ubica por su distancia a CENTRO_X medida en 'pasos' de columna; el paso
    se escala con el ancho de los bloques de su fila (en perspectiva, la fila cercana se ve más ancha)."""
    # Ancho de bloque de cada fila = el MÁS ancho de la fila: un bloque marcado solo en parte
    # (luz dispareja) sale más angosto y no debe achicar la escala
    anchos = [max(t[2] for t in g) for g in grupos]
    # Paso entre columnas (en anchos de bloque) de los bloques vecinos que se ven; si no hay, PASO_X
    razones = []
    for g, w in zip(grupos, anchos):
        g.sort(key=lambda t: t[0])
        for a, b in zip(g, g[1:]):
            r = (b[0] - a[0]) / w
            if r < 1.5 * PASO_X:          # más lejos = hay un blanco en medio: no sirve
                razones.append(r)
    paso = _mediana(razones) if razones else PASO_X
    us = []
    for k, g in enumerate(grupos):
        w = anchos[k]
        for t in g:
            us.append((k, t, (t[0] - CENTRO_X) / (paso * w) + (COLS - 1) / 2))
    # Corrimiento común (por si CENTRO_X está un poco movido): promedio circular de la parte decimal
    s = sum(math.sin(2 * math.pi * u) for _, _, u in us)
    c = sum(math.cos(2 * math.pi * u) for _, _, u in us)
    d = math.atan2(s, c) / (2 * math.pi)
    res = [(k, t, round(u - d), u - d) for k, t, u in us]
    # Los bloques ocupan más de 4 columnas: ruido en una punta (partes del robot, bloques de la pista).
    # Se quita el de la punta más lejos del centro del mosaico, hasta que quepan en 4 columnas.
    while True:
        lo = min(r[2] for r in res)
        hi = max(r[2] for r in res)
        if hi - lo <= COLS - 1:
            break
        res.remove(max(res, key=lambda r: abs(r[3] - (COLS - 1) / 2)))
        if len(res) < MIN_BLOQUES:
            return None
    res = [(k, t, col) for k, t, col, _ in res]
    corr = -lo if lo < 0 else (COLS - 1 - hi if hi > COLS - 1 else 0)
    return [(k, t, col + corr) for k, t, col in res]

def leer_grid(blocks):
    """Devuelve [(casilla 0-11, color), ...] con LAS 12 casillas: las que tienen bloque con su color
    y las vacías como BLANCO (el blanco no se aprende en la HuskyLens). None si el cuadro no sirve.
    Filas y columnas salen de la posición relativa entre los bloques (no hace falta ninguna fila completa)."""
    global bloques_vistos, bloques_total
    global bloques_diag
    bloques_total = len(blocks)
    crudos = []
    for b in blocks:
        i = color_de_id(attr(b, "ID", "id"))
        if i > 0:
            crudos.append((attr(b, "x"), attr(b, "y"), attr(b, "width", "w"), attr(b, "height", "h"), i))

    # Un bloque con luz dispareja sale en varios recuadros del mismo color: se unen en uno
    # (los bloques del mosaico tienen espacio entre ellos, así que no se juntan bloques distintos)
    unidos = _unir_recuadros(crudos)
    partidos = []   # (x, y, ancho, alto, color)
    bloques_diag = []
    for x, y, w, h, i in unidos:
        ok = (w * h >= AREA_MIN and ZONA_X[0] <= x <= ZONA_X[1] and ZONA_Y[0] <= y <= ZONA_Y[1])
        bloques_diag.append((x, y, w, h, i, ok))
        if ok:
            partidos.append((x, y, w, h, i))

    bloques_vistos = len(partidos)
    if len(partidos) < MIN_BLOQUES:
        return None
    alto = _mediana([t[3] for t in partidos])

    partidos = _quitar_sobrantes(partidos, alto)
    if len(partidos) < MIN_BLOQUES or len(partidos) > N:
        return None

    # Filas por los saltos en y (una fila toda blanca no aparece: lo resuelve _indices_filas)
    cy = _cortes([t[1] for t in partidos], SEPARACION * alto)
    if len(cy) > FILAS - 1:
        return None
    grupos = [[] for _ in range(len(cy) + 1)]
    for t in partidos:
        grupos[_indice(t[1], cy)].append(t)

    filas = _indices_filas(grupos)
    if filas is None:
        return None
    cols = _columnas(grupos)
    if cols is None:
        return None

    vistos = {}
    for k, t, col in cols:
        casilla = filas[k] * COLS + col
        if casilla in vistos:
            if vistos[casilla] == min(t[4], 255):
                continue      # dos pedazos del mismo bloque que no se alcanzaron a unir
            return None       # dos colores distintos en la misma casilla: cuadro dudoso
        vistos[casilla] = min(t[4], 255)
    return [(k, vistos.get(k, BLANCO)) for k in range(N)]

import time
PAUSA_HUSKY_MS = 1500   # Calibrar: tras una orden de servo no se lee la HuskyLens este tiempo
pausa_hasta = 0         # (hl.get() con SoftI2C bloquea el ESP32 y el hub pierde las órdenes)

def pausar_husky():
    global pausa_hasta
    pausa_hasta = time.ticks_add(time.ticks_ms(), PAUSA_HUSKY_MS)

async def leer_husky():
    global grid, grid_ok, husky_error, hl, descartar, cuadros_validos, dudosas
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
            elif nuevo is not None and not grid_ok:
                # Cada cuadro vota un color por casilla (blanco = no se vio bloque ahí)
                for casilla, color in nuevo:
                    votos[casilla][color] += 1
                cuadros_validos += 1
                grid, dudosas = resolver_grid()
                if lectura_confiable():
                    grid_ok = 1
            # Con grid_ok = 1 la lectura queda congelada hasta el próximo borrado
        except Exception as e:
            husky_error = 1
            sys.print_exception(e)
            errores_seguidos += 1
            if errores_seguidos >= 10:   # ~1 s fallando: se vuelve a conectar desde cero
                hl = None
                errores_seguidos = 0
        await asyncio.sleep_ms(LEER_CADA_MS)

# =====================================
# COMANDO ÚNICO "robot"
# Recibe (pin, grados). pin <= 0 = no mover ningún servo.
# Responde (16 bytes, máximo de PUPRemote): (12 casillas, estado, pin_eco, grados_eco)
#   pin_eco, grados_eco = ÚLTIMA orden de servo aplicada (el hub la compara
#                         con lo que mandó y reenvía si no coincide)
#   pin = PIN_BORRAR (200) -> borra la lectura (no mueve servos)
#   estado bit0 = 1 -> lectura confiable (votación) desde el último borrado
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
        print("Lectura confiable:", grid_ok, "| cuadros que votaron:", cuadros_validos,
              "| casillas dudosas:", dudosas, "| rojos:", grid.count(ROJO))
        # "filtrados" ya cuenta los bloques iguales pegados partidos en varios.
        # Si casi nunca llega a 12: bloques pequeños (bajar AREA_MIN)
        print("Bloques HuskyLens:", bloques_total, "| filtrados (area >=", AREA_MIN, "):", bloques_vistos)
        # Para calibrar FILA_Y, CENTRO_X, PASO_X/PASO_Y, AREA_MIN y ZONA_X/ZONA_Y (robot en posición de lectura).
        # Ordenados por y (de arriba a abajo) y luego por x.
        for x, y, w, h, i, ok in sorted(bloques_diag, key=lambda t: (t[1], t[0])):
            print("  x={:3d} y={:3d} ancho={:3d} alto={:3d} area={:5d} {:8s}{}".format(
                int(x), int(y), int(w), int(h), int(w * h), NOMBRE_COLOR.get(i, str(i)),
                "" if ok else "  <- IGNORADO (area chica o fuera de ZONA)"))
        print("-----")
        await asyncio.sleep(1)

try:
    asyncio.run(main())
finally:
    for m in servos.values():
        m.liberar_eje()
    asyncio.new_event_loop()