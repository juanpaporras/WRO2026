"""Pruebas de la lectura del mosaico de ESP32.py, en la PC (sin robot ni cámara).

Correr desde la carpeta del proyecto:
    python pruebas/test_lectura.py

Simula lo que manda la HuskyLens (recuadros x, y, ancho, alto, ID) con la geometría de la cámara
(GEOMETRÍA abajo: cámbiala si mueves la cámara) y revisa:
  1. leer_grid: un cuadro -> 12 casillas (blancos por posición, recuadros partidos, bloques a medias, ruido).
  2. Votación: varios cuadros, algunos malos -> lectura final y cuántos cuadros tarda (tiempo estimado).
Usa los valores de calibración que tenga ESP32.py en ese momento.
Sale con código 1 si algo baja del mínimo esperado.
"""
import os
import random
import sys
import types

# ---------------------------------------------------------------------------
# Cargar ESP32.py sin el hardware (stubs de machine, pyhuskylens, pupremote)
# ---------------------------------------------------------------------------
class _Stub:
    def __init__(self, *a, **k): pass
    def __call__(self, *a, **k): return self
    def __getattr__(self, n): return _Stub()

for nombre in ("machine", "pyhuskylens", "pupremote"):
    mod = types.ModuleType(nombre)
    mod.SoftI2C = mod.Pin = mod.PWM = mod.HuskyLens = mod.PUPRemoteSensor = _Stub
    mod.SPIKE_ULTRASONIC = 0
    sys.modules[nombre] = mod

RUTA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ESP32.py")
fuente = open(RUTA, encoding="utf-8").read()
fuente = fuente.split("import time\nPAUSA_HUSKY_MS")[0]   # solo la parte de lectura (sin el main)
E = {}
exec(fuente, E)

# ---------------------------------------------------------------------------
# GEOMETRÍA de la cámara (coordenadas HuskyLens 320x240), medida de una foto de la pantalla.
# Cámbiala con lo que imprima el diagnóstico del ESP32 si mueves la cámara.
# ---------------------------------------------------------------------------
CENTRO = 160
FILA_Y = (58, 97, 150)    # centro de cada fila
ANCHO = (29, 37, 44)      # ancho de un bloque en cada fila
ALTO = (16, 25, 40)       # alto de un bloque en cada fila
PASO = 1.5                # distancia entre columnas / ancho de bloque

ID_DE_COLOR = {1: 1, 2: 2, 3: 3, 5: 4}   # color -> primer ID de la HuskyLens (el blanco no tiene)
MS_POR_CUADRO = 110       # estimado: LEER_CADA_MS + lo que tarda hl.get() por I2C

class Bloque:
    def __init__(self, x, y, w, h, ID):
        self.x, self.y, self.width, self.height, self.ID = int(x), int(y), int(w), int(h), ID

def simular(grid, dx=0, dy=0, partir=0.0, parcial=0.0, perder=0.0, ruido=False):
    """Recuadros que mandaría la HuskyLens para 'grid' (12 colores, 4 = blanco no se ve).
    partir: prob. de que un bloque salga en 2 recuadros; parcial: de que se marque solo la mitad;
    perder: de que no se vea; ruido: agrega un bloque de la pista junto al mosaico."""
    bl = []
    for k, col in enumerate(grid):
        if col == 4 or random.random() < perder:
            continue
        r, c = divmod(k, 4)
        x = CENTRO + dx + (c - 1.5) * PASO * ANCHO[r] + random.uniform(-2, 2)
        y = FILA_Y[r] + dy + random.uniform(-2, 2)
        w = ANCHO[r] + random.uniform(-2, 2)
        h = ALTO[r] + random.uniform(-2, 2)
        ID = ID_DE_COLOR[col] + random.choice([0, 4])      # dos tonos aprendidos por color
        p = random.random()
        if p < partir:
            bl.append(Bloque(x, y - h / 4 - 1, w, h / 2 - 1, ID))
            bl.append(Bloque(x, y + h / 4 + 1, w, h / 2 - 1, ID))
        elif p < partir + parcial:
            bl.append(Bloque(x + random.choice([-1, 1]) * w / 4, y, w / 2, h, ID))
        else:
            bl.append(Bloque(x, y, w, h, ID))
    if ruido:
        r = random.randrange(3)
        lado = random.choice([-1, 1])
        bl.append(Bloque(CENTRO + lado * 2.6 * PASO * ANCHO[r], FILA_Y[r], ANCHO[r], ALTO[r],
                         random.choice([1, 2, 3])))
    random.shuffle(bl)
    return bl

def mosaico_al_azar():
    while True:
        g = [random.choice([1, 2, 3, 4]) for _ in range(12)]
        g[random.randrange(12)] = 5
        if sum(c != 4 for c in g) >= 4:
            return g

def un_cuadro(g, **kw):
    r = E["leer_grid"](simular(g, **kw))
    return None if r is None else [c for _, c in r]

def leer_con_votos(g, max_cuadros, **kw):
    """Igual que leer_husky en el ESP32. Devuelve (grid final, cuadros usados, confiable)."""
    E["borrar_lectura"]()
    for n in range(1, max_cuadros + 1):
        if E["descartar"] > 0:
            E["descartar"] -= 1
            continue
        nuevo = E["leer_grid"](simular(g, **kw))
        if nuevo is None:
            continue
        for casilla, color in nuevo:
            E["votos"][casilla][color] += 1
        E["cuadros_validos"] += 1
        E["grid"], E["dudosas"] = E["resolver_grid"]()
        if E["lectura_confiable"]():
            return E["grid"], n, True
    return E["grid"], max_cuadros, False

fallas = []

def revisar(nombre, bien, total, minimo):
    pct = 100.0 * bien / total
    estado = "OK " if pct >= minimo else "MAL"
    print("{} {:62s} {:4d} de {:4d} ({:5.1f} %, mínimo {} %)".format(estado, nombre, bien, total, pct, minimo))
    if pct < minimo:
        fallas.append(nombre)

random.seed(2026)

# 1. Un solo cuadro ---------------------------------------------------------
print("1. UN CUADRO (leer_grid)")
FOTO = [3, 3, 2, 1, 4, 2, 4, 1, 2, 4, 1, 4]
casos_fijos = [
    ("mosaico de la foto", FOTO),
    ("sin blancos", [1, 2, 3, 1, 2, 5, 3, 3, 3, 1, 2, 1]),
    ("columna 0 toda blanca", [4, 2, 3, 1, 4, 5, 3, 3, 4, 1, 2, 1]),
    ("columna 3 toda blanca", [1, 2, 3, 4, 2, 5, 3, 4, 3, 1, 2, 4]),
    ("fila 1 toda blanca", [4, 4, 4, 4, 2, 5, 3, 3, 3, 1, 2, 1]),
    ("fila 2 toda blanca", [1, 2, 3, 1, 4, 4, 4, 4, 3, 1, 2, 1]),
    ("ajedrez", [1, 4, 3, 4, 4, 5, 4, 3, 3, 4, 2, 4]),
]
for nombre, g in casos_fijos:
    n = 50
    revisar(nombre + " (cámara corrida, recuadros partidos)",
            sum(un_cuadro(g, dx=random.uniform(-10, 10), dy=random.uniform(-4, 4), partir=0.3) == g
                for _ in range(n)), n, 100)
n = 500
revisar("al azar, limpio", sum(un_cuadro(g) == g for g in (mosaico_al_azar() for _ in range(n))), n, 99)
revisar("al azar, partidos", sum(un_cuadro(g, partir=0.3) == g for g in (mosaico_al_azar() for _ in range(n))), n, 99)
revisar("al azar, 15 % a medias (UN cuadro; la votación lo corrige)",
        sum(un_cuadro(g, parcial=0.15) == g for g in (mosaico_al_azar() for _ in range(n))), n, 80)
revisar("al azar, con un bloque de ruido al lado",
        sum(un_cuadro(g, ruido=True) == g for g in (mosaico_al_azar() for _ in range(n))), n, 90)

# 2. Votación ----------------------------------------------------------------
print()
print("2. VOTACIÓN (varios cuadros) | límite del hub: {} ms ~ {} cuadros".format(
    2500, 2500 // MS_POR_CUADRO))
MAX_CUADROS = 2500 // MS_POR_CUADRO
escenarios = [
    ("cámara buena", dict(partir=0.1)),
    ("luz dispareja: 15 % a medias, 10 % partidos", dict(parcial=0.15, partir=0.1)),
    ("difícil: 25 % a medias, 5 % se pierden, ruido", dict(parcial=0.25, perder=0.05, ruido=True)),
]
for nombre, kw in escenarios:
    n = 300
    bien = confiables = 0
    cuadros = []
    for _ in range(n):
        g = mosaico_al_azar()
        dx, dy = random.uniform(-10, 10), random.uniform(-4, 4)
        final, usados, ok = leer_con_votos(g, MAX_CUADROS, dx=dx, dy=dy, **kw)
        bien += (final == g)
        confiables += ok
        if ok:
            cuadros.append(usados)
    cuadros.sort()
    medio = cuadros[len(cuadros) // 2] if cuadros else MAX_CUADROS
    peor = cuadros[int(len(cuadros) * 0.95)] if cuadros else MAX_CUADROS
    revisar(nombre + ": lectura correcta", bien, n, 97)
    print("      confiable antes del límite: {} de {} | cuadros típicos: {} (~{} ms), 95 %: {} (~{} ms)".format(
        confiables, n, medio, medio * MS_POR_CUADRO, peor, peor * MS_POR_CUADRO))

print()
if fallas:
    print("FALLARON:", ", ".join(fallas))
    sys.exit(1)
print("Todo bien.")
