from pybricks.parameters import Port
from pybricks.tools import wait, StopWatch
from pupremote import PUPRemoteHub

ROJO = 5   # 1 = Amarillo, 2 = Azul, 3 = Verde, 4 = Blanco, 5 = Rojo
PIN_BORRAR = 200   # orden especial: el ESP32 borra la lectura de la cámara (debe ser IGUAL en ESP32.py)
ESPERA_RESPUESTA_MS = 80   # Calibrar: tiempo entre mandar una orden y leer la respuesta del ESP32
TIEMPO_CONFIRMAR_MS = 2000 # Calibrar: cuánto se reintenta una orden antes de darla por perdida

pr = None   # se crea en iniciar_esp32()

# =====================================
# INICIALIZACIÓN
# =====================================
def iniciar_esp32():
    """Llamar UNA vez ANTES de run_task(...) (no dentro de Run)."""
    global pr
    pr = PUPRemoteHub(Port.C)
    # Diagnóstico: lo que anuncia el ESP32 -> debe decir ('robot', 16, ...). Si dice 13, el ESP32 tiene el código viejo.
    print("ESP32 anuncia:", pr.pup_device.info()["modes"])
    pr.add_command("robot", to_hub_fmt="<14Bh", from_hub_fmt="hh")   # mismo formato que el ESP32 (ESP32.py)

async def proceso_esp32():
    """Tarea de fondo que procesa las llamadas al ESP32.
    Debe correr en paralelo con Run():
        run_task(multitask(Run(), proceso_esp32(), race=True))"""
    await pr.process_async()

# =====================================
# COMUNICACIÓN
# =====================================
async def _llamar(pin, grados):
    """Devuelve (pin_eco, grados_eco, grid, estado).
    pin_eco/grados_eco = última orden de servo que el ESP32 aplicó de verdad."""
    # Si Run() llama al ESP32 justo al arrancar, proceso_esp32() aún no ha empezado:
    # espera a que process_async esté corriendo antes de llamar.
    while not pr._multitask_loop_running:
        await wait(10)
    d = await pr.call_multitask("robot", pin, grados, wait_ms=ESPERA_RESPUESTA_MS)
    # Formato "14Bh": 12 casillas, estado, pin_eco, grados_eco (16 bytes = máximo de PUPRemote)
    return d[13], d[14], list(d[:12]), d[12]

async def mover_servo(pin, grados, tiempo_ms=TIEMPO_CONFIRMAR_MS):
    """pin = GPIO del ESP32, grados 0-270, -1 suelta el eje.
    Reenvía la orden hasta que el ESP32 confirme que la aplicó o pasen tiempo_ms
    (si el ESP32 está ocupado leyendo la cámara, una orden se puede perder).
    Devuelve True si se confirmó."""
    reloj = StopWatch()
    while reloj.time() < tiempo_ms:
        pin_eco, grados_eco, _, estado = await _llamar(pin, grados)
        if estado & 2:
            # el ESP32 no pudo mover el servo (pin inválido o error de PWM)
            print("ESP32: ERROR al mover servo", pin, grados, "(ver consola del ESP32)")
            return False
        if pin_eco == pin and grados_eco == grados:
            return True                          # orden confirmada
        await wait(50)                           # no llegó: reintenta
    print("ESP32 no confirmó servo", pin, grados, "en", reloj.time(), "ms")
    return False

async def servo(pin, grados, espera_ms=300):
    """Mueve el servo y espera a que llegue (calibrar espera_ms)."""
    await mover_servo(pin, grados)
    await wait(espera_ms)

# =====================================
# CÁMARA
# =====================================
def color_mas_repetido(lista):
    """Devuelve (color, veces, empate).
    Si hay empate, 'color' es el primero que aparece en la lista
    (arriba, luego abajo, luego centro) y empate = True."""
    cuentas = {}
    for c in lista:
        cuentas[c] = cuentas.get(c, 0) + 1
    maximo = max(cuentas.values())
    empatados = [c for c in cuentas if cuentas[c] == maximo]
    return empatados[0], maximo, len(empatados) > 1

def diagnostico_estado(estado):
    """Traduce el byte 'estado' del ESP32 a texto (ver ESP32.py, comando "robot")."""
    texto = "completa: {} | bloques filtrados: {}".format(estado & 1, (estado >> 2) & 15)
    if estado & 64:
        texto += " | ERROR leyendo la HuskyLens"
    if estado & 128:
        texto += " | NO hay nada en el I2C (cables SDA/SCL o protocolo de la HuskyLens)"
    return texto

async def prueba_camara(veces=60, cada_ms=500):
    """Prueba SIN la PC conectada al ESP32: poner el robot frente al mosaico y mirar la consola
    de Pybricks. Imprime lo que manda el ESP32 cada 'cada_ms' ms.
    'completa: 1' = hubo una lectura completa desde que empezó la prueba (se queda en 1)."""
    await borrar_lectura()
    for _ in range(veces):
        _, _, g, estado = await _llamar(0, 0)
        print("Fila 1:", g[0:4], "Fila 2:", g[4:8], "Fila 3:", g[8:12], "|", diagnostico_estado(estado))
        await wait(cada_ms)

async def borrar_lectura(tiempo_ms=TIEMPO_CONFIRMAR_MS):
    """Le pide al ESP32 que olvide la lectura anterior (pudo tomarse con el robot en movimiento).
    Desde aquí, la PRIMERA lectura completa queda guardada en el ESP32.
    Devuelve True si el ESP32 confirmó el borrado."""
    reloj = StopWatch()
    while reloj.time() < tiempo_ms:
        pin_eco, _, _, _ = await _llamar(PIN_BORRAR, 0)
        if pin_eco == PIN_BORRAR:
            return True
        await wait(30)
    print("ESP32 no confirmó el borrado de la lectura (¿ESP32.py viejo? vuelve a subirlo)")
    return False

MAX_FALTANTES = 2   # Calibrar: casillas sin ver que se aceptan rellenar (más = lectura no confiable)

def rellenar_faltantes(g):
    """Rellena las casillas en 0 (la HuskyLens nunca las vio):
    - Si falta UNA y no se vio el rojo, esa casilla es el rojo (en el mosaico siempre hay uno).
    - Si no, se pone el color más repetido de su mitad (columnas 0-1 = izquierda, 2-3 = derecha)."""
    g = list(g)
    faltan = [k for k in range(12) if g[k] == 0]
    if len(faltan) == 1 and ROJO not in g:
        g[faltan[0]] = ROJO
        return g
    for k in faltan:
        cols = (0, 1) if k % 4 < 2 else (2, 3)
        mitad = [g[f * 4 + c] for f in range(3) for c in cols]
        mitad = [c for c in mitad if c != 0 and c != ROJO]
        if mitad:
            g[k] = color_mas_repetido(mitad)[0]
    return g

TIEMPO_CAMARA_MS = 1000   # Calibrar: tiempo máximo esperando la lectura completa (por intento)

async def leer_camara(timeout_ms=TIEMPO_CAMARA_MS, borrar=True):
    """Espera una lectura completa y devuelve:
    (izquierda, derecha, lado_rojo, color_mas, veces, empate)
    color_mas = color más repetido en el lado SIN rojo.
    borrar=True: primero borra la lectura vieja y usa la primera completa tomada con el robot quieto
    (llamarla con el robot YA detenido frente al mosaico).
    borrar=False: sigue juntando casillas sobre lo que ya leyó el ESP32 (para reintentos).
    Si no hay lectura en timeout_ms (tiempo real), devuelve listas vacías."""
    if borrar:
        await borrar_lectura()
    reloj = StopWatch()
    while True:
        _, _, g, estado = await _llamar(0, 0)      # pin 0 = no mover servo
        if estado & 1:
            break
        if reloj.time() >= timeout_ms:
            # Diagnóstico: lo que mandó el ESP32 aunque la lectura no esté "completa" en este momento
            print("ESP32 sin lectura completa | grid:", g, "|", diagnostico_estado(estado))
            # El ESP32 arma la cuadrícula casilla por casilla: los 0 son casillas que nunca se vieron.
            faltan = g.count(0)
            if faltan > MAX_FALTANTES:
                return [], [], -1, 0, 0, False   # sin lectura
            if faltan > 0:
                g = rellenar_faltantes(g)
                print("Casillas rellenadas:", faltan, "| grid:", g)
            else:
                print("Se usa la última lectura completa del ESP32")
            break
        await wait(50)

    fila1, fila2, fila3 = g[0:4], g[4:8], g[8:12]
    izquierda = fila1[0:2] + fila3[0:2] + fila2[0:2]
    derecha   = fila1[2:4] + fila3[2:4] + fila2[2:4]

    if ROJO in izquierda:
        lado_rojo = 0                  # 0 = izquierda
        lado_sin_rojo = derecha
    elif ROJO in derecha:
        lado_rojo = 1                  # 1 = derecha
        lado_sin_rojo = izquierda
    else:
        return izquierda, derecha, -1, 0, 0, False   # no se vio el rojo

    color_mas, veces, empate = color_mas_repetido(lado_sin_rojo)
    return izquierda, derecha, lado_rojo, color_mas, veces, empate

# Ejemplo de servo (dentro de una función async):
# await servo(19, 30)
# await mover_servo(19, -1)
