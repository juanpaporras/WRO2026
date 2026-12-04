from pybricks.tools import wait, run_task, multitask
from urandom import randint, seed

# Importación de módulos propios organizados
from GyroMovement import hub, left_motor, right_motor, avance, retrocede, retrocede_hasta_pared, avance_hasta_pared, giro, giro_pivot, giro_arco, giro_corto, reset_heading_seguro, avance_preciso
from Line_sensors import diagnostico_espectral_mbc, seguir_linea_distancia, seguir_linea_hasta_interseccion, avance_hasta_linea, seguir_linea_contando_lineas, Registro, retroceder_hasta_linea, retrocede_hasta_linea
from Actuators import (
    motorElevador, motorgarra,
    subir_elevador, subir_elevador_todo, bajar_elevador, subir_elevador_grados,
    bajar_cuadro, subir_cuadro, cerrar_paletas, abrir_paletas,
    abrir_garra, cerrar_garra, cerrar_garra_poquito, abrir_garra_poquito,
    motor_dc_por_grados, motor_dc_por_segundos, bajar_cuadro_poquito,motor_dc_hasta_tope,bajar_elevador_grados,
    estado_inicial_actuadores, CUADRO_ARRIBA,GRADOS_ELEVADOR_POQUITO, GARRA_POQUITO_GRADOS
)
from Extras import boton, advertencia_bateria, medir_trayectos_manual, medir_heading_correction
from GyroMovement import HEADING_CORRECTION
from Funciones_ESP32 import iniciar_esp32, proceso_esp32, leer_camara, prueba_camara

# =============================================================================
# ESTADO DE LA LÓGICA (variables que cambian durante la ruta)
# Coordenadas: 0 = hacia arriba del tapete, 90 = zona de descarga, -90 = cuadrícula de bloques.
# Colores / líneas: 1 = Amarillo, 2 = Azul, 3 = Verde, 4 = Blanco, 5 = Rojo (0 = línea de inicio)
# =============================================================================
colores = {1: 6, 2: 6, 3: 6, 4: 6}   # Bloques que quedan de cada color

posicion_actual = 0          # Línea de color donde está el robot (0 = línea de inicio)
lado_posicion_actual = 0     # 0 es izquierda, 1 es derecha
heading_objetivo = 0         # Rumbo del último movimiento de logica_de_movimiento (0 o 180)
lectura = []                 # Dar valor antes de usar la lógica de resolver lecturas
i = 0                        # Índice de la lectura que se está resolviendo
llevadas = 0                 # Poner 0 antes de usar la lógica

# Cámara (lectura_camara)
izquierda, derecha, lado_rojo = [], [], -1
color_mayoria = None         # Color del lado mayoría (lo calcula reservar_mayoria una sola vez)
mayoria_agarrada = False     # True cuando agarrar_mayoria ya se llevó los 6 bloques (ya no se pueden mover)
                             #   (COMPETENCIA: "camara")

# =============================================================================
# 1. LÓGICA
# =============================================================================

# ---------------------------------------------------------
# LÓGICA DE MOVIMIENTO (seguir la línea vertical contando líneas)
# ---------------------------------------------------------
OFFSET_SEGUIDOR = 6           # Calibrar: offset del borde (izquierda = -5, derecha = +5)
VEL_MOVIMIENTO = 500          # Calibrar: velocidad (mm/s) siguiendo la línea vertical (antes 450; revisar con Ruta_prueba_seguidor que cuente todas las líneas)
VEL_APROX_MOVIMIENTO = 300    # Calibrar: velocidad (mm/s) desde la penúltima línea hasta la línea objetivo
VEL_COMER_GIRANDO = 300       # Calibrar: velocidad MÁXIMA (mm/s) del seguir línea cuando se está comiendo girando (ese avance se come los bloques)
VEL_FINAL_MOVIMIENTO = 200   # Calibrar: velocidad (mm/s) en los últimos mm antes de la línea objetivo (más lento = la detecta en un punto más exacto = montajes más iguales)
DISTANCIA_MONTAJE = 85        # Calibrar: mm que avanza después de la línea cuando tiene que pasarse al otro lado (si es mucho, luego no encuentra la línea al seguirla)
MONTAJE_SIN_CAMBIO = 18       # Calibrar: mm que avanza después de la línea cuando NO tiene que pasarse de lado
# Cambiar de lado en la MISMA línea = la diferencia entre los dos montajes (pasa de una fila a la otra)
EXTRA_MONTAJE_UNA_LINEA = 0   # Calibrar: mm que se suman al montaje cuando el movimiento es de UNA sola línea. Antes 3; ahora cruza
                              #   la última línea a VEL_FINAL_MOVIMIENTO en los dos casos. Volver a subirlo solo si 1 línea sigue quedando corto
DISTANCIA_CAMBIO_LADO = DISTANCIA_MONTAJE - MONTAJE_SIN_CAMBIO   # Calibrar: ~60 mm
VEL_CAMBIO_LADO = 400         # Calibrar (antes 300): mm/s del avance de cambio de lado (avance_preciso: misma distancia con cualquier batería)
DISTANCIA_IGNORAR_LINEA = 50  # Calibrar: mm al arrancar en que no cuenta líneas (la línea de donde sale)
# Arrancar ENTRE dos líneas (posicion_actual = x.5, ej. 2.5 = en la rama entre la 2 y la 3, Ruta 5):
# no hay línea de donde salga, y la siguiente queda cerca (~30 mm del sensor tras girar) -> no se ignora nada
DISTANCIA_IGNORAR_DESDE_MEDIO = 0   # Calibrar: si cuenta de más al arrancar desde el medio (ve la rama), subir un poco (menos de ~25)
POSICION_ENTRE_2_Y_3 = 2.5          # posicion_actual cuando el robot está en la rama entre la línea 2 y la 3
DISTANCIA_SENSOR_EJE = 50     # Calibrar: mm del sensor de línea al eje de las ruedas (el robot gira sobre el eje)
                              #   (lo usan agarrar_mayoria y llevar_a_mosaico_izquierda)

async def logica_de_movimiento(objetivo, lado_posicion_objetivo, distancia_montaje=None, montaje_extra=0, bajar_elevador_al_llegar=False, abrir_garra_al_mover=True):
    # distancia_montaje=None: usa DISTANCIA_MONTAJE / MONTAJE_SIN_CAMBIO según el lado.
    # Si se da un valor, se monta exactamente esa distancia.
    # montaje_extra: mm que se SUMAN al montaje (ej. descarga con llevadas == 2).
    # bajar_elevador_al_llegar=True: al llegar siguiendo la línea baja el elevador todo ANTES de
    #   cualquier giro (se usa después de acomodar_despues_de_comer, que lo deja arriba).
    # abrir_garra_al_mover=False: NO abre la garra mientras se mueve (se usa después de agarrar_mayoria,
    #   que ya lleva los 6 bloques en la garra).
    global heading_objetivo, lado_posicion_actual, posicion_actual
    # CASO ESPECIAL: 4 por la DERECHA (lado_posicion_objetivo == 0). No se llega siguiendo la línea:
    # va a 4 por la izquierda, gira a 180, retrocede hasta la pared, resetea el heading a 180,
    # avanza hasta la línea y se monta MONTAJE_SIN_CAMBIO (queda del lado de la pared = derecha).
    ya_en_4_derecha = (objetivo == 0 and posicion_actual == 4 and lado_posicion_actual == 1)
    if posicion_actual + objetivo == 4 and lado_posicion_objetivo == 0 and not ya_en_4_derecha:
        if not (objetivo == 0 and lado_posicion_actual == 0):   # si ya está en 4 izquierda, no se mueve
            await logica_de_movimiento(objetivo, 1, bajar_elevador_al_llegar=bajar_elevador_al_llegar, abrir_garra_al_mover=abrir_garra_al_mover)   # 4 por la izquierda (1 != 0 = izquierda); baja antes del giro a 179
        elif bajar_elevador_al_llegar:
            await bajar_elevador()
        await multitask(cerrar_garra_poquito(), giro(179))   # cierra la garra mientras gira
        await retrocede_hasta_pared(-179, 50)                    # Calibrar dc
        await wait (100)                                        # Calibrar: antes 200; subir si el reset del heading sale torcido
        reset_heading_seguro(180)
        montaje = (MONTAJE_SIN_CAMBIO if distancia_montaje is None else distancia_montaje) + montaje_extra
        await avance_hasta_linea(179, esperar_blanco=False, montarse=True, distancia_montaje=montaje, max_dc=40)   # Calibrar max_dc
        heading_objetivo = 180
        posicion_actual = 4
        lado_posicion_actual = 1
        return
    # Se mueve SIGUIENDO la línea vertical por un costado y contando las líneas de color:
    # mirando a 0 por la izquierda (offset -5), mirando a 180 por la derecha (offset +5).
    # Desde el MEDIO (posicion_actual = x.5) el objetivo sale x.5: hay que cruzar la media línea redondeada
    # hacia arriba (0.5 -> 1 línea, 1.5 -> 2 líneas). Desde una línea es igual que antes (1 -> 1, 2 -> 2).
    desde_medio = posicion_actual != int(posicion_actual)
    movimiento = int(abs(objetivo) + 0.5)
    if objetivo > 0: # Si el objetivo es mayor que 0, gira a la derecha
        await giro(0)
        heading_objetivo=0
    elif objetivo < 0: # Si el objetivo es menor que 0, gira a la izquierda:
        await giro(180)
        heading_objetivo=180

    if objetivo != 0: #si la distancia es diferente de 0, sigue la línea contando líneas SIN frenar en las intermedias
        # En la última línea: se monta (pasa al otro lado) o se queda justo en ella
        montarse_final = (lado_posicion_objetivo==0 and heading_objetivo == 0) or (lado_posicion_objetivo!=0 and heading_objetivo == 180)
        # Solo se monta si tiene que pasarse al otro lado de la línea; si no, frena apenas la detecta.
        if distancia_montaje is None:
            distancia_montaje = DISTANCIA_MONTAJE if montarse_final else MONTAJE_SIN_CAMBIO
        distancia_montaje += montaje_extra
        if movimiento == 1:
            # Una sola línea: va despacio y el montaje se queda corto -> se compensa
            distancia_montaje += EXTRA_MONTAJE_UNA_LINEA
        lado_seguidor = "izquierda" if heading_objetivo == 0 else "derecha"
        # Comiendo girando (bajar_elevador_al_llegar): este avance es el que se come los bloques -> más lento
        vel_max = VEL_COMER_GIRANDO if bajar_elevador_al_llegar else VEL_MOVIMIENTO
        seguir = seguir_linea_contando_lineas(
            lado_seguidor, movimiento, heading_objetivo,
            offset=OFFSET_SEGUIDOR,
            distancia_ignorar=DISTANCIA_IGNORAR_DESDE_MEDIO if desde_medio else DISTANCIA_IGNORAR_LINEA,
            montarse=True, distancia_montaje=distancia_montaje,  # Calibrar: distancia para pasar la línea y alinearse con los bloques del otro lado
            vel_crucero_mm_s=min(VEL_MOVIMIENTO, vel_max), vel_aproximacion_mm_s=min(VEL_APROX_MOVIMIENTO, vel_max),
            vel_final_mm_s=min(VEL_FINAL_MOVIMIENTO, vel_max)
        )
        if abrir_garra_al_mover:
            await multitask (seguir, abrir_garra())
        else:
            await seguir   # lleva los bloques de mayoría en la garra: no la abre
        if bajar_elevador_al_llegar:
            await bajar_elevador()   # ya llegó: baja el elevador todo antes de cualquier giro

        if lado_posicion_objetivo==0:
            lado_posicion_actual = 1
        else:
            lado_posicion_actual = 0
        posicion_actual = int(posicion_actual + objetivo)   # int: desde el medio queda 3.0 -> 3 (siempre en una línea)
    else:
        # Misma línea, cambiar de lado: avance recto con gyro de DISTANCIA_CAMBIO_LADO.
        # NO se cuenta la línea: el sensor va ~50 mm delante del eje, así que al girar 180° el
        # sensor ya quedó DEL OTRO LADO de la línea y contaba la siguiente (bajaba/subía una de más).
        if lado_posicion_objetivo == 0 and lado_posicion_actual == 0: #Si tiene que ir a la derecha y el robot está en el lado izquierdo
            await giro(0)
            heading_objetivo = 0
            cambio = avance_preciso(DISTANCIA_CAMBIO_LADO + montaje_extra, vel_mm_s=VEL_CAMBIO_LADO) #Calibrar
            if abrir_garra_al_mover:
                await multitask (cambio, abrir_garra())
            else:
                await cambio
            lado_posicion_actual = 1

        elif lado_posicion_objetivo != 0 and lado_posicion_actual == 1: #Si tiene que ir a la izquierda y el robot está en el lado derecho
            await giro(180)
            heading_objetivo = 180
            cambio = avance_preciso(DISTANCIA_CAMBIO_LADO + montaje_extra, vel_mm_s=VEL_CAMBIO_LADO) #Calibrar
            if abrir_garra_al_mover:
                await multitask (cambio, abrir_garra())
            else:
                await cambio
            lado_posicion_actual = 0

        elif montaje_extra > 0:
            print("logica_de_movimiento: ya está en la posición y lado, NO se aplica el montaje_extra de", montaje_extra)

# --- EJEMPLOS: moverse de la línea 1 a la línea X (X = 2, 3 o 4) ---
# Antes: posicion_actual = 1 (la lógica ya lo lleva; si lo pones a mano, que sea donde está el robot de verdad).
# objetivo = X - posicion_actual  (positivo = sube mirando a 0, negativo = baja mirando a 180)
# lado_posicion_objetivo: 0 = DERECHA (arriba de la línea) | cualquier otro (ej. 1) = IZQUIERDA (abajo de la línea)
#
# 1) SIN CAMBIO (se queda del mismo lado por el que llega; avanza MONTAJE_SIN_CAMBIO después de la línea)
#    Subiendo llega por abajo -> se queda a la IZQUIERDA (abajo):
#        await logica_de_movimiento(3 - posicion_actual, 1)          # 1 -> 3 izquierda
#
# 2) CON CAMBIO (pasa al otro lado de la línea; avanza DISTANCIA_MONTAJE después de la línea)
#    Subiendo pasa a la DERECHA (arriba):
#        await logica_de_movimiento(3 - posicion_actual, 0)          # 1 -> 3 derecha
#    OJO: X = 4 con lado 0 NO sigue la línea hasta ahí: va a 4 izquierda y hace la maniobra de la pared
#    (caso especial de arriba).
#
# 3) HASTA EL MEDIO (el EJE queda sobre la línea, como en agarrar_mayoria)
#    Montarse DISTANCIA_SENSOR_EJE: el sensor va esa distancia delante del eje.
#    Usar lado 1 (así nunca entra al caso especial de 4 derecha; con distancia_montaje dado el lado no cambia el montaje).
#        await logica_de_movimiento(3 - posicion_actual, 1, distancia_montaje=DISTANCIA_SENSOR_EJE)   # 1 -> 3 al medio
#    OJO: la lógica deja lado_posicion_actual = 0 (izquierda), pero el robot está EN EL CENTRO:
#    antes de volver a usar la lógica, pásate a un lado o pon lado_posicion_actual a mano.
#
# Al BAJAR (X < posicion_actual, mira a 180) los lados se invierten:60
#    lado 0 = SIN CAMBIO (se queda a la derecha/arriba) | lado 1 = CON CAMBIO (pasa a la izquierda/abajo).
#    Ej.: de 3 a 1:  await logica_de_movimiento(1 - posicion_actual, 1)   # 3 -> 1 izquierda (con cambio)
#
# Extra: montaje_extra=N suma N mm a cualquiera de los montajes (ej. llevar_a_mosaico_izquierda).

# ---------------------------------------------------------
# RE-REFERENCIAR LADO (el robot quedó corrido en la misma línea)
# ---------------------------------------------------------
# VEL_REFERENCIA_DESCARGA y VEL_AJUSTE_DESCARGA también los usan llevar_a_mosaico_izquierda y agarrar_mayoria
VEL_REFERENCIA_DESCARGA = 100 # Calibrar: mm/s al retroceder buscando la línea (más lento = detecta en un punto más exacto)
VEL_AJUSTE_DESCARGA = 350     # Calibrar (antes 250, antes 150; avance_preciso es igual de exacto más rápido): mm/s del avance fijo después de detectar la línea
BUSQUEDA_LINEA_MM = 130        # Calibrar: mm que re_referenciar_lado busca la línea hacia ATRÁS antes de buscarla adelante (menos que lo que falta a la línea vecina, ~155 mm entre líneas)

async def re_referenciar_lado(lado_posicion_objetivo):
    """Deja el robot EXACTAMENTE en el lado pedido de la línea actual, aunque venga corrido.
    Se usa después de comer cuando el siguiente bloque es en la MISMA línea: agarrar_izquierda deja
    el robot más arriba (derecha) y agarrar_derecha más abajo (izquierda) de lo que cree la lógica.
    Rumbo según el lado donde ESTÁ (mirando hacia afuera de la línea):
    lado actual derecha (arriba) -> mira a 0; lado actual izquierda (abajo) -> mira a 180.
    Como el corrimiento puede dejar el sensor de cualquier lado de la línea, la busca en DOS sentidos:
    1) retrocede hasta BUSQUEDA_LINEA_MM (corto, para no llegar a la línea vecina);
    2) si no la vio, la línea está adelante: avanza hasta 2 * BUSQUEDA_LINEA_MM (vuelve al inicio y sigue).
    En los dos casos termina con el sensor sobre la línea y mirando a heading_ref, y luego avanza
    lo mismo que usaría logica_de_movimiento con ese rumbo:
    - el lado pedido está hacia donde mira -> DISTANCIA_MONTAJE (78 mm)
    - el lado pedido está detrás            -> MONTAJE_SIN_CAMBIO (18 mm)"""
    global heading_objetivo, lado_posicion_actual
    heading_ref = 0 if lado_posicion_actual == 1 else 180
    await giro(heading_ref)
    encontrada = await retroceder_hasta_linea(heading_ref, vel_mm_s=VEL_REFERENCIA_DESCARGA, distancia_max=BUSQUEDA_LINEA_MM)
    if not encontrada:
        # No estaba atrás: el sensor quedó antes de la línea -> buscarla hacia ADELANTE
        # (retroceder_hasta_linea con velocidad negativa avanza)
        print("re_referenciar_lado: línea no está atrás, se busca adelante")
        encontrada = await retroceder_hasta_linea(heading_ref, vel_mm_s=-VEL_REFERENCIA_DESCARGA, distancia_max=2 * BUSQUEDA_LINEA_MM)
    if not encontrada:
        print("re_referenciar_lado: NO encontró la línea en ningún sentido (¿robot muy corrido?)")
    # Igual que montarse_final en logica_de_movimiento
    montarse_final = (lado_posicion_objetivo == 0 and heading_ref == 0) or (lado_posicion_objetivo != 0 and heading_ref == 180)
    await avance_preciso(DISTANCIA_MONTAJE-5 if montarse_final else MONTAJE_SIN_CAMBIO, vel_mm_s=VEL_AJUSTE_DESCARGA)   # Calibrar
    heading_objetivo = heading_ref
    lado_posicion_actual = 1 if lado_posicion_objetivo == 0 else 0

# ---------------------------------------------------------
# LÓGICA DE RECOLECCIÓN (giro a -90, avance recto, agarrar, retroceder lo mismo)
# ---------------------------------------------------------
DISTANCIA_PRIMERA_FILA = 85  # Calibrar: mm a -90 desde la línea vertical hasta agarrar un bloque de la 1ª fila
PASO_COLUMNA = 57            # Calibrar: mm extra por cada fila de bloques más al fondo
DC_RECOLECCION = 55           # Calibrar: potencia MÁXIMA del avance a -90 (al llegar al bloque igual baja a min_dc=30 por la rampa de frenado de avance)
DC_RECOLECCION_RECTO = 40     # Calibrar: potencia del tramo recto a -90 en filas 2 y 3 (sin freno: con más llega al bloque más rápido que en la 1ª fila)
DC_RETROCESO_RECOLECCION = 85 # Calibrar: potencia del retroceso con el bloque (si el bloque se suelta al arrancar, bajarla)
# Tramos cortos: decel_mm por defecto (140) es más largo que el tramo -> nunca llegaba a la potencia pedida.
# Con un decel_mm corto llega a la potencia y frena solo al final (termina igual en min_dc + hold).
DC_PRIMERA_FILA = 70          # Calibrar: potencia máxima del avance a la 1ª fila (antes DC_RECOLECCION = 55)
DECEL_PRIMERA_FILA = 50       # Calibrar: mm de frenado al llegar al bloque de la 1ª fila (si se pasa del bloque, subir)
DECEL_DIAGONAL = 40           # Calibrar: mm de frenado del tramo en diagonal (2ª y 3ª fila)
DC_RETROCESO_DIAGONAL = 70    # Calibrar: potencia del retroceso de la diagonal (no frena, pasa directo al retroceso a la línea)
RETROCESO_AGARRE = 140       # Calibrar: mm EXTRA de retroceso cuando lo que sigue es agarrar (logica_de_comer)
# Filas 2 y 3: avanza a -90 hasta quedar a 1 bloque y el último tramo lo hace en diagonal
HEADING_DIAGONAL_DERECHA = -88   # Calibrar: rumbo del último tramo si el robot está del lado DERECHO de la línea
HEADING_DIAGONAL_IZQUIERDA = -92 # Calibrar: rumbo del último tramo si el robot está del lado IZQUIERDO de la línea
PASO_DIAGONAL = PASO_COLUMNA     # Calibrar: mm del tramo en diagonal (en diagonal puede necesitar un poco más que PASO_COLUMNA)
# Retroceso por DISTANCIA (solo 4 por la derecha = blanco, donde la línea vertical está cortada)
AJUSTE_RETROCESO_4_DERECHA = 30  # Calibrar: mm que se le RESTAN al retroceso en 4 derecha (retrocede con más potencia de la que
                                 #   avanzó y se pasa un poco). Si sigue retrocediendo de más, subir; si queda corto, bajar (puede ser negativo)
# Retroceso SENSADO a la línea vertical (todas las posiciones menos 4 por la derecha, donde la línea está cortada)
FALTA_ANTES_DE_SENSAR = 20   # Calibrar: mm que faltan para la línea cuando empieza a buscarla (más bajo = más rápido;
                             #   si se pasa de la línea, la busca hacia adelante, ver MARGEN_PASADA_LINEA)
DC_RETROCESO_LINEA = 40          # Calibrar: potencia del retroceso buscando la línea vertical
MIN_SENSORES_RETROCESO = 5       # Calibrar: sensores que deben ver la línea para detectarla
AVANCE_DESDE_LINEA = 69          # Calibrar: mm que avanza tras detectar la línea para quedar sobre ella (listo para leerla)
VEL_AVANCE_DESDE_LINEA = 350     # Calibrar (antes 250): mm/s de ese avance (avance_preciso: termina en hold, misma distancia con cualquier batería)
# Si se PASA de la línea (no la vio retrocediendo): la busca hacia adelante
MARGEN_PASADA_LINEA = 120         # Calibrar: mm que retrocede de más (después de FALTA_ANTES_DE_SENSAR) antes de decidir que se pasó de la línea
VEL_BUSCAR_ADELANTE = 100        # Calibrar: mm/s al buscar la línea hacia adelante
MONTAJE_LINEA_ADELANTE = DISTANCIA_MONTAJE - 20   # Calibrar: mm que se pasa de la línea después de verla ADELANTE
                                                  #   (montaje con cambio de lado - 20); reemplaza a AVANCE_DESDE_LINEA en ese caso

async def buscar_linea_atras():
    """Retrocede buscando la línea vertical. Si recorre FALTA_ANTES_DE_SENSAR + MARGEN_PASADA_LINEA sin verla,
    se pasó: la busca hacia ADELANTE y, al verla, se pasa MONTAJE_LINEA_ADELANTE (queda sobre la línea).
    Devuelve:
    - "atras": la vio retrocediendo (el robot queda en el borde de la línea; falta AVANCE_DESDE_LINEA).
    - "adelante": la vio avanzando y ya se montó (queda sobre la línea; NO hace falta AVANCE_DESDE_LINEA).
    - None: no la encontró en ningún sentido."""
    distancia_max = FALTA_ANTES_DE_SENSAR + MARGEN_PASADA_LINEA
    # esperar_blanco=False: busca el negro desde el inicio (si ya está sobre la línea, la detecta de una)
    if await retrocede_hasta_linea(-90, max_dc=DC_RETROCESO_LINEA, min_sensores_linea=MIN_SENSORES_RETROCESO, distancia_max=distancia_max, esperar_blanco=False):
        return "atras"
    # Se pasó: la línea quedó adelante del sensor (retroceder_hasta_linea con velocidad negativa avanza)
    print("retroceso_a_linea: se pasó de la línea, se busca adelante")
    if not await retroceder_hasta_linea(-90, vel_mm_s=-VEL_BUSCAR_ADELANTE, umbral=MIN_SENSORES_RETROCESO, distancia_max=distancia_max + 10):
        print("retroceso_a_linea: NO encontró la línea adelante")
        return None
    await avance_preciso(MONTAJE_LINEA_ADELANTE, vel_mm_s=VEL_BUSCAR_ADELANTE)
    return "adelante"

async def retroceso_a_linea(distancia, extra=0, rampa_inicio=True):
    """Retrocede a -90 hasta la línea vertical: 'distancia' es lo que avanzó recto a -90.
    Retrocede normal el tramo recto menos FALTA_ANTES_DE_SENSAR, luego busca la línea (buscar_linea_atras) y:
    - sin extra: avanza AVANCE_DESDE_LINEA para quedar sobre la línea.
    - con extra (sigue agarrar): retrocede extra - AVANCE_DESDE_LINEA desde donde detectó la línea
      (queda en el mismo punto que con el retroceso por distancia + extra).
    Si la encontró ADELANTE ya quedó sobre la línea (MONTAJE_LINEA_ADELANTE): sin extra no se mueve más,
    con extra retrocede extra completo."""
    # freno=False + dc_final: no se detiene, baja la potencia hasta DC_RETROCESO_LINEA y pasa directo a buscar la línea
    await retrocede(-90, distancia - FALTA_ANTES_DE_SENSAR, max_dc=DC_RETROCESO_RECOLECCION, accel_mm=80, rampa_inicio=rampa_inicio, freno=False, dc_final=DC_RETROCESO_LINEA)
    encontrada = await buscar_linea_atras()
    if encontrada == "adelante":
        if extra > 0:
            await retrocede(-90, extra, max_dc=DC_RETROCESO_RECOLECCION, accel_mm=30, decel_mm=30)   # Calibrar
        return
    if extra > 0:
        # accel_mm/decel_mm cortos: antes accel_mm=80 era más largo que el tramo (~68 mm) y frenaba de golpe a ~77 de potencia
        await retrocede(-90, extra - AVANCE_DESDE_LINEA, max_dc=DC_RETROCESO_RECOLECCION, accel_mm=30, decel_mm=30)   # Calibrar
    else:
        await avance_preciso(AVANCE_DESDE_LINEA, vel_mm_s=VEL_AVANCE_DESDE_LINEA)

async def logica_de_recoleccion(sigue_agarrar=False, fila=None):
    # fila=None: la fila sale de colores[lectura[i]] y se descuenta el bloque (resolver_lecturas).
    # fila=0, 1, 2: usa esa fila directamente y NO toca colores (agarrar_mayoria: el color está reservado en 0).
    # Desde la línea vertical: gira a -90, avanza recto (gyro) hasta la fila del bloque,
    # agarra y retrocede EXACTAMENTE lo mismo para volver a la línea vertical.
    # sigue_agarrar=True: después viene logica_de_comer -> retrocede RETROCESO_AGARRE de más.
    # En la línea 4 NO se suma aquí: logica_de_comer primero baja a la 3 siguiendo la línea
    # (necesita estar sobre ella) y suma el retroceso allá.
    await multitask (cerrar_garra_poquito(), giro(-90))   # Calibrar: antes max_dc=70 (la frenada final no cambia)
    # 4 por la derecha: la línea vertical está cortada -> retroceso por distancia (como antes)
    sensado = not (posicion_actual == 4 and lado_posicion_actual == 1)
    if fila is None:
        avanzar =(6 - colores[lectura[i]]) // 2 #Calcula cuantas filas de bloques hay que avanzar para llegar al bloque objetivo
    else:
        avanzar = fila
    extra = RETROCESO_AGARRE if (sigue_agarrar and posicion_actual != 4) else 0
    if avanzar == 0:
        # 1ª fila: todo recto a -90
        distancia = DISTANCIA_PRIMERA_FILA
        await multitask(avance(-90, distancia, DC_PRIMERA_FILA, decel_mm=DECEL_PRIMERA_FILA), abrir_garra())
        await cerrar_garra_poquito()
        if sensado:
            await retroceso_a_linea(distancia, extra)
        else:
            await retrocede(-90, distancia + extra - AJUSTE_RETROCESO_4_DERECHA, max_dc=DC_RETROCESO_RECOLECCION, accel_mm=80) # Mismo valor que avanzó: vuelve a la línea vertical (+ extra si sigue agarrar)
    else:
        # 2ª y 3ª fila: recto a -90 hasta quedar a 1 bloque, y el último tramo en diagonal
        # (-85 desde el lado derecho, -95 desde el izquierdo). El retroceso deshace los dos tramos al revés.
        heading_diagonal = HEADING_DIAGONAL_DERECHA if lado_posicion_actual == 1 else HEADING_DIAGONAL_IZQUIERDA
        distancia_recta = DISTANCIA_PRIMERA_FILA + PASO_COLUMNA * (avanzar - 1)   #Calibrar: PASO_COLUMNA = distancia entre filas de bloques
        await multitask(avance(-90, distancia_recta, DC_RECOLECCION_RECTO, freno=False), abrir_garra())
        await avance(heading_diagonal, PASO_DIAGONAL, DC_RECOLECCION, decel_mm=DECEL_DIAGONAL, rampa_inicio=False)
        await cerrar_garra_poquito()
        await retrocede(heading_diagonal, PASO_DIAGONAL, max_dc=DC_RETROCESO_DIAGONAL, accel_mm=80, freno=False)
        if sensado:
            await retroceso_a_linea(distancia_recta, extra, rampa_inicio=False)
        else:
            await retrocede(-90, distancia_recta + extra - AJUSTE_RETROCESO_4_DERECHA, max_dc=DC_RETROCESO_RECOLECCION, rampa_inicio=False) # vuelve a la línea vertical (+ extra si sigue agarrar)
    if fila is None:
        colores[lectura[i]] -= 1 #Resta uno a la cantidad de bloques del color objetivo

# ---------------------------------------------------------
# AGARRAR ROJO (cuadro gris arriba a la derecha, desde la posición 4 lado izquierdo)
# ---------------------------------------------------------
ROJO_AVANCE_50 = 130          # Calibrar: mm de avance a 56° hasta que la garra quede sobre el rojo
DECEL_ROJO = 80               # Calibrar: mm de frenado del avance/retroceso al rojo

async def agarrar_rojo(bajar_elevador_al_llegar=False):
    global posicion_actual, lado_posicion_actual
    objetivo = 4 - posicion_actual
    lado_posicion_objetivo = 3 #Va a la posicion 4 y lado izquierdo porque 3 != 0
    await logica_de_movimiento(objetivo, lado_posicion_objetivo, bajar_elevador_al_llegar=bajar_elevador_al_llegar)
    # Ya está sobre la línea vertical (llegó siguiéndola): gira directo hacia el rojo (cierra la garra mientras gira)
    await multitask(cerrar_garra_poquito(), giro(56))
    await multitask (abrir_garra(), avance(56, ROJO_AVANCE_50, max_dc=70, decel_mm=DECEL_ROJO)) #Calibrar para que el robot avance hasta agarrar el rojo
    await cerrar_garra_poquito()
    await retrocede(56, ROJO_AVANCE_50-20, decel_mm=DECEL_ROJO) #Calibrar para que el robot retroceda lo mismo que avanzó para agarrar el rojo
    posicion_actual = 4 #El robot está en la posición 4 y lado izquierdo
    lado_posicion_actual = 0 #El robot está en la posición 4 y lado izquierdo
    # Si después toca comer, logica_de_comer baja a la 3 y gira a -90 (no se come en la 4)

# ---------------------------------------------------------
# AGARRAR MAYORÍA (se come los 4 bloques de las 2 primeras filas)
# ---------------------------------------------------------
MONTAJE_CENTRO_MAYORIA = DISTANCIA_SENSOR_EJE   # Calibrar: mm que se monta después de detectar la línea para que el EJE quede en el centro de ella
VEL_LINEA_MAYORIA = 250        # Calibrar: mm/s del seguir línea a -90 hasta la intersección
AVANCE_COMER_MAYORIA = 125     # Calibrar: mm que avanza a -90 para comerse los 4 bloques de las 2 primeras filas
DC_COMER_MAYORIA = 45          # Calibrar: potencia del retroceso de comer (baja: va empujando bloques con el elevador)


async def agarrar_mayoria(color_mayoria):
    giro_ajuste_mayoria = 8.5
    global posicion_actual, lado_posicion_actual, mayoria_agarrada
    if color_mayoria is None:   # no hubo color válido en el lado mayoría: no se mueve (evita el error None - posicion_actual)
        print("agarrar_mayoria: sin color mayoría, se salta")
        return
    # 1) Va a la línea del color mayoría y queda con el EJE en el CENTRO de la línea (ni arriba ni abajo).
    objetivo = color_mayoria - posicion_actual
    if objetivo != 0:
        # Llega siguiendo la línea vertical: al detectar la línea de color el sensor va DISTANCIA_SENSOR_EJE
        # delante del eje, así que montarse esa distancia deja el eje sobre la línea.
        # lado_posicion_objetivo=1 solo para no entrar al caso especial de "4 por la derecha"; el lado no importa.
        await logica_de_movimiento(objetivo, 1, distancia_montaje=MONTAJE_CENTRO_MAYORIA)
    else:
        # Ya está en esa línea (a un lado): re-referencia con la línea y centra el eje.
        # Mira HACIA AFUERA de la línea (la línea queda detrás del sensor), retrocede hasta verla
        # (el eje queda DISTANCIA_SENSOR_EJE pasado) y avanza esa distancia.
        heading_ref = 0 if lado_posicion_actual == 1 else 180
        await giro (heading_ref)
        await retroceder_hasta_linea (heading_ref, vel_mm_s=VEL_REFERENCIA_DESCARGA)
        await avance_preciso (MONTAJE_CENTRO_MAYORIA, vel_mm_s=VEL_AJUSTE_DESCARGA)
    posicion_actual = color_mayoria
    # lado_posicion_actual: el robot queda EN EL CENTRO (no es ni 0 ni 1). Actualizarlo al terminar la rutina.
    # 2) Gira hacia los bloques mientras sube el elevador y cierra un poco la garra
    await multitask(giro(-90))
    # 3) Sigue la línea de color por el centro hasta la intersección y se monta 20 mm
    await seguir_linea_hasta_interseccion("centro", target_heading=-90, vel_crucero_mm_s=VEL_LINEA_MAYORIA)
    # 4) Baja el elevador, abre la garra, y la cierra poquito mientras sube el elevador
    await multitask(retrocede(-90, 85), bajar_elevador(),abrir_garra())
    await giro_corto(-90-giro_ajuste_mayoria)
    await avance(-90-giro_ajuste_mayoria,50,60)
    await cerrar_garra_poquito()
    await retrocede(-90-giro_ajuste_mayoria,50,60)
    await giro_corto(-90+giro_ajuste_mayoria)
    await abrir_garra()
    await avance(-90+giro_ajuste_mayoria,50,40)
    await cerrar_garra_poquito()
    await retrocede(-90+giro_ajuste_mayoria,50,60)
    await giro_corto(-90)
    await avance(-90,AVANCE_COMER_MAYORIA,DC_COMER_MAYORIA,freno=False)
    await avance_hasta_pared(-90,45)
    await cerrar_garra()
    await retrocede(-88,AVANCE_COMER_MAYORIA+20,freno=False)
    await retrocede_hasta_linea(-90,esperar_blanco=False)
    await retrocede(-88,DISTANCIA_PRIMERA_FILA+PASO_COLUMNA-35,40)
    await giro (180)
    await avance(180,DISTANCIA_CAMBIO_LADO/2-15,40)
    lado_posicion_actual=0
    mayoria_agarrada = True   # desde aquí la lógica ya puede agarrar cualquier bloque (ver mueve_mayoria)

# ---------------------------------------------------------
# RESOLVER LECTURAS (lógica principal del lado con rojo)
# ---------------------------------------------------------
async def   resolver_lecturas():
    global i, llevadas
    contador = 0
    recien_comio = False   # True justo después de logica_de_comer (manera antigua: el robot puede quedar corrido)
    comio_girando = None   # "izquierda" / "derecha": el par se come con comer_girando antes de moverse al siguiente
    for i in range(len(lectura)): #Recorre la lista de lecturas
        if not validar_lectura(i):
            print("No quedan bloques de ningún color")
            break
        # 2º bloque del par y todavía se come (llevadas < 2): ¿manera nueva (siguiente a 2 lugares o más) o antigua?
        segundo_del_par = contador == 1 and llevadas < 2
        come_girando = segundo_del_par and comer_girando_sirve(i)

        if lectura[i] <5: # Si la lectura no es roja

            """
            LOGICA DE MOVIMIENTO HACIA EL COLOR OBJETIVO
            """
            lado_posicion_objetivo = colores[lectura[i]]%2 # Si el bloque es par, el lado objetivo es 0 (DERECHA), si es impar, el lado objetivo es diferente de 0 (IZQUIERDA)

            objetivo = lectura[i] - posicion_actual # Calcula la diferencia entre la posición actual y la posición objetivo, me dice cuanto debo moverme para llegar al color objetivo
            if recien_comio and objetivo == 0:
                # Misma línea después de comer: la agarra dejó el robot corrido -> re-referencia
                # con la línea de color (sirve para el mismo lado y para cambiar de lado)
                await re_referenciar_lado(lado_posicion_objetivo)
            else:
                if comio_girando and objetivo != 0:
                    await comer_girando(comio_girando, objetivo)
                await logica_de_movimiento(objetivo, lado_posicion_objetivo, bajar_elevador_al_llegar=bool(comio_girando))
             # Espera a que el robot esté en la posición correcta y el botón sea presionado para continuar

            """
            LOGICA PARA AVANZAR Y RECOGER EL BLOQUE
            """
            # Retroceso extra solo si después se come a la manera antigua (agarrar_izquierda/derecha).
            # Con comer_girando el robot queda sobre la línea.
            await logica_de_recoleccion(sigue_agarrar=(segundo_del_par and not come_girando))
        else:
            """
            Logica para cuando la lectura es roja
            """
            if comio_girando and 4 - posicion_actual != 0:   # agarrar_rojo va a la línea 4
                await comer_girando(comio_girando, 4 - posicion_actual)
            await agarrar_rojo(bajar_elevador_al_llegar=bool(comio_girando))

        recien_comio = False
        comio_girando = None
        contador += 1
        if contador > 1:
            """
            LOGICA PARA COMER: cada 2 bloques se los come (sin ir a descargar).
            - Siguiente bloque de OTRO color: comer_girando (al empezar la siguiente vuelta, ya sabiendo hacia dónde va).
            - Siguiente del MISMO color (o no hay siguiente): logica_de_comer (agarrar_izquierda/derecha), como antes.
            Con llevadas == 2 (tercer par) termina la lógica: esos 2 quedan en la garra
            y en la ruta se llama llevar_a_mosaico_izquierda().
            """
            if llevadas >= 2:
                break
            agarre = "izquierda" if llevadas == 0 else "derecha"   # el mismo criterio que logica_de_comer
            if come_girando:
                comio_girando = agarre
            elif linea_de(lectura[i]) == 4:
                # 2º bloque en la línea 4 (blanco o rojo) y el siguiente cerca o no hay siguiente:
                # en vez de bajar a la 3 y comer ahí (logica_de_comer), se lo come girando
                # mientras baja a la 3. Llega siguiendo la línea: no queda corrido, no hace falta re_referenciar_lado.
                # Lado de la 3 para que haya distancia para comer (MIN_LUGARES_COMER_GIRANDO = 3):
                # desde 4 derecha -> 3 izquierda (3 lugares; a 3 derecha serían solo 2);
                # desde 4 izquierda (ej. el rojo) -> 3 izquierda (2 lugares, lo más lejos posible en la 3).
                if abs(lugar(posicion_actual, lado_posicion_actual) - lugar(3, 1)) >= MIN_LUGARES_COMER_GIRANDO:
                    lado_3 = 0   # lado_posicion_objetivo 0 = 3 derecha
                else:
                    lado_3 = 1   # lado_posicion_objetivo != 0 = 3 izquierda
                await comer_girando(agarre, -1)
                await logica_de_movimiento(-1, lado_3, bajar_elevador_al_llegar=True)
            else:
                await logica_de_comer()
                recien_comio = True
            llevadas += 1
            contador = 0

# =============================================================================
# 2. COMER
# =============================================================================
GIRO_COMER = 22

async def agarrar_izquierda():
    from Line_sensors import retrocede_hasta_linea   # aquí y no arriba: evita el import circular
    await giro (-90- GIRO_COMER)
    await multitask (abrir_garra(),subir_elevador_grados(125, 100))
    await multitask(giro(-90), subir_elevador_todo())
    await avance (-90,100,40,freno=True)
    await multitask (avance (-90,65,40),bajar_elevador())
    await retrocede_hasta_linea(-90, max_dc=DC_RETROCESO_LINEA, min_sensores_linea=MIN_SENSORES_RETROCESO)
    await avance_preciso(AVANCE_DESDE_LINEA, vel_mm_s=VEL_AVANCE_DESDE_LINEA)
async def agarrar_derecha():
    from Line_sensors import retrocede_hasta_linea   # aquí y no arriba: evita el import circular
    await giro (-90+GIRO_COMER)
    await multitask (abrir_garra(),subir_elevador_grados(125, 100))
    await giro(-90+GIRO_COMER/2)
    await multitask(giro(-90), subir_elevador_todo())
    await avance (-90,100,40,freno=True)
    await multitask (avance (-90,65,40),bajar_elevador())
    await retrocede_hasta_linea(-90, max_dc=DC_RETROCESO_LINEA, min_sensores_linea=MIN_SENSORES_RETROCESO)
    await avance_preciso(AVANCE_DESDE_LINEA, vel_mm_s=VEL_AVANCE_DESDE_LINEA)
async def logica_de_comer():
    """Cada 2 bloques el robot se los "come" (sin ir a descargar ni usar la logica de movimiento).
    llevadas == 0 -> agarrar_izquierda | llevadas == 1 -> agarrar_derecha.
    Si está en la línea 4 NO come ahí: baja a la 3 (arriba, lado derecho) y gira a -90 antes de comer."""
    if posicion_actual == 4:
        await logica_de_movimiento(-1, 0)   # 4 -> 3, lado derecho (arriba de la 3, MONTAJE_SIN_CAMBIO)
        await cerrar_garra_poquito()
        await giro(-90)
        await retrocede(-90, RETROCESO_AGARRE, max_dc=DC_RETROCESO_RECOLECCION, accel_mm=80)  # el mismo retroceso extra que en logica_de_recoleccion
    # else:
    #     await multitask(avance(-90,60,65,decel_mm=35),abrir_garra())   # Calibrar potencia (antes 55, antes 40)
    #     await cerrar_garra_poquito()
    #     await retrocede(-90,60,65,decel_mm=35)                         # Calibrar potencia (antes 55, antes 40)
    if llevadas == 0:
        await agarrar_izquierda()
    elif llevadas == 1:
        await agarrar_derecha()

   # Calibrar: grados de desvío del giro de comer_girando (izquierda = -, derecha = +)
async def comer_girando(agarre, objetivo):
    """MANERA NUEVA DE COMER (en lugar de agarrar_izquierda / agarrar_derecha): se usa cuando el
    siguiente bloque es de OTRO color (otra línea, objetivo != 0).
    El 2º bloque se recogió SIN el retroceso extra: el robot está sobre la línea mirando a -90.
    Gira hacia el rumbo del seguir línea con un desvío (agarre "izquierda" -> -, "derecha" -> +),
    abre la garra subiendo el elevador un poco, gira al rumbo y sube el elevador todo.
    Después se llama logica_de_movimiento con bajar_elevador_al_llegar=True
    (baja el elevador todo al llegar, antes de cualquier giro)."""
    heading_movimiento = 0 if objetivo > 0 else 180   # el mismo rumbo que usa logica_de_movimiento
    desvio = -GIRO_COMER if agarre == "izquierda" else GIRO_COMER
    await giro(heading_movimiento + desvio)
    await multitask (abrir_garra(),subir_elevador_grados(125, 100))
    await giro(heading_movimiento + desvio/2)
    await multitask (giro(heading_movimiento), subir_elevador_todo())

MIN_LUGARES_COMER_GIRANDO = 3   # Calibrar: lugares que debe recorrer para comer girando (1 lugar = de un lado de la línea al otro)
                                #   3 = mínimo de 3 izquierda a 4 derecha (antes 2: no alcanzaba a comer)

def lugar(linea, lado):
    """Lugar a lo largo de la línea vertical: cada línea tiene 2 (lado 0 = izquierda/abajo,
    lado 1 = derecha/arriba). Ej.: 3 derecha = 7, 4 izquierda = 8 -> están a 1 lugar."""
    return 2 * linea + lado

def lugar_final(color):
    """Lugar donde queda el robot para agarrar ese color (lado según colores, como en resolver_lecturas).
    El rojo se agarra desde 4 por la izquierda."""
    if color == 5:
        return lugar(4, 0)
    return lugar(color, 1 if colores[color] % 2 == 0 else 0)   # lado_posicion_objetivo 0 -> lado_posicion_actual 1

def comer_girando_sirve(idx):
    """True si el bloque que sigue a lectura[idx] queda a MIN_LUGARES_COMER_GIRANDO lugares o más
    (-> comer_girando). Con menos no alcanza la distancia para comer. Con el mínimo en 3:
    3 izquierda -> 4 derecha = 3 lugares (sí sirve); 3 derecha -> 4 derecha y
    3 izquierda -> 4 izquierda = 2 lugares, 3 derecha -> 4 izquierda = 1 lugar (no sirven).
    Se decide ANTES de recoger el 2º bloque (cambia su retroceso). Aplica desde ya el mismo
    reemplazo que hará resolver_lecturas al siguiente, con el bloque actual ya descontado,
    así la decisión coincide exactamente con lo que pasará después."""
    if idx + 1 >= len(lectura):
        return False   # no hay siguiente: manera antigua
    actual = lugar_final(lectura[idx])
    descontar = lectura[idx] < 5
    if descontar:
        colores[lectura[idx]] -= 1
    hay = validar_lectura(idx + 1)
    siguiente = lugar_final(lectura[idx + 1]) if hay else actual
    if descontar:
        colores[lectura[idx]] += 1
    return hay and abs(siguiente - actual) >= MIN_LUGARES_COMER_GIRANDO

# =============================================================================
# 3. DEJAR BLOQUES
# =============================================================================

# ---------------------------------------------------------
# LLEVAR A MOSAICO IZQUIERDA (antes: descarga con llevadas == 2)
# ---------------------------------------------------------
DESCARGA_UN_BLOQUE = 50       # Calibrar: mm hacia adentro (al centro, entre la línea 2 y la 3) antes de girar a 90
# Montaje DIRECTO al medio cuando llega siguiendo la línea desde otra posición (1 -> 2, 4 -> 3, 0 -> 2):
# llega mirando HACIA el medio y el sensor cruza el MISMO borde de la línea que en la re-referencia,
# así que basta con montarse más. El eje queda donde quedaría con la re-referencia:
# re-referencia: sensor a (DESCARGA_UN_BLOQUE - MONTAJE_SIN_CAMBIO) del borde mirando hacia AFUERA -> eje 1 DISTANCIA_SENSOR_EJE más adentro
# directo:       el eje va DISTANCIA_SENSOR_EJE DETRÁS del sensor -> se monta 2 DISTANCIA_SENSOR_EJE de más
MONTAJE_DIRECTO_DESCARGA = DESCARGA_UN_BLOQUE - MONTAJE_SIN_CAMBIO + 2 * DISTANCIA_SENSOR_EJE   # Calibrar: ~137 mm (si queda corto/largo respecto a la re-referencia, ajustar aquí)

async def llevar_a_mosaico_izquierda(lleva_mayoria=False):
    """Lleva los bloques al mosaico izquierdo (lo que antes era la descarga con llevadas == 2).
    No la llama la lógica: se llama en la ruta cuando resolver_lecturas termina.
    lleva_mayoria=True: viene de agarrar_mayoria (lleva los 6 bloques en la garra) -> NO abre la garra."""
    global posicion_actual, lado_posicion_actual
    # lado_posicion_objetivo: diferente de 0 = lado IZQUIERDO, 0 = lado DERECHO
    # Va a la línea de descarga más cercana y se monta DESCARGA_UN_BLOQUE hacia adentro (al centro,
    # entre la línea 2 y la 3).
    montaje_extra = DESCARGA_UN_BLOQUE
    if posicion_actual >= 3:
        destino, lado_posicion_objetivo = 3, 1  # posición 3, lado izquierdo
    else:
        destino, lado_posicion_objetivo = 2, 0  # posición 2, lado derecho

    objetivo = destino - posicion_actual
    if objetivo != 0:
        # A) Viene de OTRA línea (4 -> 3, 1 -> 2, 0 -> 2): llega siguiendo la línea mirando HACIA el medio,
        #    así que se monta directo al medio (sin girar 180 ni re-referenciar).
        #    Ojo: con movimiento de 1 línea logica_de_movimiento suma EXTRA_MONTAJE_UNA_LINEA.
        await logica_de_movimiento(objetivo, lado_posicion_objetivo, distancia_montaje=MONTAJE_DIRECTO_DESCARGA,
                                   abrir_garra_al_mover=not lleva_mayoria)
        if not lleva_mayoria:              # con mayoría la garra ya está cerrada del todo
            await cerrar_garra_poquito()   # sujeta los bloques antes de girar
    else:
        # B) Ya está en la línea 2 o 3 (corrido por la recolección / el lado que sea):
        #    RE-REFERENCIA en esa misma línea. Mira a 0 (línea 3) o a 180 (línea 2), retrocede despacio
        #    hasta que el sensor ve la línea de color y avanza una distancia fija con control de velocidad.
        #    El sensor va ~DISTANCIA_SENSOR_EJE delante del eje, así que la línea queda DETRÁS del sensor
        #    y retrocediendo siempre la encuentra.
        #    "Hacia adentro" es hacia atrás en los dos casos, por eso el extra se RESTA.
        heading_ref = 0 if destino == 3 else 180
        if lleva_mayoria:                  # con mayoría la garra ya está cerrada del todo
            await giro(heading_ref)
        else:
            await multitask(cerrar_garra_poquito(), giro(heading_ref))   # sujeta los bloques mientras gira (antes de retroceder)
        await retroceder_hasta_linea(heading_ref, vel_mm_s=VEL_REFERENCIA_DESCARGA)
        await avance_preciso(MONTAJE_SIN_CAMBIO - montaje_extra, vel_mm_s=VEL_AJUSTE_DESCARGA) #Calibrar
    posicion_actual = destino
    lado_posicion_actual = 0 if lado_posicion_objetivo != 0 else 1

    # 3) Hacia el mosaico
    await giro(90, 80)
    await avance(90,30,40)

# ---------------------------------------------------------
# DEJAR BLOQUES
# ---------------------------------------------------------
VEL_DEJAR_BLOQUES = 250        # Calibrar: mm/s de los retrocesos precisos de dejar_bloques (avance_preciso: misma distancia con cualquier batería)
VEL_DEJAR_BLOQUES_LENTO = 200  # Calibrar: mm/s de los retrocesos muy cortos (10-16 mm) donde antes se usaba potencia 30-40

# Meneo de ±4° en dejar_bloques (giro_corto: control de posición, con pocos grados giro() no arrancaba o se pasaba).
# El meneo no necesita llegar exacto (sin correcciones); la vuelta a heading sí es precisa.
VEL_MENEO = 350       # Calibrar: °/s del meneo (más = más rápido y con más fuerza)
ACEL_MENEO = 1700     # Calibrar: °/s² del meneo (más = arranque y frenado más bruscos)

GARRA_SUJETAR_GRADOS = 2 * GARRA_POQUITO_GRADOS   # Calibrar: "poquito una vez más" = dos poquitos desde abierta (45 + 45 = 90)
                                                  #   (dejar_bloques con la lógica y al empezar la Ruta 7)

async def dejar_bloques(heading,retroceso_lados=170,mayoria=False):
    #agarrarlos)
    if mayoria == False:
        # Llega con la garra en POQUITO (bloques de en medio agarrados): se asegura por si acaso
        # (si ya está en poquito no se mueve). Después cierra poquito una vez más (GARRA_SUJETAR_GRADOS).
        await cerrar_garra_poquito()
        await seguir_linea_distancia(120)
        await multitask (seguir_linea_hasta_interseccion(vel_crucero_mm_s=250),subir_elevador_todo())  
        await multitask (retrocede(heading, retroceso_lados,70),bajar_elevador(),cerrar_garra_poquito(GARRA_SUJETAR_GRADOS))
        await seguir_linea_hasta_interseccion(vel_crucero_mm_s=300)
        await avance_hasta_pared(heading,40)
        await cerrar_garra()
        await multitask (subir_elevador_grados(40), retrocede(heading,20))
        await multitask (subir_elevador(), avance_hasta_pared(heading))
        reset_heading_seguro(heading)
    else:
        await seguir_linea_distancia(120)
        await seguir_linea_hasta_interseccion(vel_crucero_mm_s=300)
        await multitask (subir_elevador(), avance_hasta_pared(heading,45))
        reset_heading_seguro(heading)

    #soltarlos
    await multitask (avance_preciso(-23, vel_mm_s=350), bajar_elevador())   # antes retrocede (heading,10,30,30,10,10)
    await subir_elevador_grados(57, 100)
    await motor_dc_por_grados (motorgarra,50,-70)
    await abrir_garra(-100)
    await motor_dc_por_grados (motorgarra,5,80)
    await giro_corto(heading+6, vel_giro=VEL_MENEO, aceleracion=ACEL_MENEO, tolerancia=1, correcciones=0)
    await giro_corto(heading-6, vel_giro=VEL_MENEO, aceleracion=ACEL_MENEO, tolerancia=1, correcciones=0)
    await giro_corto(heading)
    await avance_preciso(-30, vel_mm_s=VEL_DEJAR_BLOQUES)   # antes retrocede (heading,30,50)
    await motor_dc_hasta_tope (motorgarra,40,1000,60,40,120)
    await avance_preciso (-16, vel_mm_s=200)   # antes retrocede (heading,11,50)
    await motor_dc_por_grados (motorgarra,50,-70)
    await abrir_garra(-100)
    await motor_dc_por_grados (motorgarra,5,80)
    await giro_corto(heading+6, vel_giro=VEL_MENEO, aceleracion=ACEL_MENEO, tolerancia=1, correcciones=0)
    await giro_corto(heading-6, vel_giro=VEL_MENEO, aceleracion=ACEL_MENEO, tolerancia=1, correcciones=0)
    await giro_corto(heading)

# =============================================================================
# 4. COMPLEMENTARIAS
# =============================================================================

# ---------------------------------------------------------
# CÁMARA
# ---------------------------------------------------------
INTENTOS_CAMARA = 3                      # Calibrar: lecturas antes de usar el plan B (cada una espera hasta TIEMPO_CAMARA_MS; solo la 1ª borra)
LECTURA_DEFECTO_IZQ = [1, 1, 2, 5, 3, 4] # Calibrar: lectura de respaldo si la cámara no lee nada
LECTURA_DEFECTO_DER = [1, 1, 2, 3, 4, 3] # Calibrar: lectura de respaldo si la cámara no lee nada

async def lectura_camara():
    """Lee la cámara hasta INTENTOS_CAMARA veces. Devuelve True si la lectura fue completa
    (6 + 6 valores y se vio el rojo). Si no, aplica un plan B para que las rutas no fallen:
    - Se leyeron las 12 casillas pero no el rojo -> lado_rojo = 0 (izquierda con lógica, derecha por mayoría).
    - No se leyó nada -> usa LECTURA_DEFECTO_IZQ / LECTURA_DEFECTO_DER."""
    global izquierda, derecha, lado_rojo
    for intento in range(INTENTOS_CAMARA):
        # Solo el primer intento borra: los siguientes siguen juntando casillas sobre lo ya leído
        izquierda, derecha, lado_rojo, color_mas, veces, empate = await leer_camara(borrar=(intento == 0))
        # Imprime SIEMPRE lo que leyó la cámara (también si la lectura vino incompleta)
        print("Cámara intento", intento + 1, "-> Izquierda:", izquierda, "| Derecha:", derecha,
              "| lado_rojo:", lado_rojo, "| más repetido:", color_mas, "x", veces, "| empate:", empate)
        if len(izquierda) == 6 and len(derecha) == 6 and lado_rojo != -1:
            return True
        print("Cámara: lectura incompleta, intento", intento + 1, "de", INTENTOS_CAMARA)

    if len(izquierda) == 6 and len(derecha) == 6:
        lado_rojo = 0
        print("Cámara: no se vio el rojo -> se usa lado_rojo = 0")
    else:
        izquierda, derecha, lado_rojo = list(LECTURA_DEFECTO_IZQ), list(LECTURA_DEFECTO_DER), 0
        print("Cámara: SIN lectura -> se usa la lectura de respaldo")
    return False

def aleatorizar_lectura(semilla=None):
    """Lectura FICTICIA para probar casos sin la cámara. Devuelve (izquierda, derecha, lado_rojo):
    6 + 6 casillas con colores 1-4 al azar y UN rojo (5) en una casilla al azar de un lado al azar.
    semilla=None: usa el "ruido" del acelerómetro y la batería (cada corrida sale distinta).
    semilla=número: repite exactamente el mismo caso (la semilla se imprime en cada corrida)."""
    if semilla is None:
        ax, ay, az = hub.imu.acceleration()
        semilla = int(abs(ax) * 1000 + abs(ay) * 100 + abs(az) * 10) + hub.battery.voltage() + hub.battery.current()
    seed(semilla)
    izq = [randint(1, 4) for _ in range(6)]
    der = [randint(1, 4) for _ in range(6)]
    lado = randint(0, 1)                  # 0 = izquierda, 1 = derecha (igual que lado_rojo de la cámara)
    (izq if lado == 0 else der)[randint(0, 5)] = ROJO_LECTURA
    print("Lectura ALEATORIA | semilla:", semilla, "-> aleatorizar_lectura(", semilla, ") repite este caso")
    return izq, der, lado

# ---------------------------------------------------------
# LECTURAS (validar / reemplazar colores)
# ---------------------------------------------------------
# Bloques que, al agarrarlos con la LÓGICA, MUEVEN un bloque del color mayoría. Solo importan mientras la
# mayoría no se ha agarrado (la lógica va primero: lado_rojo = 0). Si la lógica tiene que agarrar uno de
# estos, se cambia por el color menos agarrado (validar_lectura).
# Pasa con TODOS los colores: si la mayoría es n, lo mueven el bloque DERECHO de la 2ª fila del color n-1
# y el bloque IZQUIERDO de la 2ª fila del color n+1 (los que existan, colores 1-4).
# lado "derecha"/"izquierda" como en la lógica (derecha = lado_posicion_objetivo 0), fila 1 = la primera.
FILA_QUE_MUEVE_MAYORIA = 2      # Calibrar: fila de los colores vecinos que mueve la mayoría

def bloques_que_mueven_mayoria(n):
    """[(color, lado, fila), ...] que mueven un bloque de la mayoría n."""
    bloques = []
    if n - 1 >= 1:
        bloques.append((n - 1, "derecha", FILA_QUE_MUEVE_MAYORIA))
    if n + 1 <= 4:
        bloques.append((n + 1, "izquierda", FILA_QUE_MUEVE_MAYORIA))
    return bloques

def bloques_quedan_para(lado, fila):
    """Cuántos bloques quedan de un color (colores[c]) cuando la lógica va a agarrar ese bloque:
    derecha 1ª = 6, izquierda 1ª = 5, derecha 2ª = 4, izquierda 2ª = 3, derecha 3ª = 2, izquierda 3ª = 1
    (la lógica: lado = colores % 2 -> 0 = derecha; fila = (6 - colores) // 2)."""
    return 6 - 2 * (fila - 1) - (0 if lado == "derecha" else 1)

def mueve_mayoria(color):
    """True si el SIGUIENTE bloque que la lógica agarraría de ese color mueve un bloque de la mayoría
    (y la mayoría todavía no se agarró)."""
    if mayoria_agarrada or color_mayoria is None or color not in (1, 2, 3, 4):
        return False
    for c, lado, fila in bloques_que_mueven_mayoria(color_mayoria):
        if c == color and colores[color] == bloques_quedan_para(lado, fila):
            return True
    return False

def color_menos_agarrado():
    """Devuelve el color (1-4) que MÁS bloques tiene todavía (el menos agarrado), porque sus
    bloques quedan en las primeras filas y es más seguro agarrarlos que los del fondo.
    Empate: el más cercano a posicion_actual. None si no queda ningún bloque.
    Evita los colores cuyo siguiente bloque mueve la mayoría (mueve_mayoria); si no queda otro, los usa."""
    for evitar in (True, False):
        mejor = None
        for c in (1, 2, 3, 4):
            if colores[c] == 0 or (evitar and mueve_mayoria(c)):
                continue
            if (mejor is None or colores[c] > colores[mejor]
                    or (colores[c] == colores[mejor] and abs(c - posicion_actual) < abs(mejor - posicion_actual))):
                mejor = c
        if mejor is not None:
            return mejor
    return None

def validar_lectura(idx):
    """Si lectura[idx] es inválida (0 = casilla no leída, o fuera de 1-5), su color ya no tiene
    bloques o el bloque que tocaría MUEVE la mayoría (mueve_mayoria), la cambia por el color MENOS
    agarrado (bloques en las primeras filas = más seguro).
    Sin esto, colores[0] da KeyError y un valor > 5 iría a agarrar_rojo.
    Devuelve False si no quedan bloques de ningún color."""
    invalido = lectura[idx] not in (1, 2, 3, 4, 5)
    sin_bloques = not invalido and lectura[idx] < 5 and colores[lectura[idx]] == 0
    peligroso = not invalido and not sin_bloques and mueve_mayoria(lectura[idx])
    if invalido or sin_bloques or peligroso:
        reemplazo = color_menos_agarrado()
        if reemplazo is None:
            return False
        motivo = "inválido" if invalido else ("sin bloques" if sin_bloques else "mueve un bloque de la mayoría")
        print("Color", lectura[idx], motivo, "-> se reemplaza por", reemplazo)
        lectura[idx] = reemplazo
    return True

def linea_de(color):
    """Línea donde se agarra ese color (el rojo se agarra desde la línea 4)."""
    return 4 if color == 5 else color

# ---------------------------------------------------------
# MAYORÍA (color del lado sin rojo)
# ---------------------------------------------------------
ROJO_LECTURA = 5             # Valor del rojo en las listas de la cámara

def sacar_mayoria(izquierda, derecha, lado_rojo_idx=None):
    """Elige el color (1-4) para el lado que se llena por MAYORÍA (el lado SIN rojo).
    El lado mayoría usa los 6 bloques del color elegido, así que ese color ya no queda para
    el lado rojo (el que se resuelve con resolver_lecturas): cada casilla de ese color en el
    lado rojo es un punto perdido.
    Puntaje de cada color = casillas en el lado sin rojo - casillas en el lado rojo.
    (Incluye la regla de "si en el lado rojo hay más, agarrar el segundo color con mayoría",
    pero compara TODOS los colores, no solo el primero y el segundo.)
    Empate: el que más casillas tiene en el lado sin rojo; si sigue empatado, el primero
    que aparece en la lista del lado sin rojo.
    lado_rojo_idx: 0 = izquierda, 1 = derecha (el lado_rojo de la cámara). Si no se da,
    se busca el 5 (si la cámara confundiera un color con rojo en los dos lados, ganaría la izquierda)."""
    if lado_rojo_idx == 0:
        lado_rojo_lista, lado_mayoria = izquierda, derecha
    elif lado_rojo_idx == 1:
        lado_rojo_lista, lado_mayoria = derecha, izquierda
    elif ROJO_LECTURA in izquierda:
        lado_rojo_lista, lado_mayoria = izquierda, derecha
    else:
        lado_rojo_lista, lado_mayoria = derecha, izquierda

    mejor, mejor_puntaje, mejor_casillas = None, None, -1
    for c in lado_mayoria:          # en orden de la lista -> desempate por el primero que aparece
        if c not in (1, 2, 3, 4) or c == mejor:   # salta el rojo y cualquier valor raro de la cámara
            continue
        casillas = lado_mayoria.count(c)
        perdidos = lado_rojo_lista.count(c)
        puntaje = casillas - perdidos
        if mejor is None or puntaje > mejor_puntaje or (puntaje == mejor_puntaje and casillas > mejor_casillas):
            mejor, mejor_puntaje, mejor_casillas = c, puntaje, casillas
    print("Mayoría:", mejor, "| casillas:", mejor_casillas, "| puntaje neto:", mejor_puntaje)
    return mejor

def reservar_mayoria():
    """Calcula el color mayoría UNA vez y lo quita de colores, para que el lado rojo
    (resolver_lecturas) no gaste bloques de ese color: si lo pide, color_menos_agarrado lo reemplaza.
    Se llama al empezar resolver_izquierda/resolver_derecha (sin importar cuál lado va primero)."""
    global color_mayoria
    if color_mayoria is None:
        color_mayoria = sacar_mayoria(izquierda, derecha, lado_rojo)
        if color_mayoria is not None:
            colores[color_mayoria] = 0   # los 6 bloques quedan reservados para el lado mayoría
    return color_mayoria

LADO_IZQUIERDO, LADO_DERECHO = 0, 1   # lados de la PISTA (mismos valores que lado_rojo). OJO: no es la convención de lado_posicion

def lado_es_mayoria(lado):
    """True si ese lado (LADO_IZQUIERDO / LADO_DERECHO) se llena por MAYORÍA, es decir, no tiene el rojo.
    Usarlo en todas las rutas para decidir agarrar_mayoria / resolver_lecturas, no abrir la garra
    y el caso de dejar_bloques, así todos usan el mismo criterio."""
    return lado_rojo != lado

# =============================================================================
# 5. RUTAS DE COMPETICIÓN
# =============================================================================
async def Ruta_1_Lectura(): # --> RUTA EN LISTA #Se acomoda de la salida y sigue linea hasta interseccion para llegar a leer, la distancia de montaje debe ser para que quede en el centro de la linea, gire se tire hacia atras y choque con el mosaico. Ahi ya hace la lectura
    global izquierda, derecha, lado_rojo
    # El robot ARRANCA con el elevador y el cuadro ARRIBA: se le avisa a Actuators
    # (subir_elevador_todo ya no lo vuelve a subir y bajar_elevador sabe que debe esquivar el cuadro)

    estado_inicial_actuadores(elevador_arriba_inicio=True, cuadro_inicio=CUADRO_ARRIBA)
    await multitask(giro_pivot(90, pivote_izquierdo=False), subir_cuadro(), cerrar_paletas())
    await avance(90, 200, 80,freno=False)
    await seguir_linea_distancia(distancia_mm=500, vel_crucero_mm_s=700)
    await seguir_linea_hasta_interseccion("centro", target_heading=90, vel_crucero_mm_s=400, montarse=True, distancia_montaje=55)
    await giro(180)
    await retrocede(180, 150)
    await retrocede_hasta_pared(180, distancia_max=1000, dc=40)
    reset_heading_seguro(180)
    await avance_preciso(32)
    if MODO_LECTURA == "camara":
        await lectura_camara()       # Lectura REAL con la cámara (plan B si falla, ver lectura_camara)
    elif MODO_LECTURA == "aleatoria":
        izquierda, derecha, lado_rojo = aleatorizar_lectura()   # poner aleatorizar_lectura(semilla) para repetir un caso
    else:
        # Lectura MANUAL: para repetir un caso concreto
        izquierda = [2, 4, 4, 2, 4, 2]
        derecha   = [5, 3, 4, 2, 4, 3]
        lado_rojo = 1
    print("Lectura Ruta 1 -> Izquierda:", izquierda, "| Derecha:", derecha, "| lado_rojo:", lado_rojo)
    reservar_mayoria()               # siempre DESPUÉS de dar los valores

async def Ruta_2_Recoger_y_llevar_cemento_sin_azul():     
    await avance(180, 225, 80)
    await giro(45,freno=False)
    await multitask (giro(0),bajar_cuadro(espera=700))
    await giro(85)
    await seguir_linea_distancia(distancia_mm=600, vel_crucero_mm_s=500, freno=False)
    await giro(180)
    await giro(150, max_dc=80)
    await subir_cuadro()
    #await giro(180, max_dc=30)
    await giro(0)

async def Ruta_2_Recoger_y_llevar_cemento_azules():     
    await avance(180, 225, 80)
    await giro(45,freno=False)
    await multitask (giro(0),bajar_cuadro(espera=700))
    await giro(85)
    await seguir_linea_distancia(distancia_mm=550, vel_crucero_mm_s=500, freno=False)
    await giro_pivot(0, max_dc=80, pivote_izquierdo=True, freno=False)
    await avance(0, 10, freno=False)
    await giro_pivot(90, max_dc=80, pivote_izquierdo=False)
    await multitask(bajar_cuadro_poquito(), retrocede(90, 20, max_dc=80))
    await multitask (seguir_linea_distancia(distancia_mm=100, vel_crucero_mm_s=250),subir_cuadro(200))

async def Ruta_3_recoger_ladrillos_azules(): 
    await multitask(giro(-90),abrir_paletas() )
    await retrocede(-90, 172, 40,freno=False)
    await multitask(cerrar_paletas(), retrocede(-90, 40, 40))
    await avance(-90, 50)
    await seguir_linea_hasta_interseccion("centro", target_heading=-90, vel_crucero_mm_s=400, montarse=False)
    await giro(0)
    await retrocede(0, 200, freno= False)

async def Ruta_3_recoger_herramienrtas():
    #sin azul 
    #await retrocede(0, 80, freno= False)

    await retrocede_hasta_pared(0, 40)
    reset_heading_seguro(0)
    await avance(0, 122) 
    await giro_pivot(90)

    #con azul
    await retrocede(90, 100)


    await multitask(bajar_cuadro(), retrocede(90, 750, max_dc= 85))
    await giro_corto(119,200,1300)
    await retrocede(119, 335)
    await giro_corto(90,200,1300)
    await retrocede(90, 240, freno= False)
    await retrocede_hasta_pared(90, 30)
    reset_heading_seguro(90)
    await avance(90, 150)
    await multitask(giro_pivot(45, pivote_izquierdo= False) ,bajar_cuadro(300))
    if lado_rojo == 0:
        await multitask(subir_cuadro(), bajar_elevador())
    else:
        await subir_cuadro()
    await giro_pivot(90, pivote_izquierdo= False)
    await avance(90, 30)
    await seguir_linea_hasta_interseccion("izquierda", target_heading=90, vel_crucero_mm_s=200, montarse=True, distancia_montaje=30)
    await giro(0)

async def Ruta_4_resolver_izquierda() :
    global lectura, posicion_actual, lado_posicion_actual, llevadas
    posicion_actual = 0                      # OJO: solo si el robot de verdad está en la línea 0
    lado_posicion_actual = 0
    mayoria = lado_es_mayoria(LADO_IZQUIERDO)
    if mayoria:
        await agarrar_mayoria(color_mayoria)
    else:
        lectura = list(izquierda)            # copia: resolver_lecturas cambia los colores sin bloques
        llevadas = 0
        await resolver_lecturas()
    # Lado mayoría: lleva los 6 bloques en la garra, no la abre
    await llevar_a_mosaico_izquierda(lleva_mayoria=mayoria)

async def Ruta_5_posicionamiento():
    global lectura, posicion_actual, lado_posicion_actual, llevadas
    await dejar_bloques(90, mayoria=lado_es_mayoria(LADO_IZQUIERDO))
    await multitask(retrocede(90,100), subir_elevador())

    #dejar ladrillos
    await giro(-90)
    await multitask(retrocede(-90, 110,35), abrir_paletas())
    await seguir_linea_distancia(170,500,freno=False)

    await seguir_linea_hasta_interseccion(distancia_montaje=DISTANCIA_MONTAJE-85,vel_crucero_mm_s=500,montarse=True)
    if lado_rojo == 1:
        await multitask (bajar_elevador(),cerrar_paletas())
    else:
        await  cerrar_paletas()
    # Si el primer objetivo está arriba (3, 4) gira a 0; si está abajo (2, 1) gira a 180 (no pasa primero por la 3).
    posicion_actual = POSICION_ENTRE_2_Y_3
    lado_posicion_actual = 0   # no se usa desde el medio (el objetivo nunca es 0); se actualiza al primer movimiento

async def Ruta_6_resolver_derecha() :
    global lectura, posicion_actual, lado_posicion_actual, llevadas
    reservar_mayoria()
    if lado_es_mayoria(LADO_DERECHO):
        await agarrar_mayoria(color_mayoria)
    else:
        lectura = list(derecha)              # copia: resolver_lecturas cambia los colores sin bloques
        llevadas = 0
        await resolver_lecturas()

async def Ruta_7_llevar_bloques(amarillos=False):
    global lectura, posicion_actual, lado_posicion_actual, llevadas
    mayoria = lado_es_mayoria(LADO_DERECHO)
    # Lado mayoría: lleva los 6 bloques con la garra cerrada del todo -> ni la abre ni la "cierra poquito"
    if not mayoria:
        await cerrar_garra_poquito(GARRA_SUJETAR_GRADOS)   # sujeta los bloques antes de que la lógica gire a 180
    # lado_posicion_objetivo 0 = lado DERECHO (queda lado_posicion_actual = 1)
    await logica_de_movimiento (0-posicion_actual,0 , MONTAJE_SIN_CAMBIO+20, abrir_garra_al_mover=not mayoria)
    if not mayoria:
        await cerrar_garra_poquito()
    await giro(90)
    await seguir_linea_distancia(1000)
    await seguir_linea_hasta_interseccion("centro", 400, montarse=True, distancia_montaje=10)
    await giro(0)
    await seguir_linea_distancia(200)
    await seguir_linea_hasta_interseccion("centro", 400, montarse=True, distancia_montaje=10)
    await giro(-90)
    if amarillos:
        await multitask (retrocede(-90, 300, 60), abrir_paletas())
        await multitask(cerrar_paletas(), retrocede(-90, 40, 40))
        await avance(-90, 50)
        await seguir_linea_hasta_interseccion("centro", target_heading=-90, montarse=True, distancia_montaje=DISTANCIA_MONTAJE-80,vel_crucero_mm_s=400)
    await dejar_bloques(-90, mayoria=mayoria)
    if amarillos:
           await multitask(avance_hasta_pared(-90, 40),subir_elevador_grados(60))

async def Ruta_8_ladrillos_verdes():
    await multitask(retrocede(-90, 150, freno=False), subir_elevador())
    await giro_arco(180, 300, freno=False, adelante=False, velocidad_mm_s=500)
    await retrocede_hasta_pared(180, 50)
    reset_heading_seguro(180)
    await avance_hasta_linea(180, esperar_blanco=False, montarse=True, distancia_montaje=35, max_dc=60)
    await multitask (giro(-90), abrir_paletas())
    await retrocede(-90, 115, 60,freno=False)
    await multitask(cerrar_paletas(), retrocede(-90, 40, 40))
    await retrocede_hasta_pared(-90, 60)
    reset_heading_seguro(-90)
    await avance(-90, 20)
    await giro(0)
    await retrocede(0, 110, 80)
    await bajar_cuadro()
    await retrocede(0, 110)
    await giro(90)
    await retrocede(91, 600)
    await retrocede_hasta_pared(90, 30)
    reset_heading_seguro(90)
    await avance(91, 35, 55)
    await bajar_cuadro_poquito()
    await multitask(subir_cuadro(0), avance(90, 125, freno=False))
    await avance(90, 125, freno=False)
    await giro_arco(-90, 200, lado="derecha", velocidad_mm_s=500)
    await seguir_linea_distancia(150, 300)
    await seguir_linea_distancia(200)
    await seguir_linea_hasta_interseccion("centro", 300, montarse=True, distancia_montaje=35)
    await giro(180)
    await retrocede(180, 190)

async def Ruta_blancos():
    #No se sabe si se va a usar o no, hay que ver si alcanza el tiempo
    await avance(180, 300, freno=False)
    await avance_hasta_linea(180)
    await giro(90)
    await seguir_linea_distancia(1200, freno=False)
    await seguir_linea_hasta_interseccion("centro", vel_crucero_mm_s=450)
    await giro_pivot(145, pivote_izquierdo=False)
    await giro_pivot(90, pivote_izquierdo=True)
    await giro(-90)
    await abrir_paletas()
    await retrocede(-90, 200)
    await cerrar_paletas()
    await retrocede_hasta_pared(-90)
    await avance_hasta_linea(-91)
    await giro(-45)
    await avance(-45, 600)
    await avance_hasta_linea(-45, montarse=True, distancia_montaje=25)
    await giro(-90)
    await seguir_linea_hasta_interseccion("centro", montarse=True, distancia_montaje=25)
    await avance_hasta_pared(-90, 50)


# ---------------------------------------------------------
# RUTA DE PRUEBA DE LA LÓGICA (lectura ficticia con rojo)
# Posición inicial: línea de abajo, lado izquierdo (abajo), mirando a 0.
# ---------------------------------------------------------
async def Ruta_prueba_logica():
    global lectura, posicion_actual, lado_posicion_actual, llevadas, colores
    hub.imu.reset_heading(0)

    # 1 = Amarillo, 2 = Azul, 3 = Verde, 4 = Blanco, 5 = Rojo
    # Recorrido esperado: amarillo -> azul -> descarga -> rojo -> verde
    # Lectura ficticia ALEATORIA: un 5 (rojo) en una posición al azar y el resto colores del 1 al 4
    # Semilla con el "ruido" del acelerómetro y la batería para que cada corrida sea distinta
    ax, ay, az = hub.imu.acceleration()
    seed(int(abs(ax) * 1000 + abs(ay) * 100 + abs(az) * 10) + hub.battery.voltage() + hub.battery.current())
    # Un color al azar queda con 0 bloques y la lectura lo pide AL MENOS una vez,
    # para probar el reemplazo por el color menos agarrado (color_menos_agarrado)
    color_vacio = randint(1, 4)
    lectura = [randint(1, 4) for _ in range(6)]
    pos_rojo = randint(0, 5)
    lectura[pos_rojo] = 5
    pos_vacio = randint(0, 4)
    if pos_vacio >= pos_rojo:
        pos_vacio += 1          # posición distinta a la del rojo
    lectura[pos_vacio] = color_vacio
    print("Lectura aleatoria:", lectura, "| color con 0 bloques:", color_vacio)

    #lectura = [1, 2, 2, 5, 2, 4]   # Lectura fija, descomentar para repetir un caso concreto
    colores = {1: 6, 2: 6, 3: 6, 4: 6}   # Reinicia la cantidad de bloques por color
    colores[color_vacio] = 0             # Comentar esta línea si usas la lectura fija
    posicion_actual = 0                  # 0 = línea de abajo (inicio)
    lado_posicion_actual = 0             # 0 = lado izquierdo (abajo)
    llevadas = 0

    await resolver_lecturas()

# ---------------------------------------------------------
# RUTA DE PRUEBA DE AGARRAR MAYORÍA
# Posición inicial: línea de abajo (0), lado izquierdo (abajo), sobre la línea vertical, mirando a 0.
# Calcula el color mayoría con sacar_mayoria y llama agarrar_mayoria (va a la línea de ese color,
# lado derecho, y luego tus movimientos para agarrar los 6 bloques).
# ---------------------------------------------------------
async def Ruta_prueba_mayoria():
    global izquierda, derecha, lado_rojo, color_mayoria, colores, posicion_actual, lado_posicion_actual
    hub.imu.reset_heading(0)

    # Lectura ficticia ALEATORIA: un lado al azar tiene el rojo, el otro solo colores 1-4
    izquierda, derecha, lado_rojo = aleatorizar_lectura()
    # Lectura fija, descomentar para repetir un caso concreto:
    # izquierda, derecha, lado_rojo = [1, 1, 2, 5, 3, 4], [1, 1, 2, 3, 4, 3], 0   # -> mayoría 3 (verde)
    print("Izquierda:", izquierda, "| Derecha:", derecha, "| lado_rojo:", lado_rojo)

    colores = {1: 6, 2: 6, 3: 6, 4: 6}   # Reinicia la cantidad de bloques por color
    color_mayoria = None                 # para que reservar_mayoria lo calcule de nuevo
    reservar_mayoria()
    color_mayoria = 3                  # Descomentar para forzar un color concreto (1-4)

    posicion_actual = 0                  # 0 = línea de abajo (inicio)
    lado_posicion_actual = 0             # 0 = lado izquierdo (abajo)
    await bajar_elevador()
    await subir_elevador()
    await agarrar_mayoria(color_mayoria)
    print("Fin prueba mayoría | color:", color_mayoria, "| posicion:", posicion_actual, "| lado:", lado_posicion_actual)

# ---------------------------------------------------------
# PRUEBA DEL SEGUIDOR CON REGISTRO DE DATOS
# Posición inicial: línea de abajo (0), sobre la línea vertical, mirando a 0.
# Sube siguiendo la línea hasta la 4 y baja hasta la 0.
# Al final imprime un RESUMEN corto por tramo (mandar captura de la consola para analizarlo).
# ---------------------------------------------------------
async def Ruta_prueba_seguidor():
    hub.imu.reset_heading(0)
    reg = Registro()
    await seguir_linea_contando_lineas("izquierda", 4, 0, offset=OFFSET_SEGUIDOR,
        montarse=True, distancia_montaje=MONTAJE_SIN_CAMBIO,
        vel_crucero_mm_s=VEL_MOVIMIENTO, vel_aproximacion_mm_s=VEL_APROX_MOVIMIENTO,
        vel_final_mm_s=VEL_FINAL_MOVIMIENTO, registro=reg)
    await giro(180)
    await seguir_linea_contando_lineas("derecha", 4, 180, offset=OFFSET_SEGUIDOR,
        montarse=True, distancia_montaje=MONTAJE_SIN_CAMBIO,
        vel_crucero_mm_s=VEL_MOVIMIENTO, vel_aproximacion_mm_s=VEL_APROX_MOVIMIENTO,
        vel_final_mm_s=VEL_FINAL_MOVIMIENTO, registro=reg)
    print("Heading final:", hub.imu.heading())
    await reg.resumen()      # Resumen corto (cabe en la consola)

async def prueba_motores():
    while True:

        left_motor.dc(40)
        right_motor.dc(40)


# Inicio del Run principal

async def Run():
    voltaje = (hub.battery.voltage() / 1000.0)
    print(voltaje)
    if float(voltaje) <= 7.9 or voltaje > 8.3:
        await hub.speaker.beep(1000, 50) 
    await hub.speaker.beep(1000, 50)
    # # Espera a que el gyro termine de calibrar su bias inicial (NO mover el robot hasta el beep)
    # espera_imu = 0
    while not hub.imu.ready() and espera_imu < 3000:   # máximo 3 s de seguridad
        await wait(10)
        espera_imu += 10
    if not hub.imu.ready():
        print("ADVERTENCIA: el giroscopio no terminó de calibrar (¿se movió el robot al iniciar?)")
    hub.imu.reset_heading(0)
    await hub.speaker.beep(1500, 50)   # beep de "giroscopio listo"
    # await boton()
    reset_heading_seguro(0)
    await advertencia_bateria(boton)   # antes recibía None y fallaba si la batería estaba fuera de rango
    # # ---------------- RUTAS DE COMPETICIÓN (en orden) ----------------
    await Ruta_1_Lectura()
    await Ruta_2_Recoger_y_llevar_cemento_azules()
    await Ruta_3_recoger_ladrillos_azules()
    await Ruta_3_recoger_herramienrtas()
    await Ruta_4_resolver_izquierda()
    await Ruta_5_posicionamiento()
    await Ruta_6_resolver_derecha()
    await Ruta_7_llevar_bloques(amarillos=True)
    #await Ruta_8_ladrillos_verdes()
    #await Ruta_9_llevar_segundo_lado()
    #await Ruta_blancos()             # No se sabe si se va a usar, hay que ver si alcanza el tiempo

    # ---------------- PRUEBAS (descomentar una y comentar las rutas de arriba) ----------------
    #await prueba_camara()            # Robot quieto frente al mosaico: imprime lo que manda el ESP32 cada 0.5 s (30 s)
    # await cerrar_paletas()
    # await bajar_elevador()
    # await subir_elevador_todo()
    # await bajar_elevador()  
    # await Ruta_prueba_logica()       # Lógica con lectura aleatoria desde la línea 0, lado izquierdo
    # await llevar_a_mosaico_izquierda()
    # await dejar_bloques(90)
    # await Ruta_prueba_mayoria()      # Prueba de agarrar_mayoria desde la línea 0, lado izquierdo
    #await Ruta_prueba_seguidor()     # Prueba del seguidor con registro: imprime un resumen al final
    #await medir_trayectos_manual()   # Mide los trayectos y los guarda en la memoria del hub
   # await medir_heading_correction(HEADING_CORRECTION)   # Mide la escala del gyro girando el robot a mano (ver Extras.py)
    #await prueba_motores()           # OJO: bucle infinito
MODO_LECTURA = "aleatoria"      # Ruta 1: "camara" = lectura real | "aleatoria" = aleatorizar_lectura() | "manual" = la lista fija de Ruta_1
iniciar_esp32()   # debe ir ANTES de run_task
#race=True: el programa termina cuando Run() termina (proceso_esp32 corre para siempre)
#run_task (Run())
run_task(multitask(Run(), proceso_esp32(), race=False))

