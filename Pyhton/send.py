import cv2 as cv
import cv2.aruco as aruco
import numpy as np
import socket
from collections import deque
import pygame

# ==========================
# 1. CONFIGURACIÓN UDP
# ==========================
# Dirección IP y puerto de la ESP32 que recibirá los comandos de velocidad
UDP_IP = "192.168.54.103"  # ← Cambiar por la IP de tu ESP32
UDP_PORT = 12345           # Debe coincidir con el puerto abierto por la ESP32

# Creamos el socket UDP (AF_INET = IPv4, SOCK_DGRAM = UDP)
udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ==========================
# 2. CONFIGURACIÓN de ArUco
# ==========================
# Tamaño real (en metros) de cada marcador ArUco en el mundo físico
MARKER_SIZE_METERS = 0.1

# IDs de marcadores que usaremos: 
#   0 → marcador de referencia (origen del sistema de coordenadas)
#   1 → marcador colocado en el robot móvil
#   2 → marcador colocado en el objetivo
MARKER_IDS = [0, 1, 2]

# Obtenemos el diccionario predefinido de ArUco (4x4 bits, 50 variantes)
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)

# Parámetros del detector (umbralización, filtros, etc.). Se pueden ajustar si es necesario.
parameters = aruco.DetectorParameters()

# Creamos el objeto detector con el diccionario y parámetros configurados
detector = aruco.ArucoDetector(aruco_dict, parameters)

# ==========================
# 3. CONFIGURACIÓN de CÁMARA
# ==========================
# Abrimos el dispositivo de captura en el índice 2 (puede cambiar dependiendo del sistema)
# cv.CAP_ANY deja que OpenCV elija el backend disponible automáticamente.
cap = cv.VideoCapture(2, cv.CAP_ANY)

# Parámetros intrínsecos de la cámara (fx, fy, cx, cy) y distorsiones k1, k2, p1, p2, k3
camera_params = [961.36447279, 961.12297588, 634.79417975, 330.2939172]
camera_matrix = np.array([
    [camera_params[0], 0,               camera_params[2]],
    [0,               camera_params[1], camera_params[3]],
    [0,               0,               1]
], dtype=np.float32)

# Coeficientes de distorsión radial y tangencial (k1, k2, p1, p2, k3)
dist_coeffs = np.array([0.05548181, -0.21045458, -0.00040968, -0.00163884, 0.19830425])

# ==========================
# 4. PARÁMETROS DEL ROBOT (Campos potenciales)
# ==========================
kv = 2.5       # Ganancia para la velocidad lineal (v = kv * distancia)
kw = 6         # Ganancia para la velocidad angular (w = kw * seno(ángulo error))
rp = 0.08      # Radio de repulsión: si la distancia es menor a rp, v = 0 (no avanza)
ap = 0.25      # Margen angular (radianes) bajo el cual w = 0 (ya está alineado)
r_rueda = 0.03 # Radio de cada rueda del robot (en metros)
l_eje = 0.12   # Distancia entre ejes (separación de ruedas) en metros

# ==========================
# 5. FILTRO PROMEDIADOR
# ==========================
# Cantidad de lecturas a promediar para obtener pose más estable
N_READINGS = 1  # Si se desea suavizar lecturas, aumentar (e.g., 5 o 10)

# Creamos diccionarios cuyas claves son los IDs de marcadores y valores colas de tamaño N_READINGS
# Almacenaremos vectores de rotación (rvec) y traslación (tvec) para cada marcador
rvec_buffers = {marker_id: deque(maxlen=N_READINGS) for marker_id in MARKER_IDS}
tvec_buffers = {marker_id: deque(maxlen=N_READINGS) for marker_id in MARKER_IDS}

# ==========================
# 6. INICIALIZACIÓN DE PYGAME para joystick Xbox
# ==========================
pygame.init()
pygame.joystick.init()

joystick = None
try:
    if pygame.joystick.get_count() > 0:
        joystick = pygame.joystick.Joystick(0)
        joystick.init()
        print(f"Joystick detectado: {joystick.get_name()}")
    else:
        print("No se detectó ningún joystick.")
except pygame.error as e:
    print(f"Error al inicializar joystick: {e}")
    joystick = None

# Modo de control: MANUAL o AUTOMÁTICO
MANUAL_MODE = 0
AUTOMATIC_MODE = 1
current_mode = MANUAL_MODE  # Por defecto iniciamos en modo manual

# Bandera para evitar múltiples cambios de modo con una sola pulsación de botón
button_a_pressed_prev = False

# Sensibilidad máxima del joystick: 
#   JOYSTICK_SENSITIVITY_V → velocidad lineal máxima (m/s)
#   JOYSTICK_SENSITIVITY_W → velocidad angular máxima (rad/s)
JOYSTICK_SENSITIVITY_V = 2.8
JOYSTICK_SENSITIVITY_W = 30

# ==========================
# 7. FUNCIONES AUXILIARES
# ==========================

def obtener_matriz_homogenea(rvec, tvec):
    """
    Genera la matriz homogénea 4x4 a partir de rvec (Rodrigues) y tvec (vector de traslación).
    rvec: vector de rotación 3x1 (Rodrigues)
    tvec: vector de traslación 3x1
    Retorna T (4x4) que combina rotación y traslación en un solo objeto.
    """
    # Convertimos rvec (3x1) a matriz de rotación 3x3 usando cv.Rodrigues
    R, _ = cv.Rodrigues(rvec)
    # Creamos matriz identidad 4x4
    T = np.eye(4)
    # Asignamos la rotación en la parte superior izquierda 3x3
    T[:3, :3] = R
    # Asignamos el vector de traslación en la última columna (3 primeras filas)
    T[:3, 3] = tvec.flatten()
    return T

def transformar_a_referencia_0(T_obj, T_ref):
    """
    Transforma la pose T_obj (matriz homogénea 4x4) de la cámara a un
    sistema de referencia cuyo origen está en el marcador de referencia (T_ref).
    T_ref: matriz homogénea 4x4 de la cámara al marcador 0 (referencia).
    Retorna T_0_obj = inv(T_ref) @ T_obj.
    """
    # Calculamos la inversa de la matriz de referencia (cámara → marcador 0)
    T_0_cam = np.linalg.inv(T_ref)
    # Multiplicamos: obtiene la pose del objeto en sistema de referencia 0
    return T_0_cam @ T_obj

def mapear_velocidad(val):
    """
    Mapear una velocidad (float) en rango arbitrario (m/s o rad/s) 
    al rango de control de la ESP32: entero [-255, 255].
    """
    return max(-255, min(255, int(val)))

def enviar_velocidades_udp(vl, vr):
    """
    Construye el mensaje formateado "vl,vr", lo codifica en bytes
    y envía por socket UDP a la ESP32. 
    vl, vr: valores enteros en [-255, 255].
    """
    try:
        # Formateamos con dos decimales
        data = f"{vl:.2f},{vr:.2f}".encode()
        udp_socket.sendto(data, (UDP_IP, UDP_PORT))
        print(f"Enviado -> vL: {vl:.2f}, vR: {vr:.2f}")
    except Exception as e:
        print(f"Error UDP: {e}")

def calcular_campos_potenciales(xr, yr, a_r, xo, yo):
    """
    Calcula velocidades lineal (v) y angular (w) mediante
    el método de campos potenciales:
      - xr, yr: posición actual del robot en sistema de referencia 0.
      - a_r: orientación actual del robot (radianes).
      - xo, yo: posición del objetivo en el mismo sistema.
    Retorna tupla (v, w).
    """
    # Distancia euclidiana entre robot y objetivo
    d = np.sqrt((xo - xr)*2 + (yo - yr)*2)

    # Velocidad lineal: proporcional a d si d > rp, en otro caso 0 (repulsión cercano)
    v = kv * d if d > rp else 0

    # Dirección deseada hacia el objetivo en grados (0–360)
    a_o = np.degrees(np.arctan2(yo - yr, xo - xr)) % 360
    # Convertimos orientación actual a grados
    a_r_deg = np.degrees(a_r)

    # Diferencia angular en grados
    da = a_o - a_r_deg
    # Ajustamos rango a [-180, 180]
    if da > 180:
        da -= 360
    if da < -180:
        da += 360

    # Si el error angular absoluto es mayor o igual a ap (radianes convertidos a grados),
    # giro proporcional usando seno del ángulo en radianes
    w = kw * np.sin(np.radians(da)) if abs(da) >= np.degrees(ap) else 0

    return v, w

def diferencial_inverse_kinematics(v, w, r, l):
    """
    Cálculo de cinemática inversa diferencial:
      - v: velocidad lineal deseada (m/s).
      - w: velocidad angular deseada (rad/s).
      - r: radio de las ruedas (m).
      - l: distancia entre ejes (m).
    Retorna (vl, vr):
      - vl: velocidad de rueda izquierda (en rev/s o rad/s según convención).
      - vr: velocidad de rueda derecha.
    Fórmula:
      vl = (2*v - w*l) / (2*r)
      vr = (2*v + w*l) / (2*r)
    """
    vl = (2*v - w*l) / (2*r)
    vr = (2*v + w*l) / (2*r)
    return vl, vr

# ==========================
# 8. BUCLE PRINCIPAL
# ==========================
while True:
    # --------- 8.1. Manejo de eventos de Pygame (para joystick) ---------
    for event in pygame.event.get():
        if event.type == pygame.JOYBUTTONDOWN:
            # Botón A de Xbox suele ser 0
            if joystick and event.button == 0:
                button_a_pressed_prev = True

        elif event.type == pygame.JOYBUTTONUP:
            if joystick and event.button == 0 and button_a_pressed_prev:
                # Cambiamos de modo al soltar el botón A
                current_mode = AUTOMATIC_MODE if current_mode == MANUAL_MODE else MANUAL_MODE
                modo_texto = "AUTOMÁTICO" if current_mode == AUTOMATIC_MODE else "MANUAL"
                print(f"Cambiando a modo: {modo_texto}")
                button_a_pressed_prev = False

    # --------- 8.2. Captura de frame de la cámara ---------
    ret, frame = cap.read()
    if not ret:
        # Si falla la lectura, salimos del bucle
        break

    # Inicializamos velocidades finales en 0
    final_vl = 0
    final_vr = 0

    # Texto y color para mostrar estado en pantalla
    status_text = ""
    status_color = (255, 255, 255)  # Blanco como fondo inicial

    # --------- 8.3. Lógica de control según el modo ---------
    if current_mode == MANUAL_MODE:
        status_text = "MODO: MANUAL"
        status_color = (0, 0, 255)  # Azul

        if joystick:
            # Leemos ejes del joystick
            axis_left_y = -joystick.get_axis(1)  # Adelante/atrás invirtiendo signo
            axis_left_x = joystick.get_axis(0)   # Izquierda/derecha

            # Calculamos velocidades deseadas en modo manual
            v_manual = axis_left_y * JOYSTICK_SENSITIVITY_V
            w_manual = axis_left_x * JOYSTICK_SENSITIVITY_W

            # Obtenemos velocidades de ruedas usando cinemática diferencial
            final_vl, final_vr = diferencial_inverse_kinematics(v_manual, w_manual, r_rueda, l_eje)
        else:
            # Si no hay joystick, detenemos el robot
            final_vl, final_vr = 0, 0
            status_text += " (Joystick NO detectado)"
            status_color = (0, 0, 255)  # Rojo para indicar falla de joystick

    elif current_mode == AUTOMATIC_MODE:
        status_text = "MODO: AUTOMÁTICO"
        status_color = (0, 255, 0)  # Verde

        # Detectamos marcadores ArUco en el frame actual
        corners, ids, _ = detector.detectMarkers(frame)

        if ids is not None:
            # Dibujamos los rectángulos alrededor de los marcadores detectados
            aruco.drawDetectedMarkers(frame, corners, ids)

            # Estimamos pose de cada marcador: devuelve rvecs, tvecs
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
                corners, MARKER_SIZE_METERS, camera_matrix, dist_coeffs
            )

            # --------- 8.3.1. FILTRO PROMEDIADOR para suavizar rvec y tvec ---------
            filtered_poses = {}
            for i, id_val_np in enumerate(ids.flatten()):
                id_val = int(id_val_np)
                if id_val in MARKER_IDS:
                    # Guardamos en buffers circulares
                    rvec_buffers[id_val].append(rvecs[i][0])
                    tvec_buffers[id_val].append(tvecs[i][0])

                    # Dibujamos ejes del marcador para verificar orientación
                    cv.drawFrameAxes(frame, camera_matrix, dist_coeffs,
                                     rvecs[i][0], tvecs[i][0], 0.05)

                    # Si tenemos suficientes lecturas (N_READINGS), promediamos
                    if len(rvec_buffers[id_val]) == N_READINGS:
                        avg_rvec = np.mean(list(rvec_buffers[id_val]), axis=0)
                        avg_tvec = np.mean(list(tvec_buffers[id_val]), axis=0)
                        filtered_poses[id_val] = (avg_rvec, avg_tvec)
                    # Si no hay suficientes lecturas, ignoramos hasta llenar buffer
                # else:
                #     # Podemos reportar marcadores no esperados si lo deseamos
                #     print(f"⚠ Marcador con ID {id_val} no está en MARKER_IDS. Se ignora.")

            # --------- 8.3.2. Control solo si detectamos todos los marcadores esenciales ---------
            if 0 in filtered_poses and 1 in filtered_poses and 2 in filtered_poses:
                # Obtenemos matrices homogéneas (4x4) de cámara a cada marcador
                T_cam_0 = obtener_matriz_homogenea(*filtered_poses[0])
                T_cam_1 = obtener_matriz_homogenea(*filtered_poses[1])
                T_cam_2 = obtener_matriz_homogenea(*filtered_poses[2])

                # Transformamos pose del robot y objetivo a sistema de referencia 0
                T_0_1 = transformar_a_referencia_0(T_cam_1, T_cam_0)
                T_0_2 = transformar_a_referencia_0(T_cam_2, T_cam_0)

                # Extraemos coordenadas (x, y) y orientación (theta) del robot
                xr = T_0_1[0, 3]
                yr = T_0_1[1, 3]
                theta_r = np.arctan2(T_0_1[1, 0], T_0_1[0, 0])

                # Extraemos coordenadas del objetivo
                xo = T_0_2[0, 3]
                yo = T_0_2[1, 3]

                # Calculamos velocidades lineal (v) y angular (w) por campos potenciales
                v, w = calcular_campos_potenciales(xr, yr, theta_r, xo, yo)

                # Convertimos a velocidades de rueda con cinemática diferencial
                final_vl, final_vr = diferencial_inverse_kinematics(v, w, r_rueda, l_eje)
                # print(f"Pose Robot: ({xr:.2f}, {yr:.2f}), Theta: {np.degrees(theta_r):.2f}°")
                # print(f"Pose Objetivo: ({xo:.2f}, {yo:.2f}), v = {v:.2f}, w = {w:.2f}")
            else:
                # Si falta algún marcador esencial, detenemos el robot
                final_vl, final_vr = 0, 0
                status_text += " (Esperando marcadores esenciales)"
                status_color = (0, 165, 255)  # Naranja
        else:
            # Si no detectamos ningún ArUco, detenemos el robot
            final_vl, final_vr = 0, 0
            status_text += " (Sin detección ArUco)"
            status_color = (0, 165, 255)  # Naranja

    # --------- 8.4. ENVÍO DE COMANDOS por UDP a la ESP32 ---------
    # Mapeamos a rango [-255, 255] y enviamos
    vl_mapped = mapear_velocidad(final_vl)
    vr_mapped = mapear_velocidad(final_vr)
    enviar_velocidades_udp(vl_mapped, vr_mapped)

    # --------- 8.5. VISUALIZACIÓN y SALIDA ---------
    # Mostramos el estado (modo, errores) en el frame
    cv.putText(frame, status_text, (10, 30), cv.FONT_HERSHEY_SIMPLEX, 1, status_color, 2, cv.LINE_AA)
    cv.imshow("Control Robot", frame)

    # Si presionamos 'q', salimos del bucle y cerramos
    if cv.waitKey(1) & 0xFF == ord('q'):
        break

# Al salir, liberamos los recursos
cap.release()
cv.destroyAllWindows()
pygame.quit()
