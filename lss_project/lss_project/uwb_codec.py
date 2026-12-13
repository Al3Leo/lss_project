"""
uwb_codec.py  -  "Codifica" e "decodifica" del messaggio di posizione UWB
=========================================================================

PERCHE' ESISTE QUESTO FILE
--------------------------
Il mio nodo (uwb_pose_node) e il nodo del recinto (in_node) si parlano con un
solo messaggio standard di ROS 2: geometry_msgs/PoseWithCovariance.
Quel messaggio pero' non ha un campo "quality factor": ha solo
  - pose.position      (x, y, z)              -> dove si trova il rover
  - pose.orientation   (quaternione x,y,z,w)  -> verso dove sta andando
  - covariance         (36 numeri, matrice 6x6) -> quanto ci fidiamo dei valori sopra

Quindi servono DUE conversioni, una per parte:
  1. encode_pose()  -> la chiamo in uwb_pose_node: prendo x, y, direzione e
                       quality factor e li "impacchetto" nel messaggio.
  2. decode_pose()  -> viene chiamata in in_node: riceve il messaggio e
                       ottiene di nuovo x, y, direzione, sigma e quality factor.

Tenere le due funzioni nello STESSO file garantisce che usino le stesse regole:
se un giorno cambiamo formato, si cambia solo qui.

COME E' FATTA LA COVARIANZA (matrice 6x6 scritta in una lista da 36)
-------------------------------------------------------------------
Le 6 variabili, in ordine, sono: x, y, z, roll, pitch, yaw.
La lista e' la matrice letta riga per riga, quindi l'elemento (riga i, colonna j)
sta all'indice 6*i + j. A noi interessa solo la diagonale (le varianze):

    indice  0  = (0,0) varianza di x      [m^2]
    indice  7  = (1,1) varianza di y      [m^2]
    indice 14  = (2,2) varianza di z      [m^2]
    indice 21  = (3,3) varianza del roll  [rad^2]  (rover a terra: ~0)
    indice 28  = (4,4) varianza del pitch [rad^2]  (rover a terra: ~0)
    indice 35  = (5,5) varianza dello yaw [rad^2]

Varianza = sigma^2, dove sigma (deviazione standard) è "l'errore tipico":
sigma = 0.10 m significa "la posizione vera e' di solito entro ~10 cm".

DAL QUALITY FACTOR ALLA SIGMA
-----------------------------
Il tag DWM1001 ci da' un quality factor (QF) da 0 (pessimo) a 100 (ottimo).
Lo traduciamo in sigma cosi' (scala logaritmica, la stessa del nodo
uwb_pose_adapter gia' presente nello stack del rover):

    sigma = SIGMA_MAX * (SIGMA_MIN / SIGMA_MAX) ** (QF / 100)

    QF = 100 -> sigma = SIGMA_MIN (5 cm)
    QF =  50 -> sigma ~ 16 cm
    QF =   0 -> sigma = SIGMA_MAX (50 cm)

La formula si puo' invertire, quindi in_node puo' anche riottenere il QF.
"""
import math

# Indici della diagonale della matrice di covarianza (vedi spiegazione sopra)
COV_X, COV_Y, COV_Z = 0, 7, 14
COV_ROLL, COV_PITCH, COV_YAW = 21, 28, 35

# Valori di default della conversione QF -> sigma (in metri)
SIGMA_MIN = 0.05   # sigma quando QF = 100
SIGMA_MAX = 0.50   # sigma quando QF = 0


# ---------------------------------------------------------------------------
# Conversioni QF <-> sigma
# ---------------------------------------------------------------------------
def quality_to_sigma(qf, sigma_min=SIGMA_MIN, sigma_max=SIGMA_MAX):
    """Quality factor (0..100) -> sigma in metri. QF alto = sigma piccola."""
    q = min(max(qf / 100.0, 0.0), 1.0)          # porta il QF tra 0 e 1
    return sigma_max * (sigma_min / sigma_max) ** q


def sigma_to_quality(sigma, sigma_min=SIGMA_MIN, sigma_max=SIGMA_MAX):
    """Formula inversa: sigma in metri -> quality factor (0..100).

    Se sigma e' piu' grande di sigma_max (es. il watchdog ha segnalato
    "dati vecchi" con sigma = 10 m) il risultato e' 0.
    """
    sigma = min(max(sigma, sigma_min), sigma_max)
    q = math.log(sigma / sigma_max) / math.log(sigma_min / sigma_max)
    return max(0.0, 100.0 * q)


# ---------------------------------------------------------------------------
# Conversioni angolo <-> quaternione (ROS rappresenta le rotazioni cosi')
# ---------------------------------------------------------------------------
def yaw_to_quaternion(yaw):
    """Angolo attorno all'asse z (radianti) -> quaternione (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(qx, qy, qz, qw):
    """Quaternione -> angolo attorno all'asse z (radianti, tra -pi e pi)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# ---------------------------------------------------------------------------
# 1) CODIFICA: la usa uwb_pose_node (il mio nodo)
# ---------------------------------------------------------------------------
def encode_pose(msg, x, y, z, yaw, sigma_xy, var_yaw, sigma_z=None):
    """Riempie un geometry_msgs/PoseWithCovariance gia' creato.

    msg      : PoseWithCovariance() vuoto da riempire
    x, y, z  : posizione [m] nel frame delle ancore UWB
    yaw      : direzione di moto [rad]
    sigma_xy : errore tipico su x e y [m] (ricavato dal QF)
    var_yaw  : varianza della direzione [rad^2]
    sigma_z  : errore su z [m]; se None si usa 2 * sigma_xy
    """
    if sigma_z is None:
        sigma_z = 2.0 * sigma_xy

    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)

    (msg.pose.orientation.x, msg.pose.orientation.y,
     msg.pose.orientation.z, msg.pose.orientation.w) = yaw_to_quaternion(yaw)

    cov = [0.0] * 36                 # tutti zero = nessuna correlazione tra variabili
    cov[COV_X] = sigma_xy ** 2       # varianza = sigma al quadrato
    cov[COV_Y] = sigma_xy ** 2
    cov[COV_Z] = sigma_z ** 2
    cov[COV_ROLL] = 1e-6             # il rover non si ribalta: quasi certi che sia 0
    cov[COV_PITCH] = 1e-6
    cov[COV_YAW] = var_yaw
    msg.covariance = cov
    return msg


# ---------------------------------------------------------------------------
# 2) DECODIFICA: la usa in_node per decodificare il mio messaggio
# ---------------------------------------------------------------------------
def decode_pose(msg):
    """Estrae da un PoseWithCovariance tutto quello che serve al recinto.

    Ritorna un dizionario:
      x, y        posizione [m]
      yaw         direzione di moto [rad]
      sigma_x     errore tipico su x [m]   (= radice della varianza)
      sigma_y     errore tipico su y [m]
      sigma_yaw   errore tipico sulla direzione [rad]
      quality     quality factor ricostruito (0..100)

    Esempio d'uso in in_node:
        from lss_project.uwb_codec import decode_pose
        d = decode_pose(msg)
        x_p, y_p, sigma = d['x'], d['y'], max(d['sigma_x'], d['sigma_y'])
    """
    p = msg.pose.position
    o = msg.pose.orientation
    c = msg.covariance
    sigma_x = math.sqrt(max(c[COV_X], 0.0))
    sigma_y = math.sqrt(max(c[COV_Y], 0.0))
    return {
        'x': p.x,
        'y': p.y,
        'yaw': quaternion_to_yaw(o.x, o.y, o.z, o.w),
        'sigma_x': sigma_x,
        'sigma_y': sigma_y,
        'sigma_yaw': math.sqrt(max(c[COV_YAW], 0.0)),
        'quality': sigma_to_quality(max(sigma_x, sigma_y)),
    }
