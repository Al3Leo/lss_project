#!/usr/bin/env python3
"""
uwb_pose_node.py  -  Il nodo che dice a in_node DOVE si trova il rover
                     e QUANTO CI SI PUO' FIDARE di quella posizione.

IDEA IN UNA FRASE
-----------------
Il tag UWB montato sul rover misura le distanze dalle 4 antenne (ancore) e
calcola da solo la posizione (x, y, z) + un voto da 0 a 100 sulla qualita'
della misura (quality factor, QF). Questo nodo prende quei due dati, li
trasforma nel formato standard di ROS (PoseWithCovariance) e li passa a
in_node, che decide se il rover sta per uscire dal recinto.

DA DOVE ARRIVANO I DATI (li pubblica il driver dwm1001 del rover)
----------------------------------------------------------------
  /dwm1001_les_mode/tag/position  geometry_msgs/PointStamped   -> x, y, z
  /dwm1001_les_mode/tag/quality   dwm1001_msg/Float64Stamped   -> QF 0..100
                                  (std_msgs/Float64 se dwm1001_msg non c'e')

DOVE VANNO
----------
  uwb_pos_Qf_or   geometry_msgs/PoseWithCovariance   -> letto da in_node
  (nome del topic: posizione UWB + Qf (qualita') + or (orientamento))

COSA AGGIUNGE IL NODO RISPETTO AL DATO GREZZO
---------------------------------------------
  1. Covarianza: il QF diventa una "sigma" (errore tipico in metri).
     Piu' e' alta la sigma, prima in_node deve fermare il rover.
  2. Direzione di moto (yaw): l'UWB da' solo la posizione, non verso dove
     punta il rover. La stimo confrontando due posizioni successive.
     Serve a in_node per "prevedere" dove sara' il rover tra poco.
  3. Watchdog (sicurezza): se l'UWB smette di mandare posizioni, ripubblico
     l'ultima con una sigma enorme, cosi' in_node capisce che non sa piu'
     dove si trova il rover e lo ferma.

La parte di "impacchettamento" del messaggio e' in uwb_codec.py
(encode_pose qui, decode_pose in in_node).
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseWithCovariance

from lss_project.uwb_codec import encode_pose, quality_to_sigma, SIGMA_MIN, SIGMA_MAX

# Il driver pubblica il QF con un messaggio che ha anche il timestamp
# (Float64Stamped). Se quel pacchetto non e' installato sul PC, il driver
# usa il semplice Float64: facciamo la stessa cosa.
try:
    from dwm1001_msg.msg import Float64Stamped as QualityMsg
except ImportError:
    from std_msgs.msg import Float64 as QualityMsg


def course_from_points(p_old, p_new, sigma_xy):
    """Direzione di moto tra due punti (x, y) e quanto e' affidabile.

    yaw = atan2(dy, dx): l'angolo della freccia che va da p_old a p_new
          (0 = verso +x, pi/2 = verso +y).
    Affidabilita': se il rover si e' spostato di poco, il rumore UWB conta
    tanto e la direzione e' incerta. Formula approssimata:
          varianza_yaw = 2 * sigma_xy^2 / distanza^2
    Ritorna (yaw, varianza_yaw, distanza).
    """
    dx = p_new[0] - p_old[0]
    dy = p_new[1] - p_old[1]
    d = math.hypot(dx, dy)                       # distanza percorsa
    yaw = math.atan2(dy, dx)
    var_yaw = min(2.0 * sigma_xy ** 2 / max(d, 1e-6) ** 2, math.pi ** 2)
    return yaw, var_yaw, d


class UwbPoseNode(Node):
    def __init__(self):
        super().__init__('uwb_pose_node')

        # ---- Parametri (modificabili da config/params.yaml) ----
        self.declare_parameter('position_topic', '/dwm1001_les_mode/tag/position')
        self.declare_parameter('quality_topic', '/dwm1001_les_mode/tag/quality')
        self.declare_parameter('output_topic', 'uwb_pos_Qf_or')
        # sigma con QF=100 e con QF=0. Se li cambiamo, li cambiamo anche in
        # uwb_codec.py, altrimenti decode_pose ricostruisce un QF sbagliato.
        self.declare_parameter('sigma_xy_min', SIGMA_MIN)
        self.declare_parameter('sigma_xy_max', SIGMA_MAX)
        self.declare_parameter('min_quality', 0.0)       # sotto questo QF la posizione si scarta
        self.declare_parameter('smoothing_alpha', 1.0)   # 1.0 = nessun filtro; 0.5 = media tra nuovo e vecchio
        self.declare_parameter('min_course_dist', 0.15)  # [m] spostamento minimo per ricalcolare la direzione
        self.declare_parameter('timeout_s', 0.5)         # [s] dopo quanto la posizione e' "vecchia"
        self.declare_parameter('sigma_stale', 10.0)      # [m] sigma inviata quando i dati sono vecchi

        gp = self.get_parameter
        self.sigma_min = gp('sigma_xy_min').value
        self.sigma_max = gp('sigma_xy_max').value
        self.min_quality = gp('min_quality').value
        self.alpha = gp('smoothing_alpha').value
        self.min_course_dist = gp('min_course_dist').value
        self.timeout_s = gp('timeout_s').value
        self.sigma_stale = gp('sigma_stale').value

        # ---- Stato interno (la "memoria" del nodo tra un messaggio e l'altro) ----
        self.last_quality = None      # ultimo QF ricevuto
        self.pos = None               # ultima posizione (x, y, z)
        self.course_anchor = None     # punto di partenza per misurare la direzione
        self.yaw = 0.0                # direzione attuale [rad]
        self.var_yaw = math.pi ** 2   # all'avvio la direzione e' sconosciuta (incertezza massima)
        self.last_pos_time = None     # quando e' arrivata l'ultima posizione
        self.stale_warned = False     # per non riempire il terminale di avvisi

        # ---- Collegamenti ROS ----
        self.pub = self.create_publisher(PoseWithCovariance, gp('output_topic').value, 10)
        # Il QF e la posizione arrivano su due topic separati: il QF lo
        # memorizzo e basta; quando arriva una posizione la pubblico insieme
        # all'ultimo QF ricevuto.
        self.create_subscription(QualityMsg, gp('quality_topic').value, self.quality_cb, 10)
        self.create_subscription(PointStamped, gp('position_topic').value, self.position_cb, 10)
        # Ogni 0.1 s controllo se le posizioni hanno smesso di arrivare.
        self.create_timer(0.1, self.watchdog_cb)

        self.get_logger().info(
            f"uwb_pose_node avviato: {gp('position_topic').value} + "
            f"{gp('quality_topic').value} -> {gp('output_topic').value}")

    # ------------------------------------------------------------------
    # Callback: funzioni chiamate da ROS quando arriva un messaggio
    # ------------------------------------------------------------------
    def quality_cb(self, msg):
        """Arriva un QF: lo salvo (Float64Stamped usa .value, Float64 usa .data)."""
        self.last_quality = float(msg.value if hasattr(msg, 'value') else msg.data)

    def position_cb(self, msg):
        """Arriva una posizione: calcolo sigma e direzione, poi pubblico."""
        if self.last_quality is None:
            return  # senza QF non so quanto fidarmi: aspetto
        if self.last_quality < self.min_quality:
            self.get_logger().warn(
                f'QF {self.last_quality:.0f} < {self.min_quality:.0f}: posizione scartata',
                throttle_duration_sec=2.0)
            return

        # 1) Posizione, con filtro opzionale (media esponenziale) per ridurre il rumore
        raw = (msg.point.x, msg.point.y, msg.point.z)
        if self.pos is None or self.alpha >= 1.0:
            self.pos = raw
        else:
            a = self.alpha
            self.pos = tuple(a * r + (1.0 - a) * p for r, p in zip(raw, self.pos))

        # 2) QF -> sigma (errore tipico in metri)
        sigma_xy = quality_to_sigma(self.last_quality, self.sigma_min, self.sigma_max)

        # 3) Direzione di moto: la ricalcolo solo dopo che il rover si e'
        #    spostato di almeno min_course_dist, altrimenti il rumore UWB
        #    (qualche cm) farebbe "girare" la direzione a caso da fermo.
        if self.course_anchor is None:
            self.course_anchor = self.pos
        else:
            yaw, var_yaw, d = course_from_points(self.course_anchor, self.pos, sigma_xy)
            if d >= self.min_course_dist:
                self.yaw, self.var_yaw = yaw, var_yaw
                self.course_anchor = self.pos

        self.last_pos_time = self.get_clock().now()
        if self.stale_warned:
            self.get_logger().info('Posizione UWB di nuovo disponibile')
            self.stale_warned = False

        self.publish(sigma_xy)

    def watchdog_cb(self):
        """Sicurezza: se le posizioni non arrivano da troppo, segnalo incertezza enorme."""
        if self.last_pos_time is None:
            return
        age = (self.get_clock().now() - self.last_pos_time).nanoseconds * 1e-9
        if age > self.timeout_s:
            if not self.stale_warned:
                self.get_logger().warn(
                    f'Nessuna posizione UWB da {age:.1f} s: invio sigma = {self.sigma_stale} m')
                self.stale_warned = True
            self.publish(self.sigma_stale)

    # ------------------------------------------------------------------
    def publish(self, sigma_xy):
        """CODIFICA: impacchetto tutto nel messaggio standard e lo invio."""
        msg = encode_pose(PoseWithCovariance(),
                          x=self.pos[0], y=self.pos[1], z=self.pos[2],
                          yaw=self.yaw, sigma_xy=sigma_xy, var_yaw=self.var_yaw)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = UwbPoseNode()
    try:
        rclpy.spin(node)      # resta in ascolto finche' non si preme Ctrl+C
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
