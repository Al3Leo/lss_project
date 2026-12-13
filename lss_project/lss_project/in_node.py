#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovariance, Quaternion
from math import atan2, cos, sqrt, sin




# SCOPE DEL NODO:
# Nodo per la gestione del Fancing, capisce se il rover si trova all'interno del fance e ne gestisce il rallentamento o la frenata in caso di avvicinamento ad un bordo
#

class InFenceNode(Node):
    def __init__(self):
        super().__init__('in_fence_node')
        self.get_logger().info('Nodo in_fence_vertices_node avviato')
        
        #
        # DICHIARAZIONE PARAMETRI DI CONFIGURAZIONE
        #
        
        # Vertici del fence, i vertici vanno presi in ordine crescente V_1 -> V_2 -> V_3 -> V_4 -> V_1 ipotizzando un rettangolo ad esempio, il primo vertice viene inteso come primo e collegato anche all'ultimo
        # vengono presi come sequesnze di punti come x_1, y_1 x_2, y_2, ..., x_n, y_n
        #DA METTERE POI COME DEFAULT LE POSIZIONI DELLE ANTENNE UWB
        self.declare_parameter("fence_vertices",[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0])

        # Distanza base di stop verrà usata per calcolare l'effettiva distanza di stop basata sulla qualità delle posizioni UWB
        self.declare_parameter("d_stop_base",0.40)

        # Dista di slowdown, distanza di rallentamento in metri prima D_STOP
        self.declare_parameter("d_sldw",0.80)
        
        # Frequenza di publicazione sul topic /cmd_vel
        self.declare_parameter("rate_hz",50.0)

        # Tempo in s per il calcolo della posizione proiettata in avanti per t_lh s
        self.declare_parameter("t_lh",0.20) 

        # Soglia di watchdog, il tempo dopo il quale consideriamo i dati ricevuti dai topi, scaduti.
        self.declare_parameter("t_timeout",0.50)

        # velocità massima raggiungibile dal rover sull'asse x
        self.declare_parameter("v_max",1.5)

        #
        # INIZIALIZZAZIONE PARAMETRI CONFIGURAZIONE
        #

        self.raw_vertices = self.get_parameter('fence_vertices').get_parameter_value().double_array_value
        self.fence_vertices = [(self.raw_vertices[i], self.raw_vertices[i + 1]) for i in range(0, len(self.raw_vertices), 2)]
        self.D_STOP_BASE = self.get_parameter("d_stop_base").get_parameter_value().double_value
        self.rate_hz = self.get_parameter("rate_hz").get_parameter_value().double_value
        self.t_lh = self.get_parameter("t_lh").get_parameter_value().double_value
        self.t_timeout = self.get_parameter("t_timeout").get_parameter_value().double_value
        self.d_sldw = self.get_parameter("d_sldw").get_parameter_value().double_value
        self.v_max = self.get_parameter("v_max").get_parameter_value().double_value

        #coefficenti per il calcolo delle altezze
        self.coefficents = []

        # Precalcoliamo l'inverso della distanza di slowdown perchè equivale a D_SLOW - D_STOP, rimanendo costante, lo calcoliamo una volta sola
        self.inv_d_sldw = 1.0 / self.d_sldw if self.d_sldw > 1e-6 else 0.0

        n = len(self.fence_vertices)
        for i in range(0, len(self.fence_vertices)):
            # comment: Calcoliamo i coeficienti derivanti dalla geometria del fence_verticeso 
            
            # Calcoliamo l'indice del vertice successivo
            i_next = (i+1)%n
            # Calcoliamo i delta
            delta_x = self.fence_vertices[i_next][0] - self.fence_vertices[i][0]
            delta_y = self.fence_vertices[i_next][1] - self.fence_vertices[i][1]
            
            # Calcoliamo la lunghezza del lato
            L = sqrt(delta_x**2 + delta_y**2)

            #calcolo coefficienti della retta passante per i vertici V_i e V_(i+1), questi compongono anche il versore normale della retta, che in questo caso puntano verso l'interno
            c_x = -delta_y/L
            c_y = delta_x/L
            c_0 = (self.fence_vertices[i][0]*delta_y - self.fence_vertices[i][1]*delta_x)/L

            self.coefficents.append((c_x,c_y,c_0))

        # end for

        self.uwb_x = None
        self.uwb_y = None
        self.teta = None
        self.qof = None

        self.last_odom_time = None


        self.v_joy_x = 0
        self.omega_z = 0

        self.last_joy_time = None

        self.publisher_ = self.create_publisher(Twist,"/cmd_vel_lss",2)

        self.sub_UWB = self.create_subscription(PoseWithCovariance, "/uwb_pos_Qf_or",self.uwb_callback, 1)

        # DA AGGIORNARE IL NOME DEL TOPIC AGGIORNANDO ANCHE IL NODO DUALSENSE
        self.sub_JOY = self.create_subscription(Twist, "/cmd_vel_lss",self.joy_callback, 3)
        
        self.timer = self.create_timer(1/self.rate_hz, self.distance_handler)

    def uwb_callback(self,msg):
        """
        Purpose: callback del uwb, setta le variabili dell'uwb al valore inviato
        """
        self.uwb_x = msg.pose.position.x
        self.uwb_y = msg.pose.position.y
        self.teta = self.q2Yaw_rad(msg.pose.orientation)
        self.qof = msg.covariance[0]

        # Aggiorniamo al'ultima publicazione
        self.last_odom_time = self.get_clock().now()
    # end def
    
    def joy_callback(self,msg):
        """
        Purpose: callback dei comandi del joystick, imposta la velocità da settare sul topic
        """

        self.v_joy_x = msg.linear.x
        self.omega_z = msg.angular.z

        # Aggiorniamo al'ultima publicazione
        self.last_joy_time = self.get_clock().now()
    # end def
    
    def distance_handler(self):
        """
        Purpose: Calcola le distanze da gli N lati del fence, i vertici vanno dati in ordine crescente. Per ogni lato calcoliamo le distanze dal rover al lato calcoliamo il prodotto scalare tra il vettore v sul sistema di riferimeno del uwb e il vertsore normale al lato (proiezione con segno di un vettore sull'altro moltiplicata per il modulo del vettore su cui proietta)
        In  base al prodotto scalare sappiamo se il vettore si sta allontanndo o avvicinando al lato (se v_per > 0 allora ci stiamo allontanando se v< 0 ci stiamo avvicinando), in fine solo se ci stiamo avvicinando (v_per < 0), ci fermiamo se la distanza è uguale D_STOP, iniziamo a rallentare se la distanza è compresa tra D_STOP e D_SOW. La distanza di stop si basa sulla qualità della posizione UWB

        """
        now = self.get_clock().now()
        cmd_out = Twist()

        
        if (self.uwb_x is None or self.uwb_y is None
            or self.last_odom_time is None
            or (now - self.last_odom_time).nanoseconds * 1e-9 > self.t_timeout):
            # comment: arresto di sicurezza in caso il topic non publichi più
            self.publisher_.publish(cmd_out)
            return
        # end if
        

        if (self.last_joy_time is None
            or (now - self.last_joy_time).nanoseconds * 1e-9 > self.t_timeout):
            # comment: arresto di sicurezza in caso il topic non publichi più
            self.publisher_.publish(cmd_out)
            return
        # end if

        
        # Uso quel valore piccolissimo e non 0 sia perchè stiamo usando dati già processati da varie opeazione e quindi potrebbe capitare che il valore non sia precisamente 0 e quindi per arrotondamento in float potrebbe non dare veramente 0 e poi perchè nei controller è difficile ottenre uno 0 puro
        if (abs(self.v_joy_x) < 1e-3):
            # comment: controllo se la velocità è quasi 0 del tutto nulla così da evitare i calcoli e micromovimenti
            cmd_out.linear.x = 0.0
            cmd_out.angular.z = self.omega_z
            self.publisher_.publish(cmd_out)
            return
        # end if


        # Parametri di sicurezza
        # D_STOP distanza alla quale bisogna obligatoriamente fermarsi
        D_STOP = self.D_STOP_BASE + 2.0 * (self.qof if self.qof is not None else 0 )  # Margine base + incertezza EKF
        # D_SLOW distanza alla quale bisogna progressivamente frenare il rover
        D_SLOW = D_STOP + self.d_sldw 

        # Tagliamo la velocità alla velocità massima del rover
        v_in = max(-self.v_max, min(self.v_max, self.v_joy_x))

        # Calcoliamo la velocità nel sistema di riferimento dell'UWB proiettando la velocità sul robot tramite le sue componenti x e y
        v_x = v_in * cos(self.teta)
        v_y = v_in * sin(self.teta)
        
        # Posizione del rover proiettata in avanti di un tempo t_lh per prevenire eventuali collisioni all'istante successivo
        x_p = self.uwb_x + self.t_lh * v_x
        y_p = self.uwb_y + self.t_lh * v_y

        # Troviamo il fattore di scala per la velocità del lato più vicino
        s_min = None

        for coef in self.coefficents:
            # comment: Calcolo delle distanze in base alla posizione e il prodotto scalare della velocità con la normale del lato i-essimo che stiamo con siderando per capire se ci sitiamo avvicianando o allontanndo ad esso
            
            # Se la d = 0  allora siamo sul lato, se d < 0 allora siamo fuori dal fancing, de d > 0 allora siamo nel fancing,
            d_i = x_p*coef[0]+y_p*coef[1]+coef[2]

            # Se il prodotto scalare di v_uwb(v_x,v_y) per la normale al lato n(c_x,c_y) è < 0 allora ci stiamo avvicinando al muro altrimenti ci allontaniamo.
            v_per = v_x*coef[0]+v_y*coef[1]

            s_i = 0
            if (v_per >= 0):
            # comment: Ci stiamo allontanando dal lato in analisi
                s_i = 1
            # end if
            else:
                # comment: ci stiamo avvicinando
                if (d_i > D_SLOW):
                    # comment: Ci stiamo avvicinando al lato ma siamo acora abbastanza lontano
                    s_i = 1
                # end if
                elif (d_i>D_STOP):
                    # comment: Siamo nel rainge di slow 
                    s_i = (d_i-D_STOP)*self.inv_d_sldw

            #end if
            if (s_min is None or s_i < s_min):
                # comment: 
                s_min = s_i
            # end if
        # end for
        
        cmd_out.linear.x = v_in * s_min
        cmd_out.angular.z = self.omega_z

        self.publisher_.publish(cmd_out)
    
    @staticmethod
    def q2Yaw_rad(q: Quaternion) -> float:
        """
        Purpose: restituisce l'angolo di yaw in radianti
        """
        return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))    # end def
# end def
    

def main(args=None):
    rclpy.init(args=args)
    node = InFenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()