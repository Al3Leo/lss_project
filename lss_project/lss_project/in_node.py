#!/usr/bin/env python3
import rclpy
from rclpy.node import Node, math
from geometry_msgs.msg import Twist, PoseWithCovariance, Pose




class InPoligonNode(Node):
    def __init__(self):
        super().__init__('in_poligon_node')
        self.get_logger().info('Nodo in_poligon_node avviato')
        
        #
        # DICHIARAZIONE PARAMETRI DI CONFIGURAZIONE
        #
        
        # Vertici del poligono presi in ordine crescente V_1 -> V_2 -> V_3 -> V_4 -> V_1, il primo vertice viene inteso come primo e collegato anche all'ultimo
        # vengono presi come sequesnze di punti come x_1, y_1 x_2, y_2, ..., x_n, y_n
        #DA METTERE POI COME DEFAULT LE POSIZIONI DELLE ANTENNE UWB

        self.declare_parameter("poligon",[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 10.0, 10.0])

        # Distanza base di stop verrà usata per calcolare l'effettiva distanza di stop basata sulla qualità delle posizioni UWB
        self.declare_parameter("d_stop_base",40.0)

        #
        # INIZIALIZZAZIONE PARAMETRI CONFIGURAZIONE
        #
        raw_vertices = self.get_parameter('poligon').get_parameter_value().double_array_value
        poligon_vertices = [(raw_vertices[i], raw_vertices[i + 1]) for i in range(0, len(raw_vertices), 2)]

        D_STOP_BASE = self.get_parameter("d_stop_base").get_parameter_value().double_value

        # Vettori normali precalcolati per il lato
        self.norms = []

        #coefficenti per il calcolo delle altezze
        self.coefficents = []

        self.distances = []

        for i in range(0, len(poligon_vertices), 2):
            # comment: Calcoliamo i coeficienti derivanti dalla geometria del poligono 

            # Calcoliamo i delta
            delta_x = poligon_vertices[0][i+1] - poligon_vertices[0][i]
            delta_y = poligon_vertices[1][i+1] - poligon_vertices[1][i]
            
            # Calcoliamo la lunghezza del lato
            L = math.sqrt(delta_x**2 + delta_y**2)

            #calcolo coefficienti della retta passante per i vertici V_i e V_(i+1), questi compongono anche il versore normale della retta, che in questo caso puntano verso l'interno
            c_x = -delta_y/L
            c_y = delta_x/L
            c_0 = (poligon_vertices[0][i]*delta_y - poligon_vertices[1][i]*delta_x)/L

            self.norms.append((c_x,c_y))

            self.coefficents.append((c_x,c_y,c_0))

        # end for

        self.publisher_ = self.create_publisher(Twist,"\cmd_vel_lss",2)
        self.subscription = self.create_subscription(PoseWithCovariance, "uwb_pos_Qf_or",self.distance_handler, 1)

    def distance_handler(self,msg):
        """
        Purpose: Calcola le distanze da gli N lati del poligono, i vertici vanno dati in ordine crescente
        """

        
        pose = msg.data.pose
        
        # Posizione del rover
        x_p = pose.position.x
        y_p = pose.position.y

        sigma = msg.data.covariance

        for coef in self.coefficents:
            # comment: 

            self.distances.append(x_p*coef[0]+y_p*coef[1]+coef[2])

        # end for


    
# end def

def main(args=None):
    rclpy.init(args=args)
    node = InPoligonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()