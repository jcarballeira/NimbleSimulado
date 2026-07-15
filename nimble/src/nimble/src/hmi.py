#!/bin/python3

import rclpy
from rclpy.node import Node
from nimble_interfaces.msg import Measurements, TherapyRequirements, HmiCables, CartesianTrajectory
from std_msgs.msg import Header, Bool, Int32, Float32, Int32MultiArray, String
import threading
import time
import numpy as np
import base64
from io import BytesIO
from PIL import Image
import matplotlib.pyplot as plt

from hmi_web.flask_class import FlaskApp

class HmiPublisher(Node):
    
    def close(self):
        # Para el servidor Flask inmediatamente
        self.webHmi.shutdown()  # implementa shutdown en tu FlaskApp
        rclpy.shutdown()


    def __init__(self):
        super().__init__('hmi_publisher')
        self.publisher_measur_ = self.create_publisher(Measurements, 'measurements', 10)
        self.publisher_th_req_ = self.create_publisher(TherapyRequirements, 'therapy_requirements', 10)
        self.publisher_assist_lev_ = self.create_publisher(Int32MultiArray, 'assistLevel', 10)
        self.publisher_joint_limits_ = self.create_publisher(Int32MultiArray, 'jointLimits', 10)
        self.publisher_frame_assist_lev_ = self.create_publisher(Int32, 'frame_assist_level', 10)
        self.publisher_pelvic_assist_lev_ = self.create_publisher(Int32, 'pelvic_assist_level', 10)
        self.publisher_modo_exo_ = self.create_publisher(Int32, 'executionMode', 10)
        self.publisher_hmi_cables_ = self.create_publisher(HmiCables, 'hmi_cables', 10)
        #self.publisher_direccion_manual_ = self.create_publisher(Int32, 'direccion_manual', 10)
        self.publisher_modo_manual_ = self.create_publisher(Bool, 'modo_manual', 10)
        self.last_estado = None
        self.last_modo_exo = 0
        self.executionMode_msg = 0

        self.cartesian_target_subscription = self.create_subscription(
            CartesianTrajectory,'cartesian_target',
            self.cartesian_target_callback,10)
        self.cartesian_target_msg = None
        
        self.cartesian_state_subscription = self.create_subscription(
            CartesianTrajectory,'cartesian_state',
            self.cartesian_state_callback,10)
        self.cartesian_state_msg = None

        self.traj_plot_subscription = self.create_subscription(
            String,
            'traj_plot',
            self.traj_plot_callback,
            10
        )
        self.executionMode_subscription = self.create_subscription(
            Int32,
            'executionMode',
            self.execution_mode_callback,
            10
        )        

        self.global_state_display = 0  # valor inicial
        self.global_state_sub = self.create_subscription(
            Int32,'global_state',
            self.global_state_callback,10)
        self.step_target_subscription = self.create_subscription(
            TherapyRequirements,'step_target',self.step_target_callback,10)
        self.real_length_subscription = self.create_subscription(
            Float32,'step_length_real',self.real_length_callback,10)
        self.real_height_subscription = self.create_subscription(
            Float32,'step_foot_clearance_real',self.real_height_callback,10)
       
        
        

        # TODO: The cartesian_state probably have a buffer, if the buffer is implemented, get only the last element

        # TODO: Clean the parameters if the HMI is confirmed
        self.yamlNamespace = 'hmi'
        self.declare_parameters(
            namespace=self.yamlNamespace,
            parameters=[
                ('height', 175.0),
                ('femur', 42.0),
                ('tibia', 40.0),
                ('distance_to_heel', 5.0),
                ('distance_to_toe', 16.65),
                ('height_ankle', 10.0),
                ('depth_pelvis', 0.0),
                ('width_pelvis', 27.0),
                ('width_cdpr', 37.0),
                ('min_assist_level', 80),
                ('max_assist_level', 80),
                ('frame_assist_level', 100),
                ('pelvic_assist_level', 100),
                ('speed', 0),
                ('step_length', 0),
                ('step_height', 0),
                ('estado',1),
                ('modo_exo',0),
                ('ciclos',0),
                ('corriente', 0),
                ('cables_confirmed', False),
                ('adjust_cables', False),
                ('direccion_manual', 0),
                ('modo_manual', False)
            ]
        )
        self.timer_ = self.create_timer(1.0, self.publisher_callback)

        # Runs the flask app
        self.webHmi = FlaskApp(self)
        self.flask_thread = threading.Thread(target=self.webHmi.run)
        self.flask_thread.start()

    def traj_plot_callback(self, msg):
        self.get_logger().info("Recibido plot desde NN_service")
        
        # Convertir Base64 a imagen (opcional, para pasar al frontend)
        img_bytes = base64.b64decode(msg.data)
        buf = BytesIO(img_bytes)
        img = Image.open(buf).convert("RGB")  # 👈 AÑADIR ESTO
        # Mostrar la imagen usando matplotlib
        #plt.imshow(img)
        #plt.axis('off')  # Sin ejes
        #plt.show()
        self.latest_image = img

    def real_length_callback(self, msg):
        self.real_step_length = msg.data*100

    def real_height_callback(self, msg):
        self.real_step_height = msg.data *100       

    def step_target_callback(self, msg):
        # Guarda el mensaje recibido para su uso en el callback del cartesian_target
        self.actual_step_length = msg.step_length*100
        self.actual_step_height = msg.step_height *100  

    def global_state_callback(self, msg):
        self.global_state_display = msg.data

    def cartesian_state_callback(self, msg):
        #if self.cartesian_state_msg is not None:
        multiplier = 100   

           # data1 = self.webHmi.set_articulation_positions( 'exo1', multiplier,
           #     self.cartesian_state_msg.left_knee[-1],
            #    self.cartesian_state_msg.right_knee[-1],
             #   self.cartesian_state_msg.left_pelvis[-1],
              #  self.cartesian_state_msg.right_pelvis[-1],
          #      self.cartesian_state_msg.left_hip[-1],
           #     self.cartesian_state_msg.right_hip[-1],
            #    self.cartesian_state_msg.left_ankle[-1],
             #   self.cartesian_state_msg.right_ankle[-1],
              #  self.cartesian_state_msg.left_heel[-1],
               # self.cartesian_state_msg.right_heel[-1],
                #self.cartesian_state_msg.left_toe[-1],
                #self.cartesian_state_msg.right_toe[-1]
        #)

        data1 = self.webHmi.set_articulation_positions( 'exo1', multiplier,
                                                        
            msg.left_knee[0],
            msg.right_knee[0],
            msg.left_pelvis[0],
            msg.right_pelvis[0],
            msg.left_hip[0],
            msg.right_hip[0],
            msg.left_ankle[0],
            msg.right_ankle[0],
            msg.left_heel[0],
            msg.right_heel[0],
            msg.left_toe[0],
            msg.right_toe[0]
                
        )

        data3 = {
            'exo_frame_x': msg.base_pelvis[0].x * multiplier,
            'exo_frame_y': msg.base_pelvis[0].y * multiplier,
            'exo_frame_z': msg.base_pelvis[0].z * multiplier
        }
        self.webHmi.data = {**data1, **data3} #sustituir por lo siguiente comentado si se quiere un segundo exo con la trayectoria ideal
        #if self.cartesian_target_msg is not None:
        #    data2 = self.webHmi.set_articulation_positions( 'exo2', multiplier,
        #    self.cartesian_target_msg.left_knee[-1],
        #    self.cartesian_target_msg.right_knee[-1],
        #    self.cartesian_target_msg.left_pelvis[-1],
        #    self.cartesian_target_msg.right_pelvis[-1],
        #    self.cartesian_target_msg.left_hip[-1],
        #    self.cartesian_target_msg.right_hip[-1],
        #    self.cartesian_target_msg.left_ankle[-1],
        #    self.cartesian_target_msg.right_ankle[-1],
        #    self.cartesian_target_msg.left_heel[-1],
        #    self.cartesian_target_msg.right_heel[-1],
        #    self.cartesian_target_msg.left_toe[-1],
        #    self.cartesian_target_msg.right_toe[-1]
        #    )
        #    self.webHmi.data = {**data1, **data2, **data3}
        #else:
        #    self.webHmi.data = {**data1, **data3}

    def execution_mode_callback(self, msg):
        self.executionMode_msg = msg.data   
        
            
    def cartesian_target_callback(self, msg):
        # Guarda el mensaje recibido para su uso en el callback del cartesian_target
        self.cartesian_target_msg = msg

    # Runs the Flask app
    def run_flask(self):
        self.webHmi.run()

    # Publish measurements and therapy requirements 
    def publisher_callback(self):
        meas_msg = Measurements()
        th_req_msg = TherapyRequirements()
        assist_lev_msg = Int32MultiArray()
        joint_limits_msg = Int32MultiArray()
        hmi_cables_msg = HmiCables()
        frame_assist_msg=Int32()
        pelvic_assist_msg=Int32()
        modo_exo_msg=Int32()
       #direccion_manual_msg=Int32()
        modo_manual_msg = Bool()
        #Tomar medidas de paciente desde fichero o web HMI (pasar a metros)
        meas_msg.height = self.get_parameter('hmi.height').get_parameter_value().double_value/100
        meas_msg.femur = self.get_parameter('hmi.femur').get_parameter_value().double_value/100
        meas_msg.tibia = self.get_parameter('hmi.tibia').get_parameter_value().double_value/100
        meas_msg.distance_to_heel = self.get_parameter('hmi.distance_to_heel').get_parameter_value().double_value/100
        meas_msg.distance_to_toe = self.get_parameter('hmi.distance_to_toe').get_parameter_value().double_value/100
        meas_msg.height_ankle = self.get_parameter('hmi.height_ankle').get_parameter_value().double_value/100
        meas_msg.depth_pelvis = self.get_parameter('hmi.depth_pelvis').get_parameter_value().double_value/100
        meas_msg.width_pelvis = self.get_parameter('hmi.width_pelvis').get_parameter_value().double_value/100
        meas_msg.width_cdpr = self.get_parameter('hmi.width_cdpr').get_parameter_value().double_value/100
        meas_msg.header = Header()
        meas_msg.header.stamp = self.get_clock().now().to_msg()
        
        #meas_msg.femur = float(self.webHmi.ciclos/10)

        self.publisher_measur_.publish(meas_msg)

        th_req_msg.min_assist_level = self.get_parameter('hmi.min_assist_level').get_parameter_value().integer_value
        th_req_msg.max_assist_level = self.get_parameter('hmi.max_assist_level').get_parameter_value().integer_value
        
        frame_assist_msg.data = self.webHmi.frame_assist_level
        self.publisher_frame_assist_lev_.publish(frame_assist_msg)
        pelvic_assist_msg.data = self.webHmi.pelvic_assist_level
        self.publisher_pelvic_assist_lev_.publish(pelvic_assist_msg)

        if self.global_state_display in (1, 2, 5, 6, 7):  # Estados en los que se permite cambiar el modo de exo (START, STAND, STOP, SIT, MANUAL))
            current_modo_exo = self.webHmi.modo_exo
            
            # Verificar si ha cambiado
            if current_modo_exo != self.last_modo_exo:
                modo_exo_msg.data = current_modo_exo
                self.publisher_modo_exo_.publish(modo_exo_msg)
                self.last_modo_exo=current_modo_exo
                
                

        #direccion_manual_msg.data = self.webHmi.direccion_manual
        #self.publisher_direccion_manual_.publish(direccion_manual_msg)
        modo_manual_msg.data = self.webHmi.modo_manual
        self.publisher_modo_manual_.publish(modo_manual_msg)

        #meas_msg.height = self.get_parameter('speed').get_parameter_value().double_value
        #th_req_msg.step_length = self.get_parameter('step_length').get_parameter_value().double_value
        #th_req_msg.step_height = self.get_parameter('step_height').get_parameter_value().double_value
        
        th_req_msg.step_length = float(self.webHmi.step_length)/100
        th_req_msg.step_height = float(self.webHmi.step_height)/100
        th_req_msg.speed = float(self.webHmi.speed)*float(self.webHmi.step_length)/(100*60*2)
        
        current_estado = self.webHmi.estado

        # Verificar si ha cambiado
        if current_estado != self.last_estado:
            th_req_msg.estado = current_estado  # Asignar el nuevo estado
            self.webHmi.estado = 0

        #th_req_msg.estado = self.webHmi.estado
        th_req_msg.ciclos = self.webHmi.ciclos
        th_req_msg.min_assist_level = self.webHmi.min_assist_level
        th_req_msg.header = Header()
        th_req_msg.header.stamp = self.get_clock().now().to_msg()
        th_req_msg.direccion_manual = self.webHmi.direccion_manual
        
        self.publisher_th_req_.publish(th_req_msg)

        hmi_cables_msg.cables.data = self.webHmi.cables
        hmi_cables_msg.corriente = self.webHmi.corriente
        hmi_cables_msg.cables_confirmed = self.webHmi.cables_confirmed
        hmi_cables_msg.adjust_cables= self.webHmi.adjust_cables
        hmi_cables_msg.offset_vertical = self.webHmi.offset_vertical
        hmi_cables_msg.offset_horizontal = self.webHmi.offset_horizontal
        hmi_cables_msg.offset_alpha = self.webHmi.offset_alpha
        hmi_cables_msg.header = Header()
        hmi_cables_msg.header.stamp = self.get_clock().now().to_msg()

        self.publisher_hmi_cables_.publish(hmi_cables_msg)

        assist_level = self.webHmi.assist_level
        # Limitar los valores entre 0 y 100
        assist_level = [max(0, min(100, value)) for value in assist_level]
        assist_lev_msg.data =  assist_level

        joint_limits_msg.data = self.webHmi.joint_limits
        #print(type(self.webHmi.assist_level[1]))
        #print(assist_lev_msg)

        self.publisher_assist_lev_.publish(assist_lev_msg)
        self.publisher_joint_limits_.publish(joint_limits_msg)
        
def main(args=None):

    rclpy.init(args=args)
    hmi_publisher = HmiPublisher()
    rclpy.spin(hmi_publisher)

    hmi_publisher.flask_thread.join()
    hmi_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()