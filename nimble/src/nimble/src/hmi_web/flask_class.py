# Link = http://127.0.0.1:5000/

from flask import Flask, render_template, request, jsonify, send_from_directory
import os
import subprocess
import signal
import logging
from functools import partial
from geometry_msgs.msg import Point
from flask import jsonify, Response
import ast
import base64
import numpy as np
import cv2
import matplotlib.pyplot as plt
import io
import rclpy

class FlaskApp:
    def __init__(self, hmi_publisher):
        
        self.app = Flask(__name__)
        # Mapear números a strings
        self.stateMap = {
            0: "SETTING",
            1: "START",
            2: "STANDING",
            3: "CONTINUOUS_WALKING",
            4: "LIMITED_WALKING",
            5: "STANDING",
            6: "SITTING",
            7: "TELEOP"
        }
        # self.ROS_PID_FILE = "/tmp/ros_pid"
        # self.CDPR_PID_FILE = "/tmp/cdpr_pid"

        self.hmi_publisher = hmi_publisher  # Guarda referencia al nodo ROS
        # Simulation positions
        self.debug = 0
        self.left_malleolus = Point(x=0.0, y=0.0, z=0.0)
        self.right_malleolus = Point(x=0.0, y=0.0, z=0.0)
        self.left_pelvis = Point(x=0.0, y=0.0, z=0.0)
        self.right_pelvis = Point(x=0.0, y=0.0, z=0.0)

        self.page_data = {}  # Additional data for the page

        # Disable Flask's default logger
        self.app.logger.disabled = True
        
        # Disable Werkzeug's logger
        log = logging.getLogger('werkzeug')
        log.disabled = True

        # Patient measurements
        self.speed = 0
        self.step_length = 0
        self.step_height = 0
        self.estado= 0
        self.modo_exo=0 # Pongo 0 porque no es ninguno. El resto son 1, 2 y 3
        self.ciclos=0
        self.min_assist_level= 100
        self.assist_level= [80,80,80,80,80,80]
        self.joint_limits= []
        self.frame_assist_level= 100
        self.pelvic_assist_level= 100
        self.cables=[0,0,0,0]
        # Patient measurements from ROS2 parameters
        self.femur = self.hmi_publisher.get_parameter('hmi.femur').value
        self.tibia = self.hmi_publisher.get_parameter('hmi.tibia').value
        self.height_ankle = self.hmi_publisher.get_parameter('hmi.height_ankle').value
        self.width_pelvis = self.hmi_publisher.get_parameter('hmi.width_pelvis').value
        self.width_cdpr = self.hmi_publisher.get_parameter('hmi.width_cdpr').value
        self.corriente=0
        self.cables_confirmed=False
        self.adjust_cables=False
        self.offset_vertical=0
        self.offset_horizontal=0
        self.offset_alpha=0

        self.direccion_manual=0
        self.modo_manual=False
	#self.max_assist_level= 100
	
        self.setup_routes()
        self.it = 0
        self.data = []

    def setup_routes(self):
        self.app.route('/')(self.index)
        self.app.route('/static/<path:filename>')(self.serve_static)
        self.app.route('/node_modules/<path:filename>')(self.serve_node_modules)
        self.app.route('/get_data', methods=['GET'])(self.send_data)
        self.app.route('/data_speed', methods=['GET'])(self.get_data_speed)
        self.app.route('/data_step_length', methods=['GET'])(self.get_data_step_length)
        self.app.route('/data_step_height', methods=['GET'])(self.get_data_step_height)
        self.app.route('/data_estado', methods=['GET'])(self.get_data_estado)
        self.app.route('/data_modo_exo', methods=['GET'])(self.get_data_modo_exo)
        self.app.route('/data_ciclos', methods=['GET'])(self.get_data_ciclos)
        self.app.route('/data_frame_assist_level', methods=['GET'])(self.get_data_frame_assist_level)
        self.app.route('/data_pelvic_assist_level', methods=['GET'])(self.get_data_pelvic_assist_level)
        #self.app.route('/data_min_assist_level', methods=['GET'])(self.get_data_min_assistance)
        self.app.route('/data_cables', methods=['GET'])(self.get_data_cables)
        self.app.route('/data_offset_vertical', methods=['GET'])(self.get_data_offset_vertical)
        self.app.route('/data_offset_horizontal', methods=['GET'])(self.get_data_offset_horizontal)
        self.app.route('/data_offset_alpha', methods=['GET'])(self.get_data_offset_alpha)
        self.app.route('/data_corriente', methods=['GET'])(self.get_data_corriente)
        self.app.route('/data_cables_confirmed', methods=['GET'])(self.get_data_cables_confirmed)
        self.app.route('/data_adjust_cables', methods=['GET'])(self.get_data_adjust_cables)
        self.app.route('/data_assistLevel', methods=['GET'])(self.get_data_assistance)
        self.app.route('/data_jointLimits', methods=['GET'])(self.get_data_joint_limits)
        self.app.route('/data_direccion_manual', methods=['GET'])(self.get_data_direccion_manual)
        self.app.route('/data_modo_manual', methods=['GET'])(self.get_data_modo_manual)
        self.app.route('/get_state_display')(self.get_state_display)
        self.app.route('/get_actual_step_length')(self.get_actual_step_length)
        self.app.route('/get_actual_step_height')(self.get_actual_step_height)
        self.app.route('/get_real_step_length')(self.get_real_step_length)
        self.app.route('/get_real_step_height')(self.get_real_step_height)
        #self.app.route("/shutdown", methods=["POST"])(self.shutdown_system)
        self.app.add_url_rule('/get_plot_image', 'get_plot_image', self.get_plot_image)
        self.app.route('/get_patient_data', methods=['GET'])(self.get_patient_data)
        self.app.route('/data_femur', methods=['GET'])(self.set_femur)
        self.app.route('/data_tibia', methods=['GET'])(self.set_tibia)
        self.app.route('/data_ankle_height', methods=['GET'])(self.set_height_ankle)
        self.app.route('/data_pelvis_width', methods=['GET'])(self.set_width_pelvis)
        self.app.route('/data_width_cdpr', methods=['GET'])(self.set_width_cdpr)
        self.app.route('/data_execution_mode', methods=['GET'])(self.get_execution_mode)

    def get_execution_mode(self):
        mode = self.hmi_publisher.executionMode_msg
        return jsonify({'mode': mode})

    def set_femur(self):
        value = request.args.get('value', type=float)
        if value is not None:
            self.femur = value
            self.hmi_publisher.set_parameters([
                rclpy.parameter.Parameter('hmi.femur',
                                        rclpy.parameter.Parameter.Type.DOUBLE,
                                        value)
            ])
        return jsonify({'value': value})


    def set_tibia(self):
        value = request.args.get('value', type=float)
        if value is not None:
            self.tibia = value
            self.hmi_publisher.set_parameters([
                rclpy.parameter.Parameter('hmi.tibia',
                                        rclpy.parameter.Parameter.Type.DOUBLE,
                                        value)
            ])
        return jsonify({'value': value})


    def set_height_ankle(self):
        value = request.args.get('value', type=float)
        if value is not None:
            self.height_ankle = value
            self.hmi_publisher.set_parameters([
                rclpy.parameter.Parameter('hmi.height_ankle',
                                        rclpy.parameter.Parameter.Type.DOUBLE,
                                        value)
            ])
        return jsonify({'value': value})


    def set_width_pelvis(self):
        value = request.args.get('value', type=float)
        if value is not None:
            self.width_pelvis = value
            self.hmi_publisher.set_parameters([
                rclpy.parameter.Parameter('hmi.width_pelvis',
                                        rclpy.parameter.Parameter.Type.DOUBLE,
                                        value)
            ])
        return jsonify({'value': value})

    def set_width_cdpr(self):
        value = request.args.get('value', type=float)
        if value is not None:
            self.width_cdpr = value
            self.hmi_publisher.set_parameters([
                rclpy.parameter.Parameter('hmi.width_cdpr',
                                        rclpy.parameter.Parameter.Type.DOUBLE,
                                        value)
            ])
        return jsonify({'value': value})

    def get_patient_data(self):
        return jsonify({
            'femur': self.femur,
            'tibia': self.tibia,
            'height_ankle': self.height_ankle,
            'width_pelvis': self.width_pelvis,
            'width_cdpr': self.width_cdpr
        })
    
    def get_plot_image(self):
        
        img = self.hmi_publisher.latest_image
        if img is None:
            return Response(status=204)

        img_io = io.BytesIO()
        img.convert("RGB").save(img_io, format='JPEG')  # 👈 convertir y guardar como JPEG
        img_io.seek(0)

        return Response(img_io.getvalue(), mimetype='image/jpeg')


    def get_real_step_length(self):
        return jsonify({"length": self.hmi_publisher.real_step_length})
    
    def get_real_step_height(self):
        return jsonify({"height": self.hmi_publisher.real_step_height})
    
    def get_actual_step_length(self):
        return jsonify({"length": self.hmi_publisher.actual_step_length})
    
    def get_actual_step_height(self):
        return jsonify({"height": self.hmi_publisher.actual_step_height})
    
    def get_state_display(self):
        # Tomamos el valor más reciente del global_state del nodo HmiPublisher
        current_value = self.hmi_publisher.global_state_display
        state_str = self.stateMap.get(current_value, "DESCONOCIDO")
        return jsonify({"state": state_str})
    
    def index(self):
        return render_template('index.html')

    def serve_static(self, filename):
        return self.app.send_static_file(filename)

    
    def set_articulation_positions(self, name, multiplier, left_knee, right_knee, left_pelvis, right_pelvis,
                                        left_hip, right_hip, left_ankle, right_ankle,
                                        left_heel, right_heel, left_toe, right_toe):

        # Saves the data into a dictionary
        data = {
            name + '_base_pelvis_x': left_pelvis.x * multiplier,
            name + '_base_pelvis_y': left_pelvis.y * multiplier,
            name + '_base_pelvis_z': left_pelvis.z * multiplier,

            name + '_left_pelvis_x': left_pelvis.x * multiplier,
            name + '_left_pelvis_y': left_pelvis.y * multiplier,
            name + '_left_pelvis_z': left_pelvis.z * multiplier,

            name + '_right_pelvis_x': right_pelvis.x * multiplier,
            name + '_right_pelvis_y': right_pelvis.y * multiplier,
            name + '_right_pelvis_z': right_pelvis.z * multiplier,

            name + '_left_hip_x': left_hip.x * multiplier,
            name + '_left_hip_y': left_hip.y * multiplier,
            name + '_left_hip_z': left_hip.z * multiplier,

            name + '_right_hip_x': right_hip.x * multiplier,
            name + '_right_hip_y': right_hip.y * multiplier,
            name + '_right_hip_z': right_hip.z * multiplier,

            name + '_left_knee_x': left_knee.x * multiplier,
            name + '_left_knee_y': left_knee.y * multiplier,
            name + '_left_knee_z': left_knee.z * multiplier,

            name + '_right_knee_x': right_knee.x * multiplier,
            name + '_right_knee_y': right_knee.y * multiplier,
            name + '_right_knee_z': right_knee.z * multiplier,

            name + '_left_ankle_x': left_ankle.x * multiplier,
            name + '_left_ankle_y': left_ankle.y * multiplier,
            name + '_left_ankle_z': left_ankle.z * multiplier,

            name + '_right_ankle_x': right_ankle.x * multiplier,
            name + '_right_ankle_y': right_ankle.y * multiplier,
            name + '_right_ankle_z': right_ankle.z * multiplier,

            name + '_left_heel_x': left_heel.x * multiplier,
            name + '_left_heel_y': left_heel.y * multiplier,
            name + '_left_heel_z': left_heel.z * multiplier,

            name + '_right_heel_x': right_heel.x * multiplier,
            name + '_right_heel_y': right_heel.y * multiplier,
            name + '_right_heel_z': right_heel.z * multiplier,

            name + '_left_toe_x': left_toe.x * multiplier,
            name + '_left_toe_y': left_toe.y * multiplier,
            name + '_left_toe_z': left_toe.z * multiplier,

            name + '_right_toe_x': right_toe.x * multiplier,
            name + '_right_toe_y': right_toe.y * multiplier,
            name + '_right_toe_z': right_toe.z * multiplier
        }

        return data

        

    def serve_node_modules(self, filename):
        root_dir = os.path.dirname(os.path.abspath(__file__))
        static_dir = os.path.join(root_dir, 'static')
        node_modules_dir = os.path.join(static_dir, 'node_modules')
        return send_from_directory(node_modules_dir, filename)


    def send_data(self):
        
        return jsonify(self.data)

    ## Page getters
    def get_data_speed(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=float)

        if value is not None:
            self.speed = value

        # Returns a json with the updated value
        return jsonify({'value': value})

    def get_data_step_length(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=float)

        if value is not None:
            self.step_length = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
            
    def get_data_step_height(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=float)

        if value is not None:
            self.step_height = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})

    def get_data_estado(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.estado = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})

    def get_data_modo_exo(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.modo_exo = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})    
    
    def get_data_ciclos(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.ciclos = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})

    def get_data_frame_assist_level (self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.frame_assist_level = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_pelvic_assist_level(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.pelvic_assist_level = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_cables(self):
        # Get the value sent from the webpage
        numbers2 = request.args.get('numbers')
        numbers = ast.literal_eval(numbers2)
        if numbers is not None:
            self.cables = numbers
            
        # Returns a json with the updated value
        return jsonify({'numbers': numbers})
    
    def get_data_corriente(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.corriente = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
        

    def get_data_cables_confirmed(self):
        # Get the value sent from the webpage
        value = request.args.get('value', 'False')
        value = value.lower() == 'true'
        if value is not None:
            self.cables_confirmed = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_adjust_cables(self):
        # Get the value sent from the webpage
        value = request.args.get('value', 'False')
        value = value.lower() == 'true'
        if value is not None:
            self.adjust_cables = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})

    def get_data_offset_vertical(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.offset_vertical = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_offset_horizontal(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.offset_horizontal = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_offset_alpha(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.offset_alpha = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_assistance(self):
        # Get the value sent from the webpage
        numbers2 = request.args.get('numbers')
        numbers = ast.literal_eval(numbers2)
        if numbers is not None:
            self.assist_level = numbers
            
        # Returns a json with the updated value
        return jsonify({'numbers': numbers})

    def get_data_joint_limits(self):
        # Get the value sent from the webpage
        numbers2 = request.args.get('numbers')
        numbers = ast.literal_eval(numbers2)
        if numbers is not None:
            self.joint_limits = numbers
            
        # Returns a json with the updated value
        return jsonify({'numbers': numbers})
    
    def get_data_direccion_manual(self):
        # Get the value sent from the webpage
        value = request.args.get('value', type=int)

        if value is not None:
            self.direccion_manual = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
    
    def get_data_modo_manual(self):
        # Get the value sent from the webpage
        value = request.args.get('value', 'False')
        value = value.lower() == 'true'
        if value is not None:
            self.modo_manual = value
            
        # Returns a json with the updated value
        return jsonify({'value': value})
        
    def run(self):
        #self.app.run(debug=False)
        self.app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)


if __name__ == '__main__':
    my_app = FlaskApp()
    my_app.run()
