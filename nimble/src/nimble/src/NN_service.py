#!/usr/bin/env python3

import os  # Add this import
import csv
import ament_index_python.packages
import base64
import io
from rclpy.node import Node
from nimble_interfaces.srv import TrajGeneratorService
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import rclpy
from rclpy.node import Node
import torch
import torch.nn as nn
from nimble_interfaces.msg import TherapyRequirements  # Importar el mensaje personalizado  
from nimble_interfaces.msg import Measurements  # Importar el mensaje personalizado
from std_msgs.msg import Int32
from trajectory_msgs.msg import JointTrajectoryPoint
from nimble_interfaces.msg import JointsTrajectory
from std_msgs.msg import Float32MultiArray
import scipy.io
import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.interpolate import PPoly
import matplotlib.pyplot as plt
from matplotlib.figure import Figure
import copy
from io import BytesIO
from std_msgs.msg import String

# Variable global para guardar el valor recibido
#global_state_value = 0
global_state_value = 0

# Definir el modelo de la red neuronal
class NeuralNetwork(nn.Module):
    def __init__(self):
        super(NeuralNetwork, self).__init__()
        self.model = nn.Sequential(
            nn.Linear(5, 32),  # Capa oculta de 32 neuronas
            nn.ReLU(),
            nn.Linear(32, 64), 
            nn.ReLU(),
            nn.Linear(64, 128),  
            nn.ReLU(),
            nn.Linear(128, 256),
            nn.ReLU(),
            nn.Linear(256, 30),
    )
    def forward(self, x):
        return self.model(x)
    
class TrajectoryGeneratorService(Node):
    def __init__(self):
        super().__init__('traj_generator_service')
        self.pub_img = self.create_publisher(String, 'traj_plot', 10)
        # Crear suscripción a global state
        self.subscriber_global_state = self.create_subscription(
            Int32,
            'global_state',
            self.callback_global_state,
            10
        )
        self.srv = self.create_service(
            TrajGeneratorService,
            'traj_generator_service',
            self.generate_trajectory_callback
        )

         # Cargar el modelo entrenado NN.pth
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = NeuralNetwork().to(self.device)
        model_path = os.path.expanduser("~/nimble_ws/nimble/src/nimble/src/NN.pth")
        self.model.load_state_dict(torch.load(model_path, map_location=self.device))
        self.model.eval()

        # Inicialización de los inputs de la red
        self.last_step_length = 0.0  
        self.last_step_height = 0.0  
        self.femur=0.0
        self.tibia=0.0
        self.pelvis=0.0

        # Get the package share directory
        package_path = get_package_share_directory("nimble")
        file_path = os.path.join(package_path, "analisis_rangos.mat") 
        # Get the package share directory
        package_path = get_package_share_directory("nimble")
        file_path = os.path.join(package_path, "analisis_rangos.mat")

        # Load the .mat file
        self.data = scipy.io.loadmat(file_path)
        self.get_logger().info("Joint (NN) Trajectory Generator Service: Ready.")

    def ppval(pp, xx):
        if isinstance(xx, dict):  # we assume that ppval(xx, pp) was used
            temp = xx
            xx = pp
            pp = temp

        if not isinstance(xx, (np.ndarray, float, int)):
            raise TypeError("Input xx must be a float or ndarray.")
        if not np.isreal(xx).all():
            raise ValueError("Input xx must be real.")

        # Obtain the row vector xs equivalent to xx
        sizexx = np.shape(xx)
        lx = np.size(xx)
        xs = np.reshape(xx, (1, lx))
        if len(sizexx) == 2 and sizexx[0] == 1:
            sizexx = sizexx[1:]

        # Take apart pp
        b, c, k = pp.x, pp.c, pp.degree

        # For each evaluation site, compute its breakpoint interval
        if lx:
            index = np.searchsorted(b, xs) - 1
        else:
            index = np.ones(lx, dtype=int)

        # Adjust for troubles, like evaluation sites that are NaN or +-inf
        infxs = np.isinf(xs)
        if np.any(infxs):
            index[infxs] = len(b) - 2
        nogoodxs = np.isnan(xs)
        if np.any(nogoodxs):
            xs[nogoodxs] = np.nan
            index[nogoodxs] = 0

        # Now go to local coordinates ...
        xs = xs - b[index]

        d = np.prod(pp.c.shape[:-1])
        if d > 1:  # replicate xs and index in case pp is vector-valued
            xs = np.tile(xs, (d, 1))
            index = np.tile(index, (d, 1))
            index = index.flatten()

        # Apply nested multiplication:
        v = c[index, 0]
        for i in range(1, k + 1):
            v = xs.flatten() * v + c[index, i]

        v = np.reshape(v, [d] + list(sizexx))

        if hasattr(pp, 'orient') and pp.orient == 'first':
            if not (d == 1 or np.isscalar(d)):
                if np.ndim(xx) == 1 and not np.isscalar(xx):
                    perm_vec = [np.ndim(v)] + list(range(np.ndim(v) - 1))
                else:
                    ndimsxx = np.ndim(xx)
                    perm_vec = list(range(np.ndim(v) - ndimsxx, np.ndim(v))) + list(range(np.ndim(v) - ndimsxx))
                v = np.transpose(v, perm_vec)

        return v

    def pwqh(self,t, x, v, a):
        nDim, nTime = x.shape
        iL = np.arange(nTime - 1)
        iU = np.arange(1, nTime)
        xL = x[:, iL]
        xU = x[:, iU]
        dxL = v[:, iL]
        dxU = v[:, iU]
        ddxL = a[:, iL]
        ddxU = a[:, iU]
        h = np.ones((nDim, 1)) * np.diff(t)

        # Computed symbolically using Python SymPy toolbox:
        C0 = xL
        C1 = dxL
        C2 = ddxL / 2
        C3 = -(3 * ddxL * h**2 - ddxU * h**2 + 12 * dxL * h + 8 * dxU * h + 20 * xL - 20 * xU) / (2 * h**3)
        C4 = (3 * ddxL * h**2 / 2 - ddxU * h**2 + 8 * dxL * h + 7 * dxU * h + 15 * xL - 15 * xU) / h**4
        C5 = -(ddxL * h**2 - ddxU * h**2 + 6 * dxL * h + 6 * dxU * h + 12 * xL - 12 * xU) / (2 * h**5)

        # Reshape into Python's PPoly format:
        nSeg = nTime - 1
        C = np.zeros((nSeg * nDim, 6))
        for iSeg in range(nSeg):
            for iDim in range(nDim):
                k = nDim * iSeg + iDim
                C[k, :] = [C5[iDim, iSeg], C4[iDim, iSeg], C3[iDim, iSeg], C2[iDim, iSeg], C1[iDim, iSeg], C0[iDim, iSeg]]

        # Pack up in standard PPoly form
        ppx = PPoly(C.T, t)
        outputs=5
        # Compute derivatives if desired.
        ppv = ppx.derivative() if outputs > 1 else None
        ppa = ppv.derivative() if outputs > 2 else None
        ppj = ppa.derivative() if outputs > 3 else None
        pps = ppj.derivative() if outputs > 4 else None

        return ppx, ppv, ppa#, ppj, pps

    def quinticSpline_fromKeyPoints(self,keyPoints, numPoints):
        
        #calcular y mostrar en terminal de ros2 el numero de campos de keyPoints
        nameFields = list(keyPoints.keys())
        numKeyPoints = len(nameFields)
        
        phaseKeyPoints = np.zeros(numKeyPoints)
        angKeyPoints = np.zeros(numKeyPoints)
        velKeyPoints = np.zeros(numKeyPoints)
        accKeyPoints = np.zeros(numKeyPoints)

        for i in range(numKeyPoints):
            phaseKeyPoints[i] = keyPoints[nameFields[i]]['phase']
            angKeyPoints[i] = keyPoints[nameFields[i]]['ang']
            velKeyPoints[i] = keyPoints[nameFields[i]]['vel']
            accKeyPoints[i] = keyPoints[nameFields[i]]['acc']

        phaseKeyPoints = np.concatenate([phaseKeyPoints[4:-1] - 100, phaseKeyPoints[1:-1], phaseKeyPoints[1:5] + 100])
        angKeyPoints = np.concatenate([angKeyPoints[4:-1], angKeyPoints[1:-1], angKeyPoints[1:5]])
        velKeyPoints = np.concatenate([velKeyPoints[4:-1], velKeyPoints[1:-1], velKeyPoints[1:5]])
        accKeyPoints = np.concatenate([accKeyPoints[4:-1], accKeyPoints[1:-1], accKeyPoints[1:5]])
                
        #angSpline, velSpline, accSpline = self.pwqh(phaseKeyPoints, angKeyPoints, velKeyPoints, accKeyPoints)
        angSpline, velSpline, accSpline = self.pwqh(
        phaseKeyPoints,
        np.reshape(angKeyPoints, (1, -1)),
        np.reshape(velKeyPoints, (1, -1)),
        np.reshape(accKeyPoints, (1, -1))
        )
        phase = np.linspace(0, 100, numPoints)
        phase = phase[:-1]

        ang = angSpline(phase)
        vel = velSpline(phase)
        acc = accSpline(phase)

        return phase, ang, vel, acc

    def mat_to_dict(self, mat_obj):
        """
        Recursively convert MATLAB structure to nested dictionaries, handling deeply nested structures.
        """
        if isinstance(mat_obj, scipy.io.matlab.mat_struct):
            # Convert MATLAB struct to a dictionary
            return {field: self.mat_to_dict(getattr(mat_obj, field)) for field in mat_obj._fieldnames}
        elif isinstance(mat_obj, np.ndarray):
            # Handle numpy arrays
            if mat_obj.size == 1:
                # Extract scalar value from 1x1 array
                return self.mat_to_dict(mat_obj.item())
            else:
                # Recursively process each element in the array
                return [self.mat_to_dict(item) for item in mat_obj]
        elif isinstance(mat_obj, (str, bytes)):
            # Handle strings
            return mat_obj
        elif np.isscalar(mat_obj):
            # Handle scalar values (e.g., floats, ints)
            return mat_obj
        else:
            # Return the value as is for unsupported types
            return mat_obj
    
    def update_acc(self,original_acc, new_keypoint_1, new_keypoint_2, original_keypoint_1, original_keypoint_2):
        factor_dphase = (new_keypoint_2['phase'] - new_keypoint_1['phase']) / (original_keypoint_2['phase'] - original_keypoint_1['phase'])

        denominator = original_keypoint_2['vel'] - original_keypoint_1['vel']
        if denominator == 0 or np.isnan(denominator):
            #self.get_logger().warn("Division by zero or invalid value encountered in factor_dvel calculation.")
            factor_dvel = 1  
        else:
            factor_dvel = (new_keypoint_2['vel'] - new_keypoint_1['vel']) / denominator

        acc = factor_dvel * original_acc / factor_dphase
        return acc

    def update_vel(self,original_vel, new_keypoint_1, new_keypoint_2, original_keypoint_1, original_keypoint_2):
        factor_dphase = (new_keypoint_2['phase'] - new_keypoint_1['phase']) / (original_keypoint_2['phase'] - original_keypoint_1['phase'])
        factor_dang = (new_keypoint_2['ang'] - new_keypoint_1['ang']) / (original_keypoint_2['ang'] - original_keypoint_1['ang'])

        vel = factor_dang * original_vel / factor_dphase
        return vel

    def modify_HipKeyPoints(self,hip_keypoints, targets_hip):
        # Copy the original result to maintain if there are no changes
        #new_hip_keypoints = hip_keypoints.copy()
        new_hip_keypoints = copy.deepcopy(hip_keypoints)
        # Update angular values and phases for Min and Max
        new_hip_keypoints['Min']['ang'] = targets_hip['Min']['ang']
        new_hip_keypoints['Min']['phase'] = targets_hip['Min']['phase']

        new_hip_keypoints['MaxSwing']['ang'] = targets_hip['Max']['ang']
        new_hip_keypoints['MaxSwing']['phase'] = targets_hip['Max']['phase']

        new_hip_keypoints['PrevMaxSwing']['ang'] = targets_hip['Max']['ang']
        new_hip_keypoints['PrevMaxSwing']['phase'] = targets_hip['Max']['phase']-100

        # Update HeelStrike and NextHeelStrike
        new_hip_keypoints['HeelStrike']['ang'] = targets_hip['HeelStrike']['ang']
        new_hip_keypoints['HeelStrike']['phase'] = targets_hip['HeelStrike']['phase']

        new_hip_keypoints['NextHeelStrike']['ang'] = targets_hip['HeelStrike']['ang']
        new_hip_keypoints['NextHeelStrike']['phase'] = 100

        # Calculate angles and phase for MidStance and MaxVelSwing
        factor_intervalo = hip_keypoints['MidStance']['phase'] / (hip_keypoints['Min']['phase'] - hip_keypoints['HeelStrike']['phase'])
        new_hip_keypoints['MidStance']['phase'] = factor_intervalo * targets_hip['Min']['phase']

        factor_amplitud = (hip_keypoints['MidStance']['ang'] - hip_keypoints['Min']['ang']) / (hip_keypoints['HeelStrike']['ang']- hip_keypoints['Min']['ang'])
        new_hip_keypoints['MidStance']['ang'] = factor_amplitud * (targets_hip['HeelStrike']['ang'] - targets_hip['Min']['ang']) + targets_hip['Min']['ang']


        factor_intervalo = (hip_keypoints['MaxVelSwing']['phase'] - hip_keypoints['Min']['phase']) / (hip_keypoints['MaxSwing']['phase'] - hip_keypoints['Min']['phase'])
        new_hip_keypoints['MaxVelSwing']['phase'] = factor_intervalo * (targets_hip['Max']['phase'] - targets_hip['Min']['phase']) + targets_hip['Min']['phase']

        factor_amplitud = (hip_keypoints['MaxVelSwing']['ang'] - hip_keypoints['Min']['ang']) / (hip_keypoints['MaxSwing']['ang'] - hip_keypoints['Min']['ang'])
        new_hip_keypoints['MaxVelSwing']['ang'] = factor_amplitud * (targets_hip['Max']['ang'] - targets_hip['Min']['ang']) + targets_hip['Min']['ang']

        # Update velocities
        new_hip_keypoints['HeelStrike']['vel'] = self.update_vel(hip_keypoints['HeelStrike']['vel'], new_hip_keypoints['HeelStrike'], new_hip_keypoints['MidStance'], hip_keypoints['HeelStrike'], hip_keypoints['MidStance'])
        new_hip_keypoints['MidStance']['vel'] = self.update_vel(hip_keypoints['MidStance']['vel'], new_hip_keypoints['MidStance'], new_hip_keypoints['Min'], hip_keypoints['MidStance'], hip_keypoints['Min'])
        new_hip_keypoints['Min']['vel'] = self.update_vel(hip_keypoints['Min']['vel'], new_hip_keypoints['Min'], new_hip_keypoints['MaxVelSwing'], hip_keypoints['Min'], hip_keypoints['MaxVelSwing'])
        new_hip_keypoints['MaxVelSwing']['vel'] = self.update_vel(hip_keypoints['MaxVelSwing']['vel'], new_hip_keypoints['MaxVelSwing'], new_hip_keypoints['MaxSwing'], hip_keypoints['MaxVelSwing'], hip_keypoints['MaxSwing'])
        new_hip_keypoints['MaxSwing']['vel'] = self.update_vel(hip_keypoints['MaxSwing']['vel'], new_hip_keypoints['MaxSwing'], new_hip_keypoints['NextHeelStrike'], hip_keypoints['MaxSwing'], hip_keypoints['NextHeelStrike'])

        new_hip_keypoints['NextHeelStrike']['vel'] = new_hip_keypoints['HeelStrike']['vel']
        new_hip_keypoints['PrevMaxSwing']['vel'] = new_hip_keypoints['MaxSwing']['vel']

        # Update accelerations
        new_hip_keypoints['HeelStrike']['acc'] = self.update_acc(hip_keypoints['HeelStrike']['acc'], new_hip_keypoints['HeelStrike'], new_hip_keypoints['MidStance'], hip_keypoints['HeelStrike'], new_hip_keypoints['MidStance'])
        new_hip_keypoints['MidStance']['acc'] = self.update_acc(hip_keypoints['MidStance']['acc'], new_hip_keypoints['HeelStrike'], new_hip_keypoints['MidStance'], hip_keypoints['HeelStrike'], hip_keypoints['MidStance'])
        new_hip_keypoints['Min']['acc'] = self.update_acc(hip_keypoints['Min']['acc'], new_hip_keypoints['MidStance'], new_hip_keypoints['Min'], hip_keypoints['MidStance'], hip_keypoints['Min'])
        new_hip_keypoints['MaxVelSwing']['acc'] = self.update_acc(hip_keypoints['MaxVelSwing']['acc'], new_hip_keypoints['Min'], new_hip_keypoints['MaxVelSwing'], hip_keypoints['Min'], hip_keypoints['MaxVelSwing'])
        new_hip_keypoints['MaxSwing']['acc'] = self.update_acc(hip_keypoints['MaxSwing']['acc'], new_hip_keypoints['MaxSwing'], new_hip_keypoints['NextHeelStrike'], hip_keypoints['MaxSwing'], hip_keypoints['NextHeelStrike'])
        new_hip_keypoints['NextHeelStrike']['acc'] = new_hip_keypoints['HeelStrike']['acc']
        new_hip_keypoints['PrevMaxSwing']['acc'] = new_hip_keypoints['MaxSwing']['acc']

        return new_hip_keypoints

    def modify_KneeKeyPoints(self,knee_keypoints, targets_knee):
        # Copy the original result to maintain if there are no changes
        #new_knee_keypoints = knee_keypoints.copy()
        new_knee_keypoints = copy.deepcopy(knee_keypoints)
        # Update angular values and phases for Min and Max
        new_knee_keypoints['HeelStrike']['ang'] = targets_knee['HeelStrike']['ang']
        new_knee_keypoints['HeelStrike']['phase'] = targets_knee['HeelStrike']['phase']

        new_knee_keypoints['MaxStance']['ang'] = targets_knee['MaxStance']['ang']
        new_knee_keypoints['MaxStance']['phase'] = targets_knee['MaxStance']['phase']
        new_knee_keypoints['Min']['ang'] = targets_knee['Min']['ang']
        new_knee_keypoints['Min']['phase'] = targets_knee['Min']['phase']

        new_knee_keypoints['MaxSwing']['ang'] = targets_knee['MaxSwing']['ang']
        new_knee_keypoints['MaxSwing']['phase'] = targets_knee['MaxSwing']['phase']

        new_knee_keypoints['NextHeelStrike']['ang'] = targets_knee['HeelStrike']['ang']
        new_knee_keypoints['NextHeelStrike']['phase'] = 100

        # Calculate angles and phase for MidStance and MidSwing
        factor_intervalo = (knee_keypoints['MidSwing']['phase'] - knee_keypoints['Min']['phase']) / (knee_keypoints['MaxSwing']['phase'] - knee_keypoints['Min']['phase'])
        new_knee_keypoints['MidSwing']['phase'] = factor_intervalo * (targets_knee['MaxSwing']['phase'] - targets_knee['Min']['phase']) + targets_knee['Min']['phase']

        factor_amplitud = (knee_keypoints['MidSwing']['ang'] - knee_keypoints['Min']['ang']) / (knee_keypoints['MaxSwing']['ang'] - knee_keypoints['Min']['ang'])
        new_knee_keypoints['MidSwing']['ang'] = factor_amplitud * (targets_knee['MaxSwing']['ang'] - targets_knee['Min']['ang']) + targets_knee['Min']['ang']

        factor_intervalo = (knee_keypoints['MinVelSwing']['phase'] - knee_keypoints['MaxSwing']['phase']) / (knee_keypoints['NextHeelStrike']['phase'] - knee_keypoints['MaxSwing']['phase'])
        new_knee_keypoints['MinVelSwing']['phase'] = factor_intervalo * (new_knee_keypoints['NextHeelStrike']['phase'] - targets_knee['MaxSwing']['phase']) + targets_knee['MaxSwing']['phase']

        factor_amplitud = (knee_keypoints['MinVelSwing']['ang'] - knee_keypoints['HeelStrike']['ang']) / (knee_keypoints['MaxSwing']['ang'] - knee_keypoints['NextHeelStrike']['ang'])
        new_knee_keypoints['MinVelSwing']['ang'] = factor_amplitud * (targets_knee['MaxSwing']['ang'] - targets_knee['HeelStrike']['ang']) + targets_knee['HeelStrike']['ang']

        # Update velocities
        new_knee_keypoints['HeelStrike']['vel'] = self.update_vel(knee_keypoints['HeelStrike']['vel'], new_knee_keypoints['HeelStrike'], new_knee_keypoints['MaxStance'], knee_keypoints['HeelStrike'], knee_keypoints['MaxStance'])
        new_knee_keypoints['MaxStance']['vel'] = self.update_vel(knee_keypoints['MaxStance']['vel'], new_knee_keypoints['MaxStance'], new_knee_keypoints['Min'], knee_keypoints['MaxStance'], knee_keypoints['Min'])
        new_knee_keypoints['Min']['vel'] = self.update_vel(knee_keypoints['Min']['vel'], new_knee_keypoints['Min'], new_knee_keypoints['MidSwing'], knee_keypoints['Min'], knee_keypoints['MidSwing'])
        new_knee_keypoints['MidSwing']['vel'] = self.update_vel(knee_keypoints['MidSwing']['vel'], new_knee_keypoints['MidSwing'], new_knee_keypoints['MaxSwing'], knee_keypoints['MidSwing'], knee_keypoints['MaxSwing'])
        new_knee_keypoints['MaxSwing']['vel'] = self.update_vel(knee_keypoints['MaxSwing']['vel'], new_knee_keypoints['MaxSwing'], new_knee_keypoints['MinVelSwing'], knee_keypoints['MaxSwing'], knee_keypoints['MinVelSwing'])
        new_knee_keypoints['MinVelSwing']['vel'] = self.update_vel(knee_keypoints['MinVelSwing']['vel'], new_knee_keypoints['MinVelSwing'], new_knee_keypoints['NextHeelStrike'], knee_keypoints['MinVelSwing'], knee_keypoints['NextHeelStrike'])

        new_knee_keypoints['NextHeelStrike']['vel'] = new_knee_keypoints['HeelStrike']['vel']

        # Update accelerations
        accMaxSwing_1 = self.update_acc(knee_keypoints['MaxSwing']['acc'], new_knee_keypoints['MidSwing'], new_knee_keypoints['MaxSwing'], knee_keypoints['MidSwing'], knee_keypoints['MaxSwing'])
        accMaxSwing_2 = self.update_acc(knee_keypoints['MaxSwing']['acc'], new_knee_keypoints['MaxSwing'], new_knee_keypoints['MinVelSwing'], knee_keypoints['MaxSwing'], knee_keypoints['MinVelSwing'])
        new_knee_keypoints['MaxSwing']['acc'] = max([accMaxSwing_1, accMaxSwing_2])

        new_knee_keypoints['MinVelSwing']['acc'] = self.update_acc(knee_keypoints['MinVelSwing']['acc'], new_knee_keypoints['MinVelSwing'], new_knee_keypoints['NextHeelStrike'], knee_keypoints['MinVelSwing'], knee_keypoints['NextHeelStrike'])

        new_knee_keypoints['NextHeelStrike']['acc'] = new_knee_keypoints['HeelStrike']['acc']

        return new_knee_keypoints

    def modify_AnkleKeyPoints(self,ankleKeyPoints, targets_Ankle):
        #new_ankleKeyPoints = ankleKeyPoints.copy()  # Copy the original result to maintain if there are no changes
        new_ankleKeyPoints = copy.deepcopy(ankleKeyPoints)
        # Update angular values and phases for maximum and minimum points
        new_ankleKeyPoints['MinStance']['ang'] = targets_Ankle['MinStance']['ang']
        new_ankleKeyPoints['MinStance']['phase'] = targets_Ankle['MinStance']['phase']

        new_ankleKeyPoints['MaxStance']['ang'] = targets_Ankle['MaxStance']['ang']
        new_ankleKeyPoints['MaxStance']['phase'] = targets_Ankle['MaxStance']['phase']

        new_ankleKeyPoints['MinSwing']['ang'] = targets_Ankle['MinSwing']['ang']
        new_ankleKeyPoints['MinSwing']['phase'] = targets_Ankle['MinSwing']['phase']

        new_ankleKeyPoints['MaxSwing']['ang'] = targets_Ankle['MaxSwing']['ang']
        new_ankleKeyPoints['MaxSwing']['phase'] = targets_Ankle['MaxSwing']['phase']

        new_ankleKeyPoints['PrevMaxSwing']['ang'] = targets_Ankle['MaxSwing']['ang']
        new_ankleKeyPoints['PrevMaxSwing']['phase'] = targets_Ankle['MaxSwing']['phase'] - 100

        # Update angular values and phases for HeelStrike
        new_ankleKeyPoints['HeelStrike']['ang'] = targets_Ankle['HeelStrike']['ang']
        new_ankleKeyPoints['HeelStrike']['phase'] = targets_Ankle['HeelStrike']['phase']

        new_ankleKeyPoints['NextHeelStrike']['ang'] = targets_Ankle['HeelStrike']['ang']
        new_ankleKeyPoints['NextHeelStrike']['phase'] = 100

        # Calculate angles and phase for MidStance
        factorIntervalo = (ankleKeyPoints['MidStance']['phase'] - ankleKeyPoints['MinStance']['phase']) / (ankleKeyPoints['MaxStance']['phase'] - ankleKeyPoints['MinStance']['phase'])
        new_ankleKeyPoints['MidStance']['phase'] = factorIntervalo * (targets_Ankle['MaxStance']['phase'] - targets_Ankle['MinStance']['phase']) + targets_Ankle['MinStance']['phase']

        factorAmplitud = (ankleKeyPoints['MidStance']['ang'] - ankleKeyPoints['MinStance']['ang']) / (ankleKeyPoints['MaxStance']['ang'] - ankleKeyPoints['MinStance']['ang'])
        new_ankleKeyPoints['MidStance']['ang'] = factorAmplitud * (targets_Ankle['MaxStance']['ang'] - targets_Ankle['MinStance']['ang']) + targets_Ankle['MinStance']['ang']

        # Update velocities
        new_ankleKeyPoints['HeelStrike']['vel'] = self.update_vel(ankleKeyPoints['HeelStrike']['vel'], new_ankleKeyPoints['HeelStrike'], new_ankleKeyPoints['MinStance'], ankleKeyPoints['HeelStrike'], ankleKeyPoints['MinStance'])
        new_ankleKeyPoints['MinStance']['vel'] = self.update_vel(ankleKeyPoints['MinStance']['vel'], new_ankleKeyPoints['MinStance'], new_ankleKeyPoints['MidStance'], ankleKeyPoints['MinStance'], ankleKeyPoints['MidStance'])
        new_ankleKeyPoints['MidStance']['vel'] = self.update_vel(ankleKeyPoints['MidStance']['vel'], new_ankleKeyPoints['MidStance'], new_ankleKeyPoints['MaxStance'], ankleKeyPoints['MidStance'], ankleKeyPoints['MaxStance'])
        new_ankleKeyPoints['MaxStance']['vel'] = self.update_vel(ankleKeyPoints['MaxStance']['vel'], new_ankleKeyPoints['MaxStance'], new_ankleKeyPoints['MinSwing'], ankleKeyPoints['MaxStance'], ankleKeyPoints['MinSwing'])
        new_ankleKeyPoints['MinSwing']['vel'] = self.update_vel(ankleKeyPoints['MinSwing']['vel'], new_ankleKeyPoints['MinSwing'], new_ankleKeyPoints['MaxSwing'], ankleKeyPoints['MinSwing'], ankleKeyPoints['MaxSwing'])
        new_ankleKeyPoints['MaxSwing']['vel'] = self.update_vel(ankleKeyPoints['MaxSwing']['vel'], new_ankleKeyPoints['MaxSwing'], new_ankleKeyPoints['NextHeelStrike'], ankleKeyPoints['MaxSwing'], ankleKeyPoints['NextHeelStrike'])

        new_ankleKeyPoints['NextHeelStrike']['vel'] = new_ankleKeyPoints['HeelStrike']['vel']
        new_ankleKeyPoints['PrevMaxSwing']['vel'] = new_ankleKeyPoints['MaxSwing']['vel']

        # Update accelerations
        acc_heelStrike2 = self.update_acc(ankleKeyPoints['HeelStrike']['acc'], new_ankleKeyPoints['HeelStrike'], new_ankleKeyPoints['MinStance'], ankleKeyPoints['HeelStrike'], ankleKeyPoints['MinStance'])
        new_ankleKeyPoints['HeelStrike']['acc'] = acc_heelStrike2

        acc_MinStance1 = self.update_acc(ankleKeyPoints['MinStance']['acc'], new_ankleKeyPoints['HeelStrike'], new_ankleKeyPoints['MinStance'], ankleKeyPoints['HeelStrike'], ankleKeyPoints['MinStance'])
        acc_MinStance2 = self.update_acc(ankleKeyPoints['MinStance']['acc'], new_ankleKeyPoints['MinStance'], new_ankleKeyPoints['MidStance'], ankleKeyPoints['MinStance'], ankleKeyPoints['MidStance'])
        if abs(acc_MinStance1) < abs(acc_MinStance2):
            new_ankleKeyPoints['MinStance']['acc'] = acc_MinStance1
        else:
            new_ankleKeyPoints['MinStance']['acc'] = acc_MinStance2

        new_ankleKeyPoints['MidStance']['acc'] = self.update_acc(ankleKeyPoints['MidStance']['acc'], new_ankleKeyPoints['MidStance'], new_ankleKeyPoints['MaxStance'], ankleKeyPoints['MidStance'], ankleKeyPoints['MaxStance'])

        acc_MaxStance1 = self.update_acc(ankleKeyPoints['MaxStance']['acc'], new_ankleKeyPoints['MaxStance'], new_ankleKeyPoints['MinSwing'], ankleKeyPoints['MaxStance'], ankleKeyPoints['MinSwing'])
        acc_MaxStance2 = self.update_acc(ankleKeyPoints['MaxStance']['acc'], new_ankleKeyPoints['MidStance'], new_ankleKeyPoints['MaxStance'], ankleKeyPoints['MidStance'], ankleKeyPoints['MaxStance'])
        if abs(acc_MaxStance1) < abs(acc_MaxStance2):
            new_ankleKeyPoints['MaxStance']['acc'] = acc_MaxStance1
        else:
            new_ankleKeyPoints['MaxStance']['acc'] = acc_MaxStance2

        new_ankleKeyPoints['MinSwing']['acc'] = self.update_acc(ankleKeyPoints['MinSwing']['acc'], new_ankleKeyPoints['MinSwing'], new_ankleKeyPoints['MaxSwing'], ankleKeyPoints['MinSwing'], ankleKeyPoints['MaxSwing'])
        new_ankleKeyPoints['MaxSwing']['acc'] = self.update_acc(ankleKeyPoints['MaxSwing']['acc'], new_ankleKeyPoints['MaxSwing'], new_ankleKeyPoints['NextHeelStrike'], ankleKeyPoints['MaxSwing'], ankleKeyPoints['NextHeelStrike'])

        new_ankleKeyPoints['NextHeelStrike']['acc'] = new_ankleKeyPoints['HeelStrike']['acc']
        new_ankleKeyPoints['PrevMaxSwing']['acc'] = new_ankleKeyPoints['MaxSwing']['acc']

        return new_ankleKeyPoints

    def modify_PelvisKeyPoints(self,pelvisKeyPoints, targets_Pelvis):
        # Create an empty dictionary for new_pelvisKeyPoints
        #new_pelvisKeyPoints = pelvisKeyPoints.copy()
        new_pelvisKeyPoints = copy.deepcopy(pelvisKeyPoints)            
        # Update angular values and phases for Min and Max
        new_pelvisKeyPoints['MaxStance']['ang'] = targets_Pelvis['Max']['ang']
        new_pelvisKeyPoints['MaxStance']['phase'] = targets_Pelvis['Max']['phase']

        new_pelvisKeyPoints['MinSwing']['ang'] = targets_Pelvis['Min']['ang']
        new_pelvisKeyPoints['MinSwing']['phase'] = targets_Pelvis['Min']['phase']

        # Update angular values and phases for HeelStrike
        new_pelvisKeyPoints['HeelStrike']['ang'] = targets_Pelvis['HeelStrike']['ang']
        new_pelvisKeyPoints['HeelStrike']['phase'] = targets_Pelvis['HeelStrike']['phase']

        new_pelvisKeyPoints['NextHeelStrike']['ang'] = targets_Pelvis['HeelStrike']['ang']
        new_pelvisKeyPoints['NextHeelStrike']['phase'] = 100

        # Calculate angles and phase for Mid
        new_pelvisKeyPoints['Mid']['ang'] = 0
        new_pelvisKeyPoints['Mid']['phase'] = (targets_Pelvis['Min']['phase'] + targets_Pelvis['Max']['phase']) / 2

        # Update velocities
        new_pelvisKeyPoints['HeelStrike']['vel'] = self.update_vel(pelvisKeyPoints['HeelStrike']['vel'], new_pelvisKeyPoints['HeelStrike'], new_pelvisKeyPoints['MaxStance'], pelvisKeyPoints['HeelStrike'], pelvisKeyPoints['MaxStance'])
        new_pelvisKeyPoints['MaxStance']['vel'] = self.update_vel(pelvisKeyPoints['MaxStance']['vel'], new_pelvisKeyPoints['MaxStance'], new_pelvisKeyPoints['Mid'], pelvisKeyPoints['MaxStance'], pelvisKeyPoints['MinSwing'])
        new_pelvisKeyPoints['Mid']['vel'] = self.update_vel(pelvisKeyPoints['Mid']['vel'], new_pelvisKeyPoints['Mid'], new_pelvisKeyPoints['MinSwing'], pelvisKeyPoints['Mid'], pelvisKeyPoints['MinSwing'])
        new_pelvisKeyPoints['MinSwing']['vel'] = self.update_vel(pelvisKeyPoints['MinSwing']['vel'], new_pelvisKeyPoints['MinSwing'], new_pelvisKeyPoints['NextHeelStrike'], pelvisKeyPoints['MinSwing'], pelvisKeyPoints['NextHeelStrike'])

        new_pelvisKeyPoints['NextHeelStrike']['vel'] = new_pelvisKeyPoints['HeelStrike']['vel']
        new_pelvisKeyPoints['PrevMinSwing']['vel'] = new_pelvisKeyPoints['MinSwing']['vel']

        # Update accelerations
        new_pelvisKeyPoints['HeelStrike']['acc'] = self.update_acc(pelvisKeyPoints['HeelStrike']['acc'], new_pelvisKeyPoints['HeelStrike'], new_pelvisKeyPoints['MaxStance'], pelvisKeyPoints['HeelStrike'], pelvisKeyPoints['MaxStance'])
        new_pelvisKeyPoints['MaxStance']['acc'] = self.update_acc(pelvisKeyPoints['MaxStance']['acc'], new_pelvisKeyPoints['MaxStance'], new_pelvisKeyPoints['Mid'], pelvisKeyPoints['MaxStance'], pelvisKeyPoints['MinSwing'])
        new_pelvisKeyPoints['Mid']['acc'] = self.update_acc(pelvisKeyPoints['Mid']['acc'], new_pelvisKeyPoints['Mid'], new_pelvisKeyPoints['MinSwing'], pelvisKeyPoints['Mid'], pelvisKeyPoints['MinSwing'])
        new_pelvisKeyPoints['MinSwing']['acc'] = self.update_acc(pelvisKeyPoints['MinSwing']['acc'], new_pelvisKeyPoints['MinSwing'], new_pelvisKeyPoints['NextHeelStrike'], pelvisKeyPoints['MinSwing'], pelvisKeyPoints['NextHeelStrike'])

        new_pelvisKeyPoints['NextHeelStrike']['acc'] = new_pelvisKeyPoints['HeelStrike']['acc']
        new_pelvisKeyPoints['PrevMinSwing']['acc'] = new_pelvisKeyPoints['MinSwing']['acc']

        return new_pelvisKeyPoints


    def collect_kp_hip(self,keypoints):
        kp_Hip = {
                    'HeelStrike': {
                        'phase': keypoints['HeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['HeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['HeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['HeelStrike'][0][0]['acc'][0][0]
                    },
                    'MidStance': {
                        'phase': keypoints['MidStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MidStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MidStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MidStance'][0][0]['acc'][0][0]
                    },
                    'Min':{
                        'phase': keypoints['Min'][0][0]['phase'][0][0],
                        'ang': keypoints['Min'][0][0]['ang'][0][0],
                        'vel': keypoints['Min'][0][0]['vel'][0][0],
                        'acc': keypoints['Min'][0][0]['acc'][0][0]
                    },
                    'MaxVelSwing': {
                        'phase': keypoints['MaxVelSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxVelSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxVelSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxVelSwing'][0][0]['acc'][0][0]
                    },
                    'MaxSwing':{
                        'phase': keypoints['MaxSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxSwing'][0][0]['acc'][0][0]
                    },
                    'NextHeelStrike': {
                        'phase': keypoints['NextHeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['NextHeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['NextHeelStrike'][0][0]['vel'][0][0],      
                        'acc': keypoints['NextHeelStrike'][0][0]['acc'][0][0]
                    },
                    'PrevMaxSwing': {
                        'phase': keypoints['PrevMaxSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['PrevMaxSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['PrevMaxSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['PrevMaxSwing'][0][0]['acc'][0][0]
                    }
                }
        return kp_Hip
    
    def collect_kp_knee(self,keypoints):
        kp_Knee = {
                    'HeelStrike': {
                        'phase': keypoints['HeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['HeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['HeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['HeelStrike'][0][0]['acc'][0][0]
                    },
                    'MaxStance': {
                        'phase': keypoints['MaxStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxStance'][0][0]['acc'][0][0]
                    },
                    'Min':{
                        'phase': keypoints['Min'][0][0]['phase'][0][0],
                        'ang': keypoints['Min'][0][0]['ang'][0][0],
                        'vel': keypoints['Min'][0][0]['vel'][0][0],
                        'acc': keypoints['Min'][0][0]['acc'][0][0]
                    },
                    'MidSwing': {
                        'phase': keypoints['MidSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MidSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MidSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MidSwing'][0][0]['acc'][0][0]
                    },
                    'MaxSwing':{
                        'phase': keypoints['MaxSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxSwing'][0][0]['acc'][0][0]
                    },
                    'MinVelSwing': {
                        'phase': keypoints['MinVelSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MinVelSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MinVelSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MinVelSwing'][0][0]['acc'][0][0]
                    },
                    'NextHeelStrike': {
                        'phase': keypoints['NextHeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['NextHeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['NextHeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['NextHeelStrike'][0][0]['acc'][0][0]
                    }
                }
        return kp_Knee
    
    def collect_kp_ankle(self,keypoints):
        kp_Ankle = {
                    'HeelStrike': {
                        'phase': keypoints['HeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['HeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['HeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['HeelStrike'][0][0]['acc'][0][0]
                    },
                    'MinStance':{
                        'phase': keypoints['MinStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MinStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MinStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MinStance'][0][0]['acc'][0][0]
                    },
                    'MidStance':{
                        'phase': keypoints['MidStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MidStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MidStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MidStance'][0][0]['acc'][0][0]
                    },
                    'MaxStance': {
                        'phase': keypoints['MaxStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxStance'][0][0]['acc'][0][0]
                    },
                    'MinSwing': {
                        'phase': keypoints['MinSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MinSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MinSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MinSwing'][0][0]['acc'][0][0]
                    },
                     'MaxSwing': {
                        'phase': keypoints['MaxSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxSwing'][0][0]['acc'][0][0]
                    },
                    'NextHeelStrike': {
                        'phase': keypoints['NextHeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['NextHeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['NextHeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['NextHeelStrike'][0][0]['acc'][0][0]
                    },
                    'PrevMaxSwing': {
                        'phase': keypoints['PrevMaxSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['PrevMaxSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['PrevMaxSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['PrevMaxSwing'][0][0]['acc'][0][0]
                    }
                }
        return kp_Ankle          
    
    def collect_kp_pelvis(self,keypoints):
        kp_Pelvis = {
                    'HeelStrike': {
                        'phase': keypoints['HeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['HeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['HeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['HeelStrike'][0][0]['acc'][0][0]
                    },
                    'MaxStance': {
                        'phase': keypoints['MaxStance'][0][0]['phase'][0][0],
                        'ang': keypoints['MaxStance'][0][0]['ang'][0][0],
                        'vel': keypoints['MaxStance'][0][0]['vel'][0][0],
                        'acc': keypoints['MaxStance'][0][0]['acc'][0][0]
                    },
                    'Mid': {
                        'phase': keypoints['MidSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MidSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MidSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MidSwing'][0][0]['acc'][0][0]
                    },
                     'MinSwing': {
                        'phase': keypoints['MinSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['MinSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['MinSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['MinSwing'][0][0]['acc'][0][0]
                    },
                    'NextHeelStrike': {
                        'phase': keypoints['NextHeelStrike'][0][0]['phase'][0][0],
                        'ang': keypoints['NextHeelStrike'][0][0]['ang'][0][0],
                        'vel': keypoints['NextHeelStrike'][0][0]['vel'][0][0],
                        'acc': keypoints['NextHeelStrike'][0][0]['acc'][0][0]
                    },
                    'PrevMinSwing': {
                        'phase': keypoints['PrevMinSwing'][0][0]['phase'][0][0],
                        'ang': keypoints['PrevMinSwing'][0][0]['ang'][0][0],
                        'vel': keypoints['PrevMinSwing'][0][0]['vel'][0][0],
                        'acc': keypoints['PrevMinSwing'][0][0]['acc'][0][0]
                    }
                }
        return kp_Pelvis         


    def generate_trajectory_callback(self, request, response):
        current_step_length = request.therapy_requirements.step_length*100
        current_step_height = request.therapy_requirements.step_height*100
        self.femur = request.measurements.femur*100
        self.tibia = request.measurements.tibia*100
        self.pelvis = request.measurements.width_pelvis*100

        #self.get_logger().info("Incoming request")
        # Crea el tensor de entrada para la red neuronal
        input_tensor = torch.tensor([[self.femur, self.tibia, self.pelvis, current_step_length, current_step_height]], dtype=torch.float32).to(self.device)
        # Realizar la inferencia
        with torch.no_grad():
            output_tensor = self.model(input_tensor)
        
        # Convertir el tensor de salida en una lista para publicar el array
        output_list = output_tensor.squeeze(0).tolist()

        if request.graph:
            # Save the data to a .mat file
            output_dict = {'data_salida': output_list}
            package_path = get_package_share_directory("nimble")
            file_path = os.path.join(package_path, "data_salida.mat")
            scipy.io.savemat(file_path, output_dict)
            # Print a message indicating that the data has been saved
            self.get_logger().info(f"KPS result data saved to {file_path}")

        #SELECT DATA
        #convertir BD a diccionario
        data_dict = self.mat_to_dict(self.data)
        # Obtener datos keypoints en funcion del valor de current_step_length y current_step_height
        if current_step_length <= 50:
            # Comprobar el rango de current_step_height                     
            if current_step_height < 5:
                # Acceder a dataL50H05
                data = data_dict['dataL50H05']
            elif current_step_height < 10:
                # Acceder a dataL50H10
                data = data_dict['dataL50H10']
            elif current_step_height < 15:
                # Acceder a dataL50H15
                data = data_dict['dataL50H15']
            elif current_step_height < 20:
                # Acceder a dataL50H20
                data = data_dict['dataL50H20']
            elif current_step_height < 25:
                # Acceder a dataL50H25
                data = data_dict['dataL50H25']
            elif current_step_height < 30:
                # Acceder a dataL50H30
                data = data_dict['dataL50H30']
            elif current_step_height < 35:
                # Acceder a dataL50H35
                data = data_dict['dataL50H35']
            else:
                # Acceder a dataL50H40
                data = data_dict['dataL50H40']
        
        elif current_step_length <= 65:
            # Comprobar el rango de current_step_height                     
            if current_step_height < 5:
                # Acceder a dataL65H05
                data = data_dict['dataL65H05']
            elif current_step_height < 10:
                # Acceder a dataL65H10
                data = data_dict['dataL65H10']
            elif current_step_height < 15:
                # Acceder a dataL65H15
                data = data_dict['dataL65H15']
            elif current_step_height < 20:
                # Acceder a dataL65H20
                data = data_dict['dataL65H20']
            elif current_step_height < 25:
                # Acceder a dataL65H25
                data = data_dict['dataL65H25']
            elif current_step_height < 30:
                # Acceder a dataL65H30
                data = data_dict['dataL65H30']
            elif current_step_height < 35:
                # Acceder a dataL65H35
                data = data_dict['dataL65H35']
            else:
                # Acceder a dataL65H40
                data = data_dict['dataL65H40']
        # Comprobar el rango de current_step_length entre 65-80
        elif current_step_length <= 80: 
            # Comprobar el rango de current_step_height                     
            if current_step_height < 5:
                # Acceder a dataL80H05
                data = data_dict['dataL80H05']
            elif current_step_height < 10:
                # Acceder a dataL80H10
                data = data_dict['dataL80H10']
            elif current_step_height < 15:
                # Acceder a dataL80H15
                data = data_dict['dataL80H15']
            elif current_step_height < 20:
                # Acceder a dataL80H20
                
                data = data_dict['dataL80H20']
            elif current_step_height < 25:
                # Acceder a dataL80H25
                
                data = data_dict['dataL80H25']
            elif current_step_height < 30:
                # Acceder a dataL80H30
                data = data_dict['dataL80H30']
            elif current_step_height < 35:
                # Acceder a dataL80H35
                data = data_dict['dataL80H35']
            else:
                # Acceder a dataL80H40
                data = data_dict['dataL80H40']
        elif current_step_length > 80:
            # Comprobar el rango de current_step_height                     
            if current_step_height < 5:
                # Acceder a dataL100H05
                data = data_dict['dataL100H05']
            elif current_step_height < 10:
                # Acceder a dataL100H10
                data = data_dict['dataL100H10']
            elif current_step_height < 15:
                # Acceder a dataL100H15
                data = data_dict['dataL100H15']
            elif current_step_height < 20:
                # Acceder a     dataL100H20
                data = data_dict['dataL100H20']
            elif current_step_height < 25:
                # Acceder a dataL100H25
                data = data_dict['dataL100H25']
            elif current_step_height < 30:
                # Acceder a dataL100H30
                data = data_dict['dataL100H30']
            elif current_step_height < 35:
                # Acceder a dataL100H35
                data = data_dict['dataL100H35']
            else:
                # Acceder a dataL100H40
                data = data_dict['dataL100H40']       
                            
        # Accessing subfields to keypoints
        hip_avg_keypoints = data['hip'][0][0]['avg'][0][0]['keypoints'][0][0]
        knee_avg_keypoints = data['knee'][0][0]['avg'][0][0]['keypoints'][0][0]
        ankle_avg_keypoints = data['ankle'][0][0]['avg'][0][0]['keypoints'][0][0]
        pelvis_avg_keypoints = data['pelvis'][0][0]['avg'][0][0]['keypoints'][0][0]

        #Crear estructuras con los kp de referencia para el rango de altura y distancia
        ref_hip=self.collect_kp_hip(hip_avg_keypoints)
        ref_knee=self.collect_kp_knee(knee_avg_keypoints)
        ref_ankle=self.collect_kp_ankle(ankle_avg_keypoints)
        ref_pelvis=self.collect_kp_pelvis(pelvis_avg_keypoints)    
        
        #Crear estructura con el resultado del calculo de la red neuronal
        targets_Hip = {
            'HeelStrike': {
                'phase': output_list[0],
                'ang': output_list[1]
            },
            'Min': {
                'phase': output_list[2],
                'ang': output_list[3]
            },
            'Max': {
                'phase': output_list[4],
                'ang': output_list[5]
            }
            
        }
        targets_Knee = {        
            'HeelStrike': {
                'phase': output_list[6],
                'ang': output_list[7]
            },
            'MaxStance': {
                'phase': output_list[8],
                'ang': output_list[9]
            },
            'Min': {
                'phase': output_list[10],
                'ang': output_list[11]
            },
            'MaxSwing': {
                'phase': output_list[12],
                'ang': output_list[13]
            }
        }
        targets_Ankle = {
            'HeelStrike': {
                'phase': output_list[14],
                'ang': output_list[15]
            },
            'MinStance': {
                'phase': output_list[16],
                'ang': output_list[17]
            },
            'MaxStance': {
                'phase': output_list[18],
                'ang': output_list[19]
            },
            'MinSwing': {
                'phase': output_list[20],
                'ang': output_list[21]
            },
            'MaxSwing': {
                'phase': output_list[22],
                'ang': output_list[23]
            }
        }   
        targets_Pelvis = {
            'HeelStrike': {
                'phase': output_list[24],
                'ang': output_list[25]
            },
            'Max': {
                'phase': output_list[26],
                'ang': output_list[27]
            },
            'Min': {
                'phase': output_list[28],
                'ang': output_list[29]
            }
        }
               
        #Modify keypoint phase,ang,vel,acc compared to reference keypoints
        new_hipKeyPoints = self.modify_HipKeyPoints(ref_hip, targets_Hip)
        new_kneeKeyPoints = self.modify_KneeKeyPoints(ref_knee, targets_Knee)
        new_ankleKeyPoints = self.modify_AnkleKeyPoints(ref_ankle, targets_Ankle)
        new_pelvisKeyPoints = self.modify_PelvisKeyPoints(ref_pelvis, targets_Pelvis)

        #self.get_logger().info(f"New Hip Keypoints: {new_hipKeyPoints}")
        #self.get_logger().info(f"New Knee Keypoints: {new_kneeKeyPoints}")
        #self.get_logger().info(f"New Ankle Keypoints: {new_ankleKeyPoints}")
        #self.get_logger().info(f"New Pelvis Keypoints: {new_pelvisKeyPoints}")
        
        #Calculate Splines from Keypoints for each joint
        numPoints=100
        hipSplineL = {}
        hipSplineL['phase'], hipSplineL['ang'], hipSplineL['vel'], hipSplineL['acc'] = self.quinticSpline_fromKeyPoints(new_hipKeyPoints, numPoints)
        hipSplineL['phase'] = np.append(hipSplineL['phase'], 100)
        hipSplineL['ang'] = np.append(hipSplineL['ang'], hipSplineL['ang'][0])
                        
        kneeSplineL = {}
        kneeSplineL['phase'], kneeSplineL['ang'], kneeSplineL['vel'], kneeSplineL['acc'] = self.quinticSpline_fromKeyPoints(new_kneeKeyPoints, numPoints)
        kneeSplineL['phase'] = np.append(kneeSplineL['phase'], 100)
        kneeSplineL['ang'] = np.append(kneeSplineL['ang'], kneeSplineL['ang'][0])

        ankleSplineL = {}
        ankleSplineL['phase'], ankleSplineL['ang'], ankleSplineL['vel'], ankleSplineL['acc'] = self.quinticSpline_fromKeyPoints(new_ankleKeyPoints, numPoints)
        ankleSplineL['phase'] = np.append(ankleSplineL['phase'], 100)
        ankleSplineL['ang'] = np.append(ankleSplineL['ang'], ankleSplineL['ang'][0])

        pelvisSpline = {}
        pelvisSpline['phase'], pelvisSpline['ang'], pelvisSpline['vel'], pelvisSpline['acc'] = self.quinticSpline_fromKeyPoints(new_pelvisKeyPoints, numPoints)
        pelvisSpline['phase'] = np.append(pelvisSpline['phase'], 100)
        pelvisSpline['ang'] = np.append(pelvisSpline['ang'], pelvisSpline['ang'][0])

        # create spline values for R leg inverting cycle 0-50 to 50-100%
        hipSplineR = {}
        hipSplineR['ang'] = np.append(hipSplineL['ang'][numPoints//2:], hipSplineL['ang'][:numPoints//2])
        kneeSplineR = {}
        kneeSplineR['ang'] = np.append(kneeSplineL['ang'][numPoints//2:], kneeSplineL['ang'][:numPoints//2])
        ankleSplineR = {}
        ankleSplineR['ang'] = np.append(ankleSplineL['ang'][numPoints//2:], ankleSplineL['ang'][:numPoints//2])
        
        
        joint_trajectory = JointTrajectory()
        joint_trajectory.joint_names = [
            "hipR", "kneeR", "ankleR", "hipL", "kneeL", "ankleL",
            "pelvisList", "pelvisTilt", "hipR_abd", "hipL_abd"
        ]
        for i in range(numPoints):
                    # Create a new trajectory point
                    point = JointTrajectoryPoint()
                    #self.get_logger().info(f"JointTrajectoryPoint: {[hipSplineR['ang'][i], kneeSplineR['ang'][i]]}")
                    point.positions = [float(hipSplineL['ang'][i]), float(kneeSplineL['ang'][i]), float(ankleSplineL['ang'][i]), float(hipSplineR['ang'][i]), float(kneeSplineR['ang'][i]), float(ankleSplineR['ang'][i]), -float(pelvisSpline['ang'][i]),0.0,0.0,0.0]
                    joint_trajectory.points.append(point)
        
        
        #save spline data to .mat file
        # Create a dictionary to hold the data
        data = {
            'hipSpline': hipSplineL,
            'kneeSpline': kneeSplineL,
            'ankleSpline': ankleSplineL,
            'pelvisSpline': pelvisSpline
        }

        if request.graph:
            # Save the data to a .mat file
            package_path = get_package_share_directory("nimble")
            file_path = os.path.join(package_path, "spline_data.mat")
            scipy.io.savemat(file_path, data)
            # Print a message indicating that the data has been saved
            self.get_logger().info(f"Splines data saved to {file_path}")

        if request.graph and global_state_value != 8 and global_state_value != 3 and global_state_value != 4:
            #plot x,y with hipSpline phase, ang
            plt.clf() 
            plt.plot(hipSplineL['phase'], hipSplineL['ang'], label='Hip')
            plt.plot(kneeSplineL['phase'], kneeSplineL['ang'], label='Knee')
            plt.plot(ankleSplineL['phase'], ankleSplineL['ang'], label='Ankle')
            plt.plot(pelvisSpline['phase'], pelvisSpline['ang'], label='Pelvis')
            plt.xlabel('Phase')
            plt.ylabel('Angle')
            plt.title('Joint Trajectory')
            plt.legend()
            plt.grid()
            #plt.show()
            
            # dentro de tu función
            buf = BytesIO()
            plt.savefig(buf, format='png')
            buf.seek(0)
            img_base64 = base64.b64encode(buf.getvalue()).decode('utf-8')
            #plt.close()
            self.pub_img.publish(String(data=img_base64))
        
        response.joints_trajectory = joint_trajectory
        return response
    


    def callback_global_state(self, msg):
        global global_state_value
        global_state_value = msg.data
        #self.get_logger().info(f'Estado global recibido: {global_state_value}')


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryGeneratorService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()