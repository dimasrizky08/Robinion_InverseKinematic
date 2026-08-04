#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import time

class IKController(Node):
    def __init__(self):
        super().__init__('ik_controller')
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)

        self.declare_parameter('mode', 'walk')
        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', 0.0)

        self.timer = self.create_timer(0.05, self.timer_callback)
        self.start_time = time.time()

        # KONSTANTA PANJANG LINK
        self.L1   = 0.18
        self.L2   = 0.18
        self.knee = 0.04 

        # Offset kalibrasi
        self.offset_hippitch = 0.0
        self.offset_ankle    = 0.0

        # self.get_logger().info('IK Controller 2 Kaki Aktif!')
        # self.get_logger().info(f'L1={self.L1}, L2={self.L2}, L_total={self.L1+self.L2}')

    def hitung_IK(self, xStep, yStep, zStep):
        L_total = self.L1 + self.L2   # = 0.400
        z_eff = L_total - zStep

        r = math.sqrt(z_eff**2 + xStep**2)
        r_clamped = min(r, L_total - 1e-6)

        # Hip Pitch
        pitch_term1 = math.atan2(xStep, z_eff)
        ratio_pitch = r_clamped / L_total
        ratio_pitch = max(-1.0, min(1.0, ratio_pitch))
        pitch_term2 = math.acos(ratio_pitch)
        theta_hippitch = pitch_term1 + pitch_term2

        # Ankle Pitch
        ratio_ankle1 = xStep / r_clamped
        ratio_ankle1 = max(-1.0, min(1.0, ratio_ankle1))
        ankle_term1 = math.acos(ratio_ankle1)
        theta_anklepitch = ankle_term1 + pitch_term2 - (math.pi / 2.0)

        # Roll
        theta_hiproll   = math.atan2(yStep, z_eff)
        theta_ankleroll = theta_hiproll

        return theta_hippitch, theta_anklepitch, theta_hiproll, theta_ankleroll

    def hitung_target_walk(self, phase):
        # Hitung target x, z berdasarkan phase lintasan elips.
        stride_length = 0.20
        step_height   = 0.05
        if phase < math.pi:
            x = -(stride_length / 2.0) * math.cos(phase)
            z = step_height * math.sin(phase)
        else:
            x = (stride_length / 2.0) * math.cos(phase - math.pi)
            z = 0.0
        return x, z

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        msg.name = [
            'torso_pitch_joint',
            'head_yaw_joint',
            'head_pitch_joint',
            'right_shoulder_pitch_joint',
            'right_shoulder_roll_joint',
            'right_elbow_yaw_joint',
            'right_elbow_pitch_joint',
            'left_shoulder_pitch_joint',
            'left_shoulder_roll_joint',
            'left_elbow_yaw_joint',
            'left_elbow_pitch_joint',
            
            # Kaki Kanan
            'right_hip_yaw_joint',
            'right_hip_roll_joint',
            'right_front_thigh_pitch_joint',
            'right_back_thigh_pitch_joint',
            'right_knee_pitch_joint',
            'right_front_shin_pitch_joint',
            'right_back_shin_pitch_joint',
            'right_ankle_pitch_joint',
            'right_ankle_roll_joint',
            
            # Kaki Kiri
            'left_hip_yaw_joint',
            'left_hip_roll_joint',
            'left_front_thigh_pitch_joint',
            'left_back_thigh_pitch_joint',
            'left_knee_pitch_joint',
            'left_front_shin_pitch_joint',
            'left_back_shin_pitch_joint',
            'left_ankle_pitch_joint',
            'left_ankle_roll_joint'
        ]
        
        # msg.name = [
        #     'head_yaw_joint',
        #     'head_pitch_joint',
            
        #     'left_shoulder_pitch_joint',
        #     'left_shoulder_roll_joint',
        #     'left_elbow_pitch_joint',
        #     'left_elbow_yaw_joint',
            
        #     'right_shoulder_pitch_joint',
        #     'right_shoulder_roll_joint',
        #     'right_elbow_pitch_joint',
        #     'right_elbow_yaw_joint',
            
        #     'torso_pitch_joint',
        
        #     'left_hip_yaw_joint',
        #     'left_hip_roll_joint',
        #     'left_front_thigh_pitch_joint', #'left_free_hip_pitch
        #     'left_back_thigh_pitch_joint',  #'left_hip_pitch',
        #     'left_knee_pitch_joint',        #'left_knee_pitch_up',
        #     'left_front_shin_pitch_joint',  #'left_free_knee_pitch_down
        #     'left_back_shin_pitch_joint'    #'left_knee_pitch_down',
        #     'left_ankle_pitch_joint',
        #     'left_ankle_roll_joint',
            
        #     'right_hip_yaw_joint',
        #     'right_hip_roll_joint',
        #     'right_front_thigh_pitch_joint',#'right_free_hip_pitch
        #     'right_back_thigh_pitch_joint'  #'right_hip_pitch',
        #     'right_knee_pitch_joint',       #'right_knee_pitch_up',
        #     'right_front_shin_pitch_joint', #'right_free_knee_pitch_down
        #     'right_back_shin_pitch_joint'   #'right_knee_pitch_down',
        #     'right_ankle_pitch_joint',
        #     'right_ankle_roll_joint',
        # ]

        mode_aktif = self.get_parameter('mode').get_parameter_value().string_value

        if mode_aktif == 'manual':
            # Mode manual: kedua kaki gerak bersamaan dengan input yang sama
            target_x = self.get_parameter('target_x').get_parameter_value().double_value
            target_y = self.get_parameter('target_y').get_parameter_value().double_value
            target_z = self.get_parameter('target_z').get_parameter_value().double_value

            x_kanan = target_x
            y_kanan = target_y
            z_kanan = target_z
            
            x_kiri  = target_x
            y_kiri  = target_y
            z_kiri  = target_z

        else:
            # Mode walk: kaki kiri dan kanan berbeda phase sebesar π
            t = time.time() - self.start_time
            kecepatan = 2.0

            phase_kanan = (t * kecepatan) % (2 * math.pi)
            phase_kiri  = (t * kecepatan + math.pi) % (2 * math.pi)

            x_kanan, z_kanan = self.hitung_target_walk(phase_kanan)
            x_kiri,  z_kiri  = self.hitung_target_walk(phase_kiri)
            y_kanan = 0.0
            y_kiri  = 0.0

        # Hitung IK kaki kanan
        th_hp_r, th_ap_r, th_hr_r, th_ar_r = self.hitung_IK(x_kanan, y_kanan, z_kanan)

        # Hitung IK kaki kiri
        th_hp_l, th_ap_l, th_hr_l, th_ar_l = self.hitung_IK(x_kiri, y_kiri, z_kiri)

        # ================================================================
        # SIGN CONVENTION:
        # Kaki kanan: axis "0 -1 0" → sudut positif = gerak maju
        # Kaki kiri:  axis "0  1 0" → sudut positif = gerak maju (mirror)
        # Karena axis sudah di-flip di URDF, nilai sudut SAMA untuk kedua kaki
        # Jika visual terbalik, flip tanda pada kaki kiri di sini
        # ================================================================

        msg.position = [
            0.0, # torso_pitch_joint
            0.0, # head_yaw_joint
            0.0, # head_pitch_joint
            0.0, # right_shoulder_pitch_joint
            0.0, # right_shoulder_roll_joint
            0.0, # right_elbow_yaw_joint
            0.0, # right_elbow_pitch_joint
            0.0, # left_shoulder_pitch_joint
            0.0, # left_shoulder_roll_joint
            0.0, # left_elbow_yaw_joint
            0.0, # left_elbow_pitch_joint
            
            # --- KAKI KANAN (IK) ---
            0.0,                                 # right_hip_yaw_joint
            th_hr_r,                             # right_hip_roll_joint
            th_hp_r + self.offset_hippitch,   # right_front_thigh_pitch_joint
            th_hp_r + self.offset_hippitch,   # right_back_thigh_pitch_joint (mimic)
            -th_hp_r,                             # right_knee_pitch_joint
            -th_ap_r,                             # right_front_shin_pitch_joint
            -th_ap_r,                             # right_back_shin_pitch_joint (mimic)
            -(th_ap_r + self.offset_ankle),         # right_ankle_pitch_joint
            th_ar_r,                             # right_ankle_roll_joint
            
            # --- KAKI KIRI (IK) ---
            0.0,                                 # left_hip_yaw_joint
            th_hr_l,                             # left_hip_roll_joint
            -(th_hp_l + self.offset_hippitch),      # left_front_thigh_pitch_joint
            -(th_hp_l + self.offset_hippitch),      # left_back_thigh_pitch_joint (mimic)
            th_hp_l,                            # left_knee_pitch_joint
            th_ap_l,                            # left_front_shin_pitch_joint
            th_ap_l,                            # left_back_shin_pitch_joint (mimic)
            th_ap_l + self.offset_ankle,      # left_ankle_pitch_joint
            th_ar_l                              # left_ankle_roll_joint
        ]
        
        # msg.position = [
        #     0.0, # head_yaw_joint
        #     0.0, # head_pitch_joint
            
        #     0.0, # l_shoulder_pitch_joint
        #     0.0, # l_shoulder_roll_joint
        #     0.0, # l_elbow_pitch_joint
        #     0.0, # l_elbow_yaw_joint
            
        #     0.0, # r_shoulder_pitch_joint
        #     0.0, # r_shoulder_roll_joint
        #     0.0, # r_elbow_pitch_joint
        #     0.0, # r_elbow_yaw_joint
            
        #     0.0, # torso_pitch_joint
            
        #     # --- KAKI KIRI (IK) ---
        #     0.0,                                 # left_hip_yaw_joint
        #     th_hr_l,                             # left_hip_roll_joint
        #     th_hp_l + self.offset_hippitch,      # left_front_thigh_pitch_joint
        #     th_hp_l + self.offset_hippitch,      # left_back_thigh_pitch_joint (mimic)
        #     th_hp_l,                            # left_knee_pitch_joint (-mimic)
        #     th_ap_l,                            # left_front_shin_pitch_joint
        #     th_ap_l,                            # left_back_shin_pitch_joint (mimic)
        #     th_ap_l + self.offset_ankle,      # left_ankle_pitch_joint
        #     th_ar_l,                             # left_ankle_roll_joint
            
        #     # --- KAKI KANAN (IK) ---
        #     0.0,                                 # right_hip_yaw_joint
        #     th_hr_r,                             # right_hip_roll_joint
        #     th_hp_r + self.offset_hippitch,   # right_front_thigh_pitch_joint
        #     th_hp_r + self.offset_hippitch,   # rright_back_thigh_pitch_joint (mimic)
        #     th_hp_r,                             # right_knee_pitch_joint (-mimic)
        #     th_ap_r,                             # right_front_shin_pitch_joint
        #     th_ap_r,                             # right_back_shin_pitch_joint (mimic)
        #     th_ap_r + self.offset_ankle,         # right_ankle_pitch_joint
        #     th_ar_r                              # right_ankle_roll_joint
        # ]

        msg.velocity = []
        msg.effort   = []
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = IKController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
