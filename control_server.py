import asyncio
import numpy as np
from usv_control_system import ControlSystem
from usv_control_system import Axes
from asynctimer import AsyncTimer
from async_hiwonder_reader import AsyncHiwonderReader
from thruster import Thrusters
from enum import IntEnum
import math
from packets import (pack_poll_telemetry_packet, 
                    pack_usv_telemetry_packet, 
                    unpack_ground_to_usv, 
                    unpack_poll_telemetry_packet, 
                    unpack_usv_telemetry_packet)
from packets import (UDP_GROUND_TO_USV,
                     UDP_GROUND_TO_USV_FLAGS,
                     UDP_USV_TELEMETRY,
                     UDP_USV_TELEMETRY_FLAGS)

MAX_POWER = 0.3

def clamp(value, low, high):
    return max(min(value, high), low)

class WorkMode(IntEnum):
    WAITING = -1
    MANUAL_CONTROL = 0
    MANUAL_MOVE_TO_POINT = 1
    SWARM = 2

class PID:
    def __init__(self, kp, ki, kd, setpoint=0.0, integral_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.previous_error = 0.0

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0

    def set_setpoint(self, setpoint):
        self.setpoint = setpoint

    def compute(self, measurement, dt):
        error = self.setpoint - measurement
        self.integral += error * dt
        if self.integral_limit is not None:
            self.integral = clamp(self.integral, -self.integral_limit, self.integral_limit)
        derivative = (error - self.previous_error) / dt if dt > 0 else 0.0
        self.previous_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative

class ControlSystemServer(asyncio.Protocol):
    def __init__(self, control_system: ControlSystem, timer: AsyncTimer, thrusters: Thrusters, hiwonder_reader: AsyncHiwonderReader):
        self.control_system = control_system
        self.timer = timer
        self.thrusters = thrusters
        self.hiwonder_reader = hiwonder_reader
        self.id = 0
        self.position = [0, 0]
        self.yaw = 0
        self.next_point_position = [0, 0]
        self.target_position = [0, 0]
        self.work_mode = WorkMode.WAITING
        self.ground_ip = None
        self.ground_port = None
        self.eulers = [0, 0, 0]
        self.remote_adress = None
        self.forward_pid = PID(kp=2.0, ki=0.1, kd=2.0, integral_limit=1.0)
        self.transport = None        
        
        self.second_usv_telem = {'enable': None, 'swarm': None, 'point_achieved': None, 
                                 'ID': None, 'X': None, 'Y': None, 'yaw': None, 'target_x': None, 
                                 'target_y': None, 'next_x': None, 'next_y': None}
        
        self.telemetry = {'enable': None, 'swarm': None, 'point_achieved': None, 
                                 'ID': None, 'X': None, 'Y': None, 'yaw': None, 'target_x': None, 
                                 'target_y': None, 'next_x': None, 'next_y': None}
        
        self.timer.subscribe(self.control_system_tick)
        self.timer.start()
    
    def connection_made(self, transport):        
        self.transport = transport
    
    def datagram_received(self, data, address):
        packet = data
        # Someone polls telemetry
        packet_len = len(packet)
        print(packet_len)
        if packet_len == 2:
            if unpack_poll_telemetry_packet(packet):
                self.send_telemetry(address)
        # Control from ground
        if packet_len == 36:
            # Upack packet
            control_packet = unpack_ground_to_usv(packet)
            print(control_packet)
            # print('Control packet:')
            # print(control_packet)
            if packet is None:
                return
            self.remote_adress = address
            # Flags
            flags = np.uint64(control_packet[UDP_GROUND_TO_USV.FLAGS])
            enable_flag = flags[UDP_GROUND_TO_USV_FLAGS.SYS_ENABLE]
            swarm_flag = flags[UDP_GROUND_TO_USV_FLAGS.IS_SWARM]
            move_to_target_flag = flags[UDP_GROUND_TO_USV_FLAGS.MOVE_TO_TARGET]
            # Determine workmode
            if enable_flag:
                if swarm_flag:
                    self.work_mode = WorkMode.SWARM
                else:
                    if move_to_target_flag:
                        self.work_mode = WorkMode.MANUAL_MOVE_TO_POINT
                    else:
                        self.work_mode = WorkMode.MANUAL_CONTROL
            # Get id
            self.id = control_packet[UDP_GROUND_TO_USV.ID]
            # Get coordinates
            self.position = [control_packet[UDP_GROUND_TO_USV.COORD_X],
                             control_packet[UDP_GROUND_TO_USV.COORD_Y]]
            # Get manual controls
            if self.work_mode == WorkMode.MANUAL_CONTROL:
                forward_thrust = control_packet[UDP_GROUND_TO_USV.FORWARD_THRUST]
                yaw_thrust = control_packet[UDP_GROUND_TO_USV.YAW_THRUST]
                self.control_system.setAxisInput(Axes.FORWARD, forward_thrust * 100 * MAX_POWER)
                self.control_system.setAxisInput(Axes.YAW, yaw_thrust * 100 * MAX_POWER)
            # Get target points    
            if self.work_mode == WorkMode.MANUAL_MOVE_TO_POINT:
                self.next_point_position = [control_packet[UDP_GROUND_TO_USV.TARGET_X],
                                            control_packet[UDP_GROUND_TO_USV.TARGET_Y]]
            if self.work_mode == WorkMode.SWARM:
                self.target_position = [control_packet[UDP_GROUND_TO_USV.TARGET_X],
                                        control_packet[UDP_GROUND_TO_USV.TARGET_Y]]
        ## Get telemetry from other agent
        if packet_len == 40:
            data = unpack_usv_telemetry_packet(packet)
            if data is None:
                return
            self.second_usv_telem['enable'] = data[UDP_USV_TELEMETRY.FLAGS][UDP_USV_TELEMETRY_FLAGS.SYS_ENABLE]
            self.second_usv_telem['swarm'] = data[UDP_USV_TELEMETRY.FLAGS][UDP_USV_TELEMETRY_FLAGS.IS_SWARM]
            self.second_usv_telem['point_achieved'] = data[UDP_USV_TELEMETRY.FLAGS][UDP_USV_TELEMETRY_FLAGS.IS_POINT_ACHIEVED]
            self.second_usv_telem['ID'] = data[UDP_USV_TELEMETRY.ID]
            self.second_usv_telem['X'] = data[UDP_USV_TELEMETRY.COORD_X]
            self.second_usv_telem['Y'] = data[UDP_USV_TELEMETRY.COORD_Y]
            self.second_usv_telem['yaw'] = data[UDP_USV_TELEMETRY.YAW]
            self.second_usv_telem['target_x'] = data[UDP_USV_TELEMETRY.TARGET_X]
            self.second_usv_telem['target_y'] = data[UDP_USV_TELEMETRY.TARGET_Y]
            self.second_usv_telem['next_x'] = data[UDP_USV_TELEMETRY.NEXT_PATH_POINT_X]
            self.second_usv_telem['next_y'] = data[UDP_USV_TELEMETRY.NEXT_PATH_POINT_Y]
            
            # TO DO передача данных в остальные модули
            
    def send_telemetry(self, adress):
        self.telemetry['enable'] = (self.work_mode == WorkMode.MANUAL_CONTROL or 
                                    self.work_mode == WorkMode.SWARM or 
                                    self.work_mode == WorkMode.MANUAL_MOVE_TO_POINT)
        self.telemetry['swarm'] = self.work_mode == WorkMode.SWARM
        self.telemetry['point_achieved'] = False
        self.telemetry['ID'] = self.id
        self.telemetry['X'] = self.position[0]
        self.telemetry['Y'] = self.position[1]
        self.telemetry['yaw'] = self.eulers[2]
        self.telemetry['target_x'] = self.target_position[0]
        self.telemetry['target_y'] = self.target_position[1]
        self.telemetry['next_x'] = self.next_point_position[0]
        self.telemetry['next_y'] = self.next_point_position[0]
        telem_list = []
        for _, value in self.telemetry.items():
            telem_list.append(value)
        pass
        flags = [telem_list[0], telem_list[1], telem_list[2]]
        telemetry = [flags]
        for i in range(3, len(telem_list)):
            telemetry.append(telem_list[i])
        packet = pack_usv_telemetry_packet(telemetry)
        if packet is not None:
            if self.transport is not None:
                if adress is not None:
                    self.transport.sendto(packet, adress)
        
    def control_system_tick(self):
        self.eulers = self.hiwonder_reader.getIMUAngles()
        # print(self.eulers)
        
        if (self.work_mode == WorkMode.MANUAL_MOVE_TO_POINT or 
            self.work_mode == WorkMode.SWARM):
            next_point_dx = self.next_point_position[0] - self.position[0]
            next_point_dy = self.next_point_position[1] - self.position[1]
            distance_to_target = math.sqrt(math.pow(next_point_dx,2) + math.pow(next_point_dx,2))
            direction_to_target = math.atan2(next_point_dx,next_point_dy)
            
            self.forward_pid.set_setpoint(0)
            forward_thrust = self.forward_pid.compute(distance_to_target, self.timer.getInterval())
            self.control_system.setAxisInput(Axes.FORWARD, forward_thrust)
            self.control_system.setPIDSetpoint(Axes.YAW, direction_to_target / math.pi * 180)
        
        self.control_system.setAxisValue(Axes.YAW, self.eulers[2])        
        
        thrust = self.control_system.getThrustersControls()
        self.thrusters.set_thrust_all(thrust)
        
        self.send_telemetry(self.remote_adress)
        # print(self.telemetry)
    
    def shutdown(self):
        print("Control system server stopped")