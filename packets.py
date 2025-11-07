from enum import IntEnum
import struct
import numpy as np
# ground to usv packet:
# flags, id, self_x, self_y, forward_thrust, yaw_thrust, target_x, target_y,
# flags: enable, swarm/manual, move_to_target

POLL_PACKET = [0xFF, 0xBB]

class UDP_GROUND_TO_USV(IntEnum):
    FLAGS = 0
    ID = 1
    COORD_X = 2
    COORD_Y = 3
    FORWARD_THRUST = 4
    YAW_THRUST = 5
    TARGET_X = 6
    TARGET_Y = 7
    
class UDP_GROUND_TO_USV_FLAGS(IntEnum):
    SYS_ENABLE = 0
    IS_SWARM = 1
    MOVE_TO_TARGET = 2
    
def pack_ground_to_usv(values: list, flags_list: list = None):
    if not len(values) == 8:
        print('Wrong ground to USV data length')
        return None
    data_flags = np.uint64(0)
    if flags_list is None:
        data_flags = values[UDP_GROUND_TO_USV.FLAGS]
    else:
        data_flags = data_flags | flags_list[UDP_GROUND_TO_USV_FLAGS.SYS_ENABLE] << UDP_GROUND_TO_USV_FLAGS.SYS_ENABLE
        data_flags = data_flags | flags_list[UDP_GROUND_TO_USV_FLAGS.IS_SWARM] << UDP_GROUND_TO_USV_FLAGS.IS_SWARM
        data_flags = data_flags | flags_list[UDP_GROUND_TO_USV_FLAGS.MOVE_TO_TARGET] << UDP_GROUND_TO_USV_FLAGS.MOVE_TO_TARGET
    packet = struct.pack('=Qfffffff',
                       data_flags,
                       values[UDP_GROUND_TO_USV.ID],
                       values[UDP_GROUND_TO_USV.COORD_X],
                       values[UDP_GROUND_TO_USV.COORD_Y],
                       values[UDP_GROUND_TO_USV.FORWARD_THRUST],
                       values[UDP_GROUND_TO_USV.YAW_THRUST],
                       values[UDP_GROUND_TO_USV.TARGET_X],
                       values[UDP_GROUND_TO_USV.TARGET_Y])
    return packet

def unpack_ground_to_usv(packet:bytes):
    if not len(packet) == 36:
        print('Wrong ground to USV packet length')
        return None
    data = struct.unpack_from('=Qfffffff', packet)
    # print(packet)
    # print(data)
    values = []
    flags = [0,0,0]
    flags[UDP_GROUND_TO_USV_FLAGS.SYS_ENABLE] = data[0] & 1 << UDP_GROUND_TO_USV_FLAGS.SYS_ENABLE
    flags[UDP_GROUND_TO_USV_FLAGS.IS_SWARM] = data[0] & 1 << UDP_GROUND_TO_USV_FLAGS.IS_SWARM
    flags[UDP_GROUND_TO_USV_FLAGS.MOVE_TO_TARGET] = data[0] & 1 << UDP_GROUND_TO_USV_FLAGS.MOVE_TO_TARGET
    # data[0] = flags
    for i, val in enumerate(data):
        if i == 0:
            values.append(flags)
        else:
            values.append(val)
    return values

# USV telemetry packet:
# flags, id, self_x, self_y, yaw_angle, target_x, target_y, next_point_x, next_point_y
# flags: enable, swarm/manual, is_point_achieved

class UDP_USV_TELEMETRY(IntEnum):
    FLAGS = 0
    ID = 1
    COORD_X = 2
    COORD_Y = 3
    YAW = 4
    TARGET_X = 5
    TARGET_Y = 6
    NEXT_PATH_POINT_X = 7
    NEXT_PATH_POINT_Y = 8
    
class UDP_USV_TELEMETRY_FLAGS(IntEnum):
    SYS_ENABLE = 0
    IS_SWARM = 1
    IS_POINT_ACHIEVED = 2

def pack_usv_telemetry_packet(values: list, flags_list: list = None):
    if not len(values) == 9:
        print('Wrong USV telemetry data length')
        return None
    data_flags = np.uint64(0)
    flags_cont = []
    if flags_list is None:
        flags_cont = values[UDP_USV_TELEMETRY.FLAGS]
    else:
        flags_cont = flags_list
    data_flags = data_flags | np.uint64(flags_cont[UDP_USV_TELEMETRY_FLAGS.SYS_ENABLE]            << UDP_USV_TELEMETRY_FLAGS.SYS_ENABLE)
    data_flags = data_flags | np.uint64(flags_cont[UDP_USV_TELEMETRY_FLAGS.IS_SWARM]              << UDP_USV_TELEMETRY_FLAGS.IS_SWARM)
    data_flags = data_flags | np.uint64(flags_cont[UDP_USV_TELEMETRY_FLAGS.IS_POINT_ACHIEVED]     << UDP_USV_TELEMETRY_FLAGS.IS_POINT_ACHIEVED)
    for elem in values:
        if type(elem) == int:
            elem = float(elem) 
        if elem is None:
            return None
    packet = struct.pack('=Qffffffff',
                       data_flags,
                       values[UDP_USV_TELEMETRY.ID],
                       values[UDP_USV_TELEMETRY.COORD_X],
                       values[UDP_USV_TELEMETRY.COORD_Y],
                       values[UDP_USV_TELEMETRY.YAW],
                       values[UDP_USV_TELEMETRY.TARGET_X],
                       values[UDP_USV_TELEMETRY.TARGET_Y],
                       values[UDP_USV_TELEMETRY.NEXT_PATH_POINT_X],
                       values[UDP_USV_TELEMETRY.NEXT_PATH_POINT_Y])
    return packet

def unpack_usv_telemetry_packet(packet:bytes):
    if not len(packet) == 40:
        print('Wrong USV telemetry packet length')
        return None
    data = struct.unpack_from('=Qffffffff', packet)
    flags = [0,0,0]
    flags[UDP_USV_TELEMETRY_FLAGS.SYS_ENABLE] = data[0] & 1         << UDP_USV_TELEMETRY_FLAGS.SYS_ENABLE
    flags[UDP_USV_TELEMETRY_FLAGS.IS_SWARM] = data[0] & 1           << UDP_USV_TELEMETRY_FLAGS.IS_SWARM
    flags[UDP_USV_TELEMETRY_FLAGS.IS_POINT_ACHIEVED] = data[0] & 1  << UDP_USV_TELEMETRY_FLAGS.IS_POINT_ACHIEVED
    data[0] = flags
    return data

# Poll for telemetry packet
def pack_poll_telemetry_packet():
    data = POLL_PACKET
    packet = struct.pack('=bb',
                         data[0],
                         data[1])
    return packet

def unpack_poll_telemetry_packet(packet):
    data = struct.unpack_from('=bb', packet)
    if data == POLL_PACKET:
        return True
    else:
        return False