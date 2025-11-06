import asyncio
import pigpio
from asynctimer import AsyncTimer
from async_hiwonder_reader import AsyncHiwonderReader
from usv_control_system import ControlSystem
from usv_control_system import ThrustersNames
from usv_control_system import Axes
from thruster import Thrusters
from control_server import ControlSystemServer
import os
import json

## Init raspberry pi gpio daemon
pi = pigpio.pi()

## Init main asyncio loop
loop = asyncio.get_event_loop()

## Thrusters and servos setup
# Order
thruster_order = [ThrustersNames.T_LEFT,
                  ThrustersNames.T_RIGHT,
                  ThrustersNames.SERVO]
# Direction correction
thrusters_direction_corrections = [1, -1, 1]
# Maximum range for control values
trusters_values = [-100, 100]
# Pins 
thrustersPins = [0] * 6
thrustersPins[thruster_order.index(ThrustersNames.T_RIGHT)]   = 12
thrustersPins[thruster_order.index(ThrustersNames.T_LEFT)]    = 13
thrustersPins[thruster_order.index(ThrustersNames.SERVO)]     = 19
# Thrusters
thrusters = Thrusters(pi, thrustersPins, [2], 
                          [[0, 0],[0, 0],[0, 0]],
                          [[0, 0],[0, 0],[0, 0]])

## Init Timer
timer_interval = 1/300
timer = AsyncTimer(timer_interval, loop)

## Init control system
control_system = ControlSystem()
control_system.setThrustersCalibrationValues(thrusters_direction_corrections, thruster_order, trusters_values, 2)
control_system.setdt(timer_interval)

## Init IMU
hiwonder_reader = AsyncHiwonderReader(1/100, loop,'/dev/ttyUSB0', 38400)

## Init main server loop
control_system_server = ControlSystemServer(control_system=control_system,
                                            timer=timer,
                                            thrusters=thrusters,
                                            hiwonder_reader=hiwonder_reader)

## Init server task
udp_server_task =loop.create_datagram_endpoint(lambda: control_system_server, local_addr=("0.0.0.0", 6666))

## Init asyncio task
task = asyncio.gather(udp_server_task, return_exceptions=True)

pids_file_path = "PIDs.json"

if os.path.isfile(pids_file_path):
    with open(pids_file_path, "r", encoding="utf-8") as f:
        pids = json.load(f)
    print("PIDs values loaded")
else:
    pids = {
        "Roll":  {"kP": 5, "kI": 0, "kD": 0},
        "Pitch": {"kP": 5, "kI": 0, "kD": 0},
        "Yaw":   {"kP": 5, "kI": 0, "kD": 0},
        "Depth": {"kP": 200, "kI": 0, "kD": 0},
    }
if pids is not None:
    control_system.setPIDConstants(Axes.YAW, [pids["Yaw"]["kP"], pids["Yaw"]["kI"], pids["Yaw"]["kD"]])

# Start main loop
loop.run_until_complete(task)
try:
    loop.run_forever()
except KeyboardInterrupt:
    control_system_server.shutdown()
    loop.close()
    pi.stop()
    print("Shutdown")
except Exception as ex:
    print(ex)