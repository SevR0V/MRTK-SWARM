from enum import IntEnum
import numpy as np
from utils import constrain, PID, map_value

class Axes(IntEnum):
    FORWARD = 0  
    YAW     = 1

class ThrustersNames(IntEnum):
    T_LEFT    = 0
    T_RIGHT   = 1
    SERVO     = 2

class ControlSystem:
    def __init__(self):
        # Thrusters calibration values
        self.__thrustersDirCorr = [1, 1]
        self.__thrustersOrder = [ThrustersNames.T_LEFT, 
                                 ThrustersNames.T_RIGHT,
                                 ThrustersNames.SERVO]
        self.__trustersXValues = [-100, 100]
        self.__thrusterIncrement = 0.5
        # (forward,strafe,depth,roll,pitch,yaw)
        self.axesInputs   = [0, 0]
        self.__axesValues = [0, 0]        
        self.__stabs      = [0, 0]
        self.__PIDValues  = [0, 0]
        self.__PIDs = [None,
                       PID(10, 0, 0, 0, True)]
        self.__filters = [None, 
                          None]
        # (hor1,hor2,hor3,ver1,ver2,ver3)
        self.__thrustersOutputsSetpoints    = [0, 0, 0]
        self.__thrustersOutputs             = [0, 0, 0]
        # Operating period
        self.__dt = 1/500

    def __updateControl(self):
        # Update PIDs calculations
        self.__updatePID()
        # Calculate thrusters control values
        self.__calculateThrustAndAngle()
        # Calibrate values
        self.__thrustersCalibrate()
        # Make thrusters build up speed smoothly
        self.__smoothRPMBuildUp()

    def __updatePID(self):        
        if np.abs(self.axesInputs[Axes.YAW]) >= 1 or not self.__stabs[Axes.YAW] : 
            self.setPIDSetpoint(Axes.YAW, self.__axesValues[Axes.YAW])

        yawPID = self.__PIDs[Axes.YAW].update(self.__axesValues[Axes.YAW], self.__dt)

        self.__PIDValues[Axes.YAW] = constrain(yawPID, -100, 100)

    def __calculateThrustAndAngle(self):

        TL = self.axesInputs[Axes.FORWARD] - self.axesInputs[Axes.YAW]/2 + self.__PIDValues[Axes.YAW]
        TR = self.axesInputs[Axes.FORWARD] + self.axesInputs[Axes.YAW]/2 - self.__PIDValues[Axes.YAW]
        # print(self.__PIDValues[Axes.YAW])
        SR = self.axesInputs[Axes.YAW]

        self.__thrustersOutputsSetpoints[self.__thrustersOrder.index(ThrustersNames.T_LEFT)] = constrain(TL, -100, 100)
        self.__thrustersOutputsSetpoints[self.__thrustersOrder.index(ThrustersNames.T_RIGHT)] = constrain(TR, -100, 100)
        # self.__PIDs[Axes.YAW].setSetpoint()
        self.__thrustersOutputs[self.__thrustersOrder.index(ThrustersNames.SERVO)] = self.__PIDValues[Axes.YAW]

    def __thrustersCalibrate(self):
        if not (len(self.__thrustersOutputsSetpoints) == len(self.__thrustersDirCorr)):
            return None
        reThrusters = self.__thrustersOutputsSetpoints
        for i in range(len(self.__thrustersOutputsSetpoints)):
            reThrusters[i] = map_value(reThrusters[i], -100, 100, self.__trustersXValues[0], self.__trustersXValues[1]) * self.__thrustersDirCorr[i]
        self.__thrustersOutputsSetpoints = reThrusters
    
    def __smoothRPMBuildUp(self):
        for i in range(3):
            inc = self.__thrusterIncrement if self.__thrustersOutputsSetpoints[i] > 0 else 0-self.__thrusterIncrement
            self.__thrustersOutputs[i] += inc if abs(self.__thrustersOutputs[i]) < abs(self.__thrustersOutputsSetpoints[i]) else 0
            self.__thrustersOutputs[i] -= inc if abs(self.__thrustersOutputs[i]) > abs(self.__thrustersOutputsSetpoints[i]) else 0
            if (self.__thrustersOutputsSetpoints[i] > 0 and self.__thrustersOutputs[i] < 0) or (self.__thrustersOutputsSetpoints[i] < 0 and self.__thrustersOutputs[i] > 0):
                self.__thrustersOutputs[i] = 0
            if self.__thrustersOutputsSetpoints[i] == 0:
                self.__thrustersOutputs[i] = 0
            if abs(abs(self.__thrustersOutputs[i]) - abs(self.__thrustersOutputsSetpoints[i])) < self.__thrusterIncrement:
                self.__thrustersOutputs[i] = self.__thrustersOutputsSetpoints[i]
    
    # Setters
    def setPIDConstants(self, controlAxis: Axes, constants):
        if self.__PIDs[controlAxis] is not None:
            Kp, Ki, Kd = constants
            self.__PIDs[controlAxis].setConstants(Kp, Ki, Kd)

    def setPIDSetpoint(self, controlAxis: Axes, setpoint): 
        if self.__PIDs[controlAxis] is not None:       
            self.__PIDs[controlAxis].setSetpoint(setpoint)   

    def setAxesInputs(self, inputs):
        self.axesInputs = inputs

    def setAxisInput(self, controlAxis: Axes, input):
        self.axesInputs[controlAxis] = input

    def setAxesValues(self, inputs):
        self.__axesValues = inputs
        for i in range(6):
            if self.__filters[i] is not None: 
                self.__axesValues[i] = self.__filters[i].update(inputs[i])

    def setAxisValue(self, controlAxis: Axes, input):
        self.__axesValues[controlAxis] = input
        if self.__filters[controlAxis] is not None: 
            self.__axesValues[controlAxis] = self.__filters[controlAxis].update(input)

    def setStabilizations(self, inputs):
        self.__stabs = inputs

    def setStabilization(self, controlAxis: Axes, input):
        self.__stabs[controlAxis] = input

    def setdt(self, dt):
        self.__dt = dt

    def setThrustersCalibrationValues(self, thrustersDirCorr, thrustersOrder, trustersXValues, thrusterIncrement):
        self.__thrustersDirCorr = thrustersDirCorr
        self.__thrustersOrder = thrustersOrder
        self.__trustersXValues = trustersXValues
        self.__thrusterIncrement = thrusterIncrement  

    # Getters
    def getPIDSetpoint(self, controlAxis: Axes): 
        if self.__PIDs[controlAxis] is not None:       
            return self.__PIDs[controlAxis].setpoint
        return 0

    def getThrustersControls(self):
        self.__updateControl()
        return self.__thrustersOutputs

    def getThrusterControl(self, controlAxis: Axes):        
        self.__updateControl()
        return self.__thrustersOutputs[controlAxis]
    
    def getAxisValue(self, controlAxis: Axes):
        return self.__axesValues[controlAxis]
    
    def getAxesValues(self):
        return self.__axesValues
    