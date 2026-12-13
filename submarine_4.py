#################################################
# Submarine 4.0
# Created by: Brick Experiment Channel
# Hardware:
#    Raspberry Pi Zero 2 W
#    Honeywell SSCMANV030PA2A3 pressure sensor
#    SparkFun TFMini-S Micro laser distance sensor
#    Pololu 2130 DRV8833 motor drivers
#    Pololu 2123 S7V8F5 5V Voltage regulator
#    27MHz radio controller from a toy submarine
#    Lego EV3 Medium motor for syringe ballast tank
#    Lego PF Large motor for forward propeller
#    Lego PF Medium motor for turn propeller
#    
#################################################

#settings
SYRINGE_POS_MIN     = 3     #syringe ballast min pos [ml]
SYRINGE_POS_MAX     = 45    #syringe ballast max pos [ml]
SYRINGE_TACHO_COUNT = 19000 #tacho count from syringe min to max pos
SYRINGE_HYSTERESIS  = 360   #syringe+gearbox backlash/hysteresis [tacho counts]
SYRINGE_DEADBAND    = 0.5   #deadband to reduce motor wear [ml]
SYRINGE_NEUTRAL_POS = 30    #neutral buoyancy position [ml]
DEPTH_FILTER        = 0.90  #pressure sensor depth EMA filter ratio [0...1]
DISTANCE_FILTER     = 0.95  #laser distance EMA filter ratio [0...1]
KD_FILTER           = 0.95  #derivative EMA filter ratio [0...1]
MAX_DEPTH           = 4     #maximum limit for depth control [m]
MAX_DISTANCE        = 1     #maximum limit for laser distance [m]
KP                  = 30    #PID proportional factor
KI                  = 1     #PID integral factor
KD                  = 200   #PID derivative factor
SLEEP_TIME          = 20    #main loop sleep [ms]

#################################################

from time import sleep, perf_counter_ns
from datetime import datetime
import math
import signal
import smbus
import configparser
from serial import Serial
from gpiozero import DigitalInputDevice, DigitalOutputDevice, PWMOutputDevice, Button
from gpiozero import LoadAverage, CPUTemperature

#syringe control mode
MODE_DIRECT      = 0  #no PID (radio buttons control syringe directly)
MODE_PID         = 1  #PID over pressure sensor (buttons change target depth)
MODE_PID_LASER   = 2  #PID over laser sensor (buttons change target distance to sea floor)

controlMode = MODE_DIRECT
targetDepth = 0.10     #[m]
targetDistance = 0.10  #[m]

#read config file
configFile = open("submarine_4.ini", "r+")
config = configparser.ConfigParser()
config.read_file(configFile)
tachoCount = int(config['default']['tachoCount'])

storedTachoCount = tachoCount
def writeConfigFile():
    global configFile
    global config
    global tachoCount
    global storedTachoCount
    if tachoCount != storedTachoCount:
        storedTachoCount = tachoCount
        config['default'] = {}
        config['default']['tachoCount'] = str(tachoCount)
        configFile.seek(0)
        config.write(configFile)
        configFile.truncate()

#prepare pressure sensor
bus = smbus.SMBus(1)

def readPressureSensor():
    #read data
    PRESSURE_SENSOR_ADDR = 0x28
    data = bus.read_i2c_block_data(PRESSURE_SENSOR_ADDR, 0x00, 4)
    status = (data[0] & 0xC0) >> 6
    pressCounts = data[1] | ((data[0] & 0x3F) << 8)
    tempCounts = ((data[3] & 0xE0) >> 5) | (data[2] << 3)
    
    #pressure conversion
    P_MAX = 2  #[bar]
    P_MIN = 0  #[bar]
    O_MAX = 0.9 * pow(2,14)
    O_MIN = 0.1 * pow(2,14)
    pressure = (pressCounts - O_MIN) * (P_MAX - P_MIN) / (O_MAX - O_MIN) + P_MIN  #[bar]
    
    #temperature conversion
    T_MAX = 150  #[Celsius]
    T_MIN = -50  #[Celsius]
    T_COUNTS = pow(2,11) - 1
    temperature = tempCounts * (T_MAX - T_MIN) / T_COUNTS + T_MIN  #[Celsius]

    return pressure, temperature

#prepare laser distance sensor
serial = Serial("/dev/serial0", 115200, timeout=0.01)
serial.write([0x5A,0x05,0x05,0x06,0x6A])  #set unit to mm
serial.write([0x5A,0x06,0x03,0x64,0x00,0x39])  #set frame rate to 100 Hz
serial.write([0x5A,0x09,0x3B,0x00,0x00,0x00,0x00,0x00,0x62])  #set I/O mode to standard
sleep(0.1)
serial.reset_input_buffer()

def readLaserSensor():
    #skip old serial data
    FRAME_SIZE = 9
    while (serial.inWaiting() > FRAME_SIZE):
        serial.read()

    #read data
    data = serial.read(FRAME_SIZE)
    
    #parse data
    distance = float('nan')
    strength = float('nan')
    temperature = float('nan')
    if len(data) == FRAME_SIZE and data[0] == 0x59 and data[1] == 0x59:
        checksum = 0
        for i in range(0, FRAME_SIZE - 1):
            checksum = checksum + data[i]
        checksum = checksum & 0xFF
        if checksum == data[FRAME_SIZE - 1]:
            distance = data[2] | data[3] << 8  #[mm]
            strength = data[4] | data[5] << 8  #[0-65536]
            temperature = data[6] | data[7] << 8
            
            distance = distance / 1000   #[m]
            temperature = temperature / 8 - 256  #[C]
    
    #scale for water
    SPEED_IN_AIR = 299000  #[km/s]
    SPEED_IN_WATER = 225000  #[km/s]
    distance *= SPEED_IN_WATER / SPEED_IN_AIR
    
    return distance, strength, temperature

#prepare motor drivers
motorForward = PWMOutputDevice(22)
motorForward.frequency = 1000
motorBackward = PWMOutputDevice(27)
motorBackward.frequency = 1000
motorLeft = DigitalOutputDevice(17)
motorRight = DigitalOutputDevice(18)
motorDive = DigitalOutputDevice(13)
motorSurface = DigitalOutputDevice(12)

#prepare radio control
radioPower = DigitalOutputDevice(25)
buttonForward = Button(24, hold_time=1.0)
buttonBackward = Button(23, hold_time=1.0)
buttonLeft = Button(9)
buttonRight = Button(10)
buttonDive = Button(11, bounce_time=None, hold_time=1.0, hold_repeat=True)
buttonSurface = Button(8, bounce_time=None, hold_time=1.0, hold_repeat=True)

def changeTargetDepth(value):
    global controlMode
    global targetDepth
    global targetDistance
    if controlMode == MODE_PID:
        targetDepth += value
        if targetDepth < 0:
            targetDepth = 0
        if targetDepth > MAX_DEPTH:
            targetDepth = MAX_DEPTH
        print("targetDepth=%.0f cm" % (targetDepth*100))
    elif controlMode == MODE_PID_LASER:
        targetDistance -= value
        if targetDistance < 0.1:
            targetDistance = 0.1
        if targetDistance > MAX_DISTANCE:
            targetDistance = MAX_DISTANCE
        print("targetDistance=%.0f cm" % (targetDistance*100))
def buttonDive_pressed():
    changeTargetDepth(0.1)
def buttonDive_held():
    changeTargetDepth(0.5)
def buttonSurface_pressed():
    changeTargetDepth(-0.1)
def buttonSurface_held():
    changeTargetDepth(-0.5)
def buttonForward_pressed():
    motorForward.value = 0.6
def buttonForward_held():
    motorForward.value = 1
def buttonForward_released():
    motorForward.value = 0
def buttonBackward_pressed():
    motorBackward.value = 0.6
def buttonBackward_held():
    motorBackward.value = 1
def buttonBackward_released():
    motorBackward.value = 0
def buttonLeft_pressed():
    motorLeft.value = 1
def buttonLeft_released():
    motorLeft.value = 0
def buttonRight_pressed():
    motorRight.value = 1
def buttonRight_released():
    motorRight.value = 0

buttonForward.when_pressed   = buttonForward_pressed
buttonForward.when_held      = buttonForward_held
buttonForward.when_released  = buttonForward_released
buttonBackward.when_pressed  = buttonBackward_pressed
buttonBackward.when_held     = buttonBackward_held
buttonBackward.when_released = buttonBackward_released
buttonLeft.when_pressed      = buttonLeft_pressed
buttonLeft.when_released     = buttonLeft_released
buttonRight.when_pressed     = buttonRight_pressed
buttonRight.when_released    = buttonRight_released
buttonDive.when_pressed      = buttonDive_pressed
buttonDive.when_held         = buttonDive_held
buttonSurface.when_pressed   = buttonSurface_pressed
buttonSurface.when_held      = buttonSurface_held

#prepare tachometers
tachoPower = DigitalOutputDevice(20)
tachoA = DigitalInputDevice(16)
tachoB = DigitalInputDevice(19)

tachoAValue = tachoA.value
tachoBValue = tachoB.value
def tachoA_rising():
    global tachoCount
    global tachoAValue
    global tachoBValue
    tachoAValue = 1
    if tachoBValue == 0:
        #A in rising edge and B in low value
        #  => direction is clockwise (shaft end perspective)
        tachoCount += 1
    else:
        tachoCount -= 1
def tachoA_falling():
    global tachoAValue
    tachoAValue = 0
def tachoB_rising():
    global tachoCount
    global tachoAValue
    global tachoBValue
    tachoBValue = 1
    if tachoAValue == 0:
        tachoCount -= 1
    else:
        tachoCount += 1
def tachoB_falling():
    global tachoBValue
    tachoBValue = 0

tachoA.when_activated   = tachoA_rising
tachoA.when_deactivated = tachoA_falling
tachoB.when_activated   = tachoB_rising
tachoB.when_deactivated = tachoB_falling

tachoPower.value = 1

#exit program when Ctrl-C is pressed
exitRequested = False
def sigintHandler(sig, frame):
    print("Ctrl-C pressed, exit program")
    global exitRequested
    exitRequested = True
signal.signal(signal.SIGINT, sigintHandler)
signal.signal(signal.SIGTERM, sigintHandler)

def sign(x):
    if x > 0: return 1
    elif x < 0: return -1
    else: return 0

print("program started")
sleep(0.1)

startTime = perf_counter_ns()
prevLoopTime = perf_counter_ns()
prevModeButtonTime = perf_counter_ns()
prevRadioResetTime = perf_counter_ns()
prevTaskTime = perf_counter_ns()
prevLogTime = perf_counter_ns()
prevPrintTime = perf_counter_ns()
trueTachoCount = 0
depthZeroPoint = float('nan')
depthFiltered = 0
laserDistanceValidTime = 0
laserDistanceFiltered = 0
modeButtonStep = 0
error = 0
integral = 0
derivative = 0
PIDoutput = 0
prevError = float('nan')
prevDerivative = 0
syringeTargetPos = 0
deadbandDir = 0
cpuTemp = float('nan')
logFile = None
logData = []
loopCount = 0

while not exitRequested:
    timeDelta = (perf_counter_ns() - prevLoopTime) / 1e9  #[sec]
    prevLoopTime = perf_counter_ns()
    secondsSinceStart = (perf_counter_ns() - startTime) / 1e9
    
    #calculate syringe position
    if tachoCount > trueTachoCount:
        trueTachoCount = tachoCount
    elif tachoCount < trueTachoCount - SYRINGE_HYSTERESIS:
        trueTachoCount = tachoCount + SYRINGE_HYSTERESIS
    syringePos = SYRINGE_POS_MIN + SYRINGE_POS_MAX * \
                 trueTachoCount / SYRINGE_TACHO_COUNT  #[ml]
    
    #read pressure sensor
    pressure, pressureSensorTemp = readPressureSensor()
    
    #calculate depth
    GRAVITY = 9.80665  #[m/s2]
    WATER_DENSITY = 998  #fresh water at 20 Celsius [kg/m3]
    pressurePa = pressure * 100000  #[Pa]
    depth = pressurePa / (GRAVITY * WATER_DENSITY)  #[m]
    
    #adjust for depth zero point
    if math.isnan(depthZeroPoint): depthZeroPoint = depth
    if syringePos <= 0:
        #when syringe is empty, assume we are in surface and start adjusting
        depthZeroPoint = 0.01 * depth + 0.99 * depthZeroPoint
    depth -= depthZeroPoint
    
    #filter depth (exponential moving average)
    depthFiltered = (1 - DEPTH_FILTER) * depth + DEPTH_FILTER * depthFiltered
    
    #read laser sensor
    laserDistance, laserStrength, laserTemp = readLaserSensor()
    
    #fix laser data for close distance (when sensor says 0.05m it is actually 0.10m)
    laserDistanceFixed = laserDistance
    if laserDistanceFixed < 0.25:
        laserDistanceFixed += 0.5 * (0.25 - laserDistanceFixed) * \
                              math.sqrt(laserDistanceFixed / 0.25)
    
    #omit unreliable laser data
    if laserStrength < 300 or laserDistance > 10:
        laserDistanceFixed = float('nan')
        if (perf_counter_ns() - laserDistanceValidTime) / 1e9 >= 1.0:
            laserDistanceFiltered = float('nan')
    else:
        if math.isnan(laserDistanceFiltered):
            laserDistanceFiltered = laserDistanceFixed
        laserDistanceValidTime = perf_counter_ns()
    
    #filter laser distance (exponential moving average)
    if not math.isnan(laserDistanceFixed):
        laserDistanceFiltered = (1 - DISTANCE_FILTER) * laserDistanceFixed + \
                                DISTANCE_FILTER * laserDistanceFiltered

    #calculate syringe neutral position
    #  hull compression compensation (15 ml at 100 cm depth)
    syringeNeutralPos = SYRINGE_NEUTRAL_POS
    if depthFiltered > 1:
        syringeNeutralPos -= 15
    elif depthFiltered > 0:
        syringeNeutralPos -= math.sqrt(depthFiltered) * 15 / 1

    #change depth control mode
    #  triggered by button sequences
    #    MODE_DIRECT    = Surface-Dive-Surface
    #    MODE_PID       = Surface-Dive-Right
    #    MODE_PID_LASER = Surface-Dive-Left
    changeMode = False
    if buttonSurface.value == 1:
        if modeButtonStep == 0:
            prevModeButtonTime = perf_counter_ns()
            modeButtonStep = 1
        if modeButtonStep == 2:
            modeButtonStep = 3
            controlMode = MODE_DIRECT
            print("MODE_DIRECT")
    if buttonDive.value == 1:
        if modeButtonStep == 1:
            modeButtonStep = 2
    if buttonRight.value == 1:
        if modeButtonStep == 2:
            modeButtonStep = 3
            controlMode = MODE_PID
            print("MODE_PID")
    if buttonLeft.value == 1:
        if modeButtonStep == 2:
            modeButtonStep = 3
            controlMode = MODE_PID_LASER
            print("MODE_PID_LASER")
    if modeButtonStep != 0 and (perf_counter_ns() - prevModeButtonTime) / 1e9 >= 1.5:
        modeButtonStep = 0

    #control syringe motor
    syringeMotorCtrl = 0
    if controlMode == MODE_DIRECT:
        if buttonDive.value == 1: syringeMotorCtrl = 100
        elif buttonSurface.value == 1: syringeMotorCtrl = -100
    
    elif controlMode == MODE_PID:
        if targetDepth <= 0:
            #go to surface
            if syringePos > 0:
                syringeMotorCtrl = -100
            else:
                syringeMotorCtrl = 0
        else:
            #PID controller
            error = targetDepth - depthFiltered
            integral += error * timeDelta
            if math.isnan(prevError) or buttonDive.value == 1 or buttonSurface.value == 1:
                prevError = error
            derivative = (error - prevError) / timeDelta
            derivative = (1 - KD_FILTER) * derivative + KD_FILTER * prevDerivative
            PIDoutput = KP * error + KI * integral + KD * derivative
            prevError = error
            prevDerivative = derivative
            
            #move syringe to the target position
            syringeTargetPos = syringeNeutralPos + PIDoutput  #[ml]
            syringeMotorCtrl = syringeTargetPos - syringePos
    
    elif controlMode == MODE_PID_LASER:
        if depthFiltered >= MAX_DEPTH:
            #limit to max depth
            syringeMotorCtrl = -100
        
        elif math.isnan(laserDistanceFixed):
            #bottom too far for laser -> increase depth
            syringeMotorCtrl = 100
            
        else:
            #PID controller
            error = laserDistanceFiltered - targetDistance
            integral += error * timeDelta
            if math.isnan(prevError) or buttonDive.value == 1 or buttonSurface.value == 1:
                prevError = error
            derivative = (error - prevError) / timeDelta
            derivative = (1 - KD_FILTER) * derivative + KD_FILTER * prevDerivative
            PIDoutput = KP * error + KI * integral + KD * derivative
            prevError = error
            prevDerivative = derivative
            
            #move syringe to the target position
            syringeTargetPos = syringeNeutralPos + PIDoutput  #[ml]
            syringeMotorCtrl = syringeTargetPos - syringePos
    
    #syringe deadband limitation
    if abs(syringeMotorCtrl) > SYRINGE_DEADBAND:
        deadbandDir = sign(syringeMotorCtrl)
    if sign(syringeMotorCtrl) != sign(deadbandDir):
        deadbandDir = 0
    if deadbandDir == 0:
        syringeMotorCtrl = 0
    
    #syringe range limitation
    if syringePos <= SYRINGE_POS_MIN and syringeMotorCtrl < 0:
        syringeMotorCtrl = 0
    if syringePos >= SYRINGE_POS_MAX and syringeMotorCtrl > 0:
        syringeMotorCtrl = 0

    #drive syringe motor
    motorDive.value = (syringeMotorCtrl > 0)
    motorSurface.value = (syringeMotorCtrl < 0)
    
    #radio controller fix
    #  the radio board has an auto-surface safety feature
    #  after 10 secs of silence it will force the surface button on
    #  to fix it, we will quickly power off and on the radio every 9 secs
    if (buttonDive.value == 1 or buttonForward.value == 1 or
       buttonBackward.value == 1 or buttonLeft.value == 1 or buttonRight.value == 1):
        prevRadioResetTime = perf_counter_ns()
    secsSinceRadioReset = (perf_counter_ns() - prevRadioResetTime) / 1e9
    if secsSinceRadioReset > 9:
        radioPower.value = 0
        prevRadioResetTime = perf_counter_ns()
    else:
        radioPower.value = 1
    
    #low frequency tasks
    if (perf_counter_ns() - prevTaskTime) / 1e9 >= 1.0:
        prevTaskTime = perf_counter_ns()
        
        #get info from raspberry
        cpuTemp = CPUTemperature().temperature
        
        #write config file
        writeConfigFile()
    
    #debug data
    motorsState = (motorForward.value > 0) | (motorBackward.value > 0) << 1 | \
                  motorLeft.value << 2 | motorRight.value << 3 | \
                  motorDive.value << 4 | motorSurface.value << 5
    buttonsState = buttonForward.value | buttonBackward.value << 1 | \
                   buttonLeft.value << 2 | buttonRight.value << 3 | \
                   buttonDive.value << 4 | buttonSurface.value << 5
    
    #log data for post analysis
    logLine = [secondsSinceStart, pressure, depth, depthZeroPoint,
               depthFiltered, targetDepth, laserDistance,
               laserStrength, laserDistanceFiltered, targetDistance,
               tachoCount, trueTachoCount,
               syringePos, syringeTargetPos, syringeNeutralPos, 
               error, integral, derivative, PIDoutput, syringeMotorCtrl,
               controlMode, motorsState, buttonsState, radioPower.value,
               pressureSensorTemp, laserTemp, cpuTemp]
    logData.append([])
    for value in logLine:
        strValue = None
        if type(value) == float: strValue = str('%.5g' % value)
        else: strValue = str(value)
        logData[-1].append(strValue)
    
    #write log data to file
    if (perf_counter_ns() - prevLogTime) / 1e9 >= 1.0:
        prevLogTime = perf_counter_ns()
        if logFile == None:
            filename = "datalog_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".dat"
            logFile = open(filename, "w")
            logHeader = [["# Submarine 4.0 log"]]
            logHeader += [["# SETTINGS:","SYRINGE_POS_MIN",SYRINGE_POS_MIN,
                           "SYRINGE_POS_MAX",SYRINGE_POS_MAX,
                           "SYRINGE_TACHO_COUNT",SYRINGE_TACHO_COUNT,
                           "SYRINGE_HYSTERESIS",SYRINGE_HYSTERESIS,
                           "SYRINGE_DEADBAND",SYRINGE_DEADBAND,
                           "SYRINGE_NEUTRAL_POS",SYRINGE_NEUTRAL_POS,
                           "DEPTH_FILTER",DEPTH_FILTER,
                           "DISTANCE_FILTER",DISTANCE_FILTER,
                           "KD_FILTER",KD_FILTER,
                           "MAX_DEPTH",MAX_DEPTH,
                           "MAX_DISTANCE",MAX_DISTANCE,
                           "KP",KP,"KI",KI,"KD",KD,
                           "SLEEP_TIME",SLEEP_TIME]]
            logHeader += [["#"]]
            logHeader += [["secondsSinceStart","pressure","depth","depthZeroPoint",
                           "depthFiltered","targetDepth","laserDistance",
                           "laserStrength","laserDistanceFiltered","targetDistance",
                           "tachoCount","trueTachoCount",
                           "syringePos","syringeTargetPos","syringeNeutralPos",
                           "error","integral","derivative","PIDoutput","syringeMotorCtrl",
                           "controlMode","motorsState","buttonsState","radioPower",
                           "pressureSensorTemp","laserTemp","cpuTemp"]]
            logData = logHeader + logData
        for logLine in logData:
            for value in logLine:
                logFile.write(str(value) + ' ')
            logFile.write('\n')
        logFile.flush()
        logData.clear()
    
    #debug print
    if (perf_counter_ns() - prevPrintTime) / 1e9 >= 1.0:
        secondsSinceLastPrint = (perf_counter_ns() - prevPrintTime) / 1e9
        prevPrintTime = perf_counter_ns()
        loopInterval = secondsSinceLastPrint / loopCount * 1000
        loopCount = 0
        print("mode %.0f, depth %.1f, laser %.1f, tacho %.0f, syPos %.1f, loop %.1f"
              % (controlMode, depthFiltered*100, laserDistanceFiltered*100,
                 tachoCount, syringePos, loopInterval))
    
    sleep(SLEEP_TIME / 1000)
    loopCount += 1

#stop motors and power down components
motorForward.value = 0
motorBackward.value = 0
motorLeft.value = 0
motorRight.value = 0
motorDive.value = 0
motorSurface.value = 0
radioPower.value = 0
tachoPower.value = 0

writeConfigFile()
print("storedTachoCount=%i, syringePos=%.1f" % (storedTachoCount, syringePos))

print("program ended")
