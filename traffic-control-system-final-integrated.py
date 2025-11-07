# This program is developed for traffic light control system.
# The system consists of 5 subsystems: Approach Height Detection, 
# Tunnel Ave Control, Over-height Exit, Tunnel Height Detection and Failure Alert.
# In this file, the code only includes Subsystem 1 - 4. 

# Created by: Lim Sweet Ann
# Last modified date: 22/05/2025 12:51 am
# Version: 4.3
 

# import library needed
import time
from pymata4 import pymata4

# initialize board
board = pymata4.Pymata4()


# --- Parameters ---

# The ultrasonic sensor is placed at height 5m from the ground
# The maximum height of vehicle is 4m
# Using scale 1:20:
#    - Maximum vehicle height (4m) → 20cm
#    - Sensor height from ground (5m) → 25cm
# Thus, the minimum acceptable distance between top of vehicle and ultrasonic sensor is 5cm (25cm - 20cm = 5cm)
minDistance = 5

# Light sensor (LDR) threshold to detect daytime/night
ldrThreshold = 800

# Flags for sequence states of each subsystem
sub1SequenceRunning = False
sub2SequenceRunning = False
sub3SequenceRunning = False
sub4SequenceRunning = False

us3VehiclePassed = False
us3VehiclePassing =False

us2Detected = False

# --- Pins used ---
buttonPin = 5   # analog pin A5
ldrPin = 0  # analog pin A0

# Pins for shift register
serPin = 2
rclkPin = 3
srclkPin = 4

# Ultrasonic sensor pins
us1TriggerPin = 5
us1EchoPin = 6

us2TriggerPin = 7
us2EchoPin = 8

us3TriggerPin = 9
us3EchoPin = 10

# Dictionary for all digital output states
pins= {
    'tl3Green': 0,
    'tl3Red': 0,
    'wl2': 0,
    'fl': 0,
    'tl5Green': 0,
    'tl5Yellow': 0,
    'tl5Red': 0,
    'tl4Green': 0,
    'tl4Yellow': 0,
    'tl4Red': 0,
    'pl1Green': 0,
    'pl1Red': 0,
    'wl1': 0,
    'tl2Green': 0,
    'tl2Yellow': 0,
    'tl2Red': 0,
    'tl1Green': 0,
    'tl1Yellow': 0,
    'tl1Red': 0,
    'pa1': 0,
    'pl1Flashing': 0,
    'tl5Flashing': 0,
    'pa1HighFreq': 0,
    'q24':0
}

# --- Pin Mode Setup ---
board.set_pin_mode_digital_output(serPin)
board.set_pin_mode_digital_output(rclkPin)
board.set_pin_mode_digital_output(srclkPin)

board.set_pin_mode_sonar(us1TriggerPin, us1EchoPin, timeout=200000)
board.set_pin_mode_sonar(us2TriggerPin, us2EchoPin, timeout=200000)
board.set_pin_mode_sonar(us3TriggerPin, us3EchoPin, timeout=200000)

board.set_pin_mode_analog_input(ldrPin)

board.set_pin_mode_analog_input(buttonPin)

# Wait for the setup
time.sleep(1)
print("Done setting up...")
print("CTRL+C to end program")


def get_average_height(triggerPin):
    """
    Get average distance reading from an ultrasonic sensor over 5 samples.
        Parameters:
            triggerPin (int): The trigger pin of the ultrasonic sensor.

        Returns:
            float: The average distance reading from the sensor in centimeters.
    """
    totalDetectedHeight = 0
    for i in range(5):
        reading = board.sonar_read(triggerPin)[0]
        if reading:  
            totalDetectedHeight += reading
        time.sleep(0.05)
    return totalDetectedHeight / 5

def update_diodes(newState):
    """
    Used to update the internal state of all LED.
        Parameters:
            newState (dict): A dictionary with pin names as keys and desired states (0 or 1) as values.

        Returns:
            function has no return
    """
    for key in pins:  
        if key in newState:  
            if newState[key]: 
                pins[key] = 1
            else:
                pins[key] = 0

def get_bit_list():
    """
    Convert diode dictionary to list of bits according to the specific shift register bit order.
        Parameters:
            function has no parameter

        Returns:
            bitSeq (list): A list of 0s and 1s representing the diode states.
    """ 
    bitOrder = ['tl3Green','tl3Red','wl2','fl','tl5Green','tl5Yellow','tl5Red','tl4Green',
                'tl4Yellow','tl4Red', 'pl1Green','pl1Red','wl1','tl2Green','tl2Yellow','tl2Red', 
                'tl1Green', 'tl1Yellow', 'tl1Red', 'pa1', 'pl1Flashing', 'tl5Flashing', 'pa1HighFreq', 'q24']
    bitSeq = []
    for seq in bitOrder:
         bitSeq.append(pins[seq])
    return bitSeq

def shift_out(bitList):
    """
    Used to send the bit sequence to the shift register.
        Parameters:
            bitList (list): A list of 0s and 1s representing the output state of each LED.

        Returns:
            function has no return
    """
    for bit in bitList:
        board.digital_write(serPin, bit)
        board.digital_write(srclkPin, 1)
        board.digital_write(srclkPin, 0)
    board.digital_write(rclkPin, 1)
    board.digital_write(rclkPin, 0)

def display():
    """
    Shift out current diode states to the register.
        Parameters:
            function has no parameter

        Returns:
            function has no return
    """
    shift_out(get_bit_list())

# --- Main Program ---
try:
    # Set system to default state
    update_diodes({'tl3Green': 1,'tl3Red': 0,'wl2': 0,'fl': 0,'tl5Green': 0,'tl5Yellow': 0,'tl5Red': 1,'tl4Green': 1, # 3nd shift register from H to A
                        'tl4Yellow': 0, 'tl4Red': 0, 'pl1Green': 0,'pl1Red': 1, 'wl1': 0,'tl2Green': 1,'tl2Yellow': 0,'tl2Red': 0,
                        'tl1Green': 1,'tl1Yellow': 0, 'tl1Red': 0,'pa1': 0, 'pl1Flashing': 0, 'tl5Flashing': 0, 'pa1HighFreq': 0, 'q24':0})
    display()
    
    while True:
        # Read sensor values and button state
        us1DetectedHeight = get_average_height(us1TriggerPin)
        us2DetectedHeight = get_average_height(us2TriggerPin)
        us3DetectedHeight = get_average_height(us3TriggerPin)

        btn = board.analog_read(buttonPin)[0]

        # --- Subsystem 2: Tunnel Ave Control Subsystem ---
        if btn < 500 and sub2SequenceRunning == False:
            print("\nPedestrian button pressed")
            sub2TrafficStartTime = time.time()
            sub2SequenceRunning = True

        if sub2SequenceRunning:
            sub2TrafficTimer = time.time() - sub2TrafficStartTime  
            # 2s to 4s: TL4 → Yellow
            if 4 >= sub2TrafficTimer >= 2:
                update_diodes({'tl4Green': 0, 'tl4Yellow': 1})
                display()

            # 4s to 7s: TL4 → Red, PL1 → Green
            if 7 >= sub2TrafficTimer >= 4:
                update_diodes({'tl4Red': 1, 'tl4Yellow': 0, 'pl1Red': 0, 'pl1Green': 1})
                display()

            # 7s to 9s: PL1 → Flashing Red
            if 9 >= sub2TrafficTimer > 7:
                update_diodes({'pl1Green': 0, 'pl1Flashing': 1})
                display()
            
            # 9s to 39s: TL4 → Green, PL1 → Red
            if 39 >= sub2TrafficTimer > 9:
                update_diodes({'pl1Red': 1, 'pl1Flashing': 0, 'pl1Green': 0})
                display()
                
                if sub3SequenceRunning == False:
                    update_diodes({'tl4Red': 0, 'tl4Green': 1})
                    display()
                    
                if btn < 500:
                    print("\nPush button pressed but 30s cooldown active")
                    print(f"Please wait {39-sub2TrafficTimer:.0f} seconds")
            
            if sub2TrafficTimer >= 39:
                sub2SequenceRunning = False


        # --- Subsystem 1: Approach Height Detection Subsystem ---
        if us1DetectedHeight >= 0 and us1DetectedHeight < minDistance and sub1SequenceRunning == False:
            print("\nAlert! Overheight vehicle detected at US1")
            print(f"Detected height of vehicle: {(25 - us1DetectedHeight) * 20 / 100}m")
            currentDateTime = time.strftime("%d-%m-%Y %H:%M:%S", time.localtime())
            print(f"Date/Time of detection(DD-MM-YYYY HH:MM:SS): {currentDateTime}")

            sub1SequenceRunning = True
            sub1TrafficStartTime = time.time()

        if sub1SequenceRunning and sub4SequenceRunning == False:
            sub1TrafficTimer = time.time() - sub1TrafficStartTime  

            # 0s to 1s: TL1 → Yellow
            if 1 >= sub1TrafficTimer >= 0:
                update_diodes({'wl1': 1, 'tl1Green': 0, 'tl1Yellow': 1, 'pa1': 1})
                display()

            # 1s to 31s: TL1 → Red
            if 31 >= sub1TrafficTimer > 1:
                update_diodes({'tl1Yellow': 0, 'tl1Red': 1, 'tl1Green': 0})
                display()

            # 1s to 2s: TL2 → Yellow (1s after TL1 yellow starts)
            if 2 >= sub1TrafficTimer >= 1:
                update_diodes({'tl2Green': 0, 'tl2Yellow': 1, 'tl2Red': 0})
                display()

            # 2s to 33s: TL2 → Red
            if 33 >= sub1TrafficTimer > 2:
                update_diodes({'tl2Yellow': 0, 'tl2Red': 1, 'pa1': 1, 'tl2Green': 0})
                display()

            if sub1TrafficTimer > 33 and sub4SequenceRunning == False and sub3SequenceRunning == False:
                update_diodes({'pa1': 0, 'pa1HighFreq': 1})
                display()

            if us1DetectedHeight >= 0 and us1DetectedHeight >= minDistance and us3VehiclePassed == True:
                update_diodes({'tl1Red': 0, 'tl1Green': 1, 'tl1Yellow': 0, 'tl2Red': 0, 'tl2Green': 1, 'tl2Yellow': 0, 'wl1': 0, 'pa1': 0, 'pa1HighFreq': 0})
                display()
                sub1SequenceRunning = False
                us3VehiclePassed = False


        # --- Subsystem 3: Over-height Exit Subsystem ---
        if us3DetectedHeight >= 0 and us3DetectedHeight < minDistance and sub3SequenceRunning == False:
            print("\nAlert! Overheight vehicle detected at US3")
            print(f"Detected height of vehicle: {(25 - us3DetectedHeight) * 20 / 100}m")
            sub3SequenceRunning = True
            us3VehiclePassing = True
            sub3TrafficStartTime = time.time()

        if sub3SequenceRunning:
            sub3TrafficTimer = time.time() - sub3TrafficStartTime  

            ldrValue = board.analog_read(ldrPin)[0]

            # 3.I1 (TL5 turns yellow, TL4 Trigger)
            if 2 >= sub3TrafficTimer >= 0 :
                btn = board.analog_read(buttonPin)[0]
                if btn < 500:
                    sub2SequenceRunning = True
                    sub2TrafficStartTime = time.time() - 3
                    print("\nPedestrian button pressed")
                update_diodes({'tl5Red': 0, 'tl5Yellow': 1, 'tl5Green': 0, 'tl4Green': 0, 'tl4Yellow': 1, 'tl4Red': 0})
                display()
                    
            # turn on FL1 & FL2 if night
            if ldrValue > ldrThreshold:
                update_diodes({'fl': 1})
                display()
            
            # 2s to 7s: TL5 → Green, TL4 → Red
            if 7 >= sub3TrafficTimer >= 2 :
                update_diodes({'tl5Yellow': 0, 'tl5Green': 1, 'tl5Red': 0, 'tl4Yellow': 0, 'tl4Red': 1, 'tl4Green': 0})
                display()
            
            # after 7s: TL4 → Green, PL1 → Red, TL5 → Flashing Green / Red
            if sub3TrafficTimer >= 7:
                update_diodes({'tl4Red': 0, 'tl4Green': 1}) 
                display()

            if us3DetectedHeight >= 0 and us3DetectedHeight < minDistance:
                if sub3TrafficTimer >= 7:
                    update_diodes({'tl5Green': 0, 'tl5Flashing': 1})
                    display()

            if us3DetectedHeight >= 0 and us3DetectedHeight >= minDistance:
                us3VehiclePassed = True
                if sub3TrafficTimer >= 7:        
                    update_diodes({'tl5Green': 0, 'tl5Red': 1, 'fl': 0, 'tl5Flashing': 0})
                    display()
                    sub3SequenceRunning = False



        # --- Subsystem 4: Tunnel Height Detection Subsystem ---
        if us2DetectedHeight >= 0 and us2DetectedHeight < minDistance and sub4SequenceRunning == False and us2Detected == False:
            print("\nAlert! Overheight vehicle detected at US2")
            print(f"Detected height of vehicle: {(25 - us2DetectedHeight) * 20 / 100}m")
            sub4SequenceRunning = True
            us2Detected = True
            update_diodes({'wl2': 1, 'tl3Green': 0, 'tl3Red': 1, 'tl1Red': 1, 'tl1Green':0, 'tl1Yellow': 0, 'tl2Red':1, 'tl2Green':0, 'tl2Yellow':0, 'wl1':1, 'tl4Red': 1, 'tl4Green': 0, 'tl4Yellow': 0, 'pa1': 1})
            display()
            

        # Once in “red,” wait until the vehicle clears 
        if sub4SequenceRunning and us1DetectedHeight >= minDistance and us2DetectedHeight >= minDistance and us3VehiclePassing == True and us2Detected == False:
            # Vehicle cleared → TL3 back to green, WL2 off
            update_diodes({'wl2': 0, 'tl3Red': 0, 'tl3Green': 1, 'tl1Red': 0, 'tl1Green':1, 'tl1Yellow': 0,'tl2Red':0, 'tl2Green':1, 'tl2Yellow':0, 'wl1':0, 'tl4Red': 0, 'tl4Green': 1, 'tl4Yellow': 0, 'pa1': 0,
                           'tl5Red': 1, 'tl5Yellow': 0, 'tl5Green': 0, 'tl5Flashing': 0})
            display()
            sub4SequenceRunning = False
            sub1SequenceRunning = False
            us3VehiclePassing = False        

        if sub4SequenceRunning and us2DetectedHeight >= minDistance:
            update_diodes({'wl1': 0, 'pa1': 0})
            display()
            us2Detected = False

        # If nothing detected, will back to default state            
        if sub1SequenceRunning == False and sub2SequenceRunning == False and sub3SequenceRunning == False and sub4SequenceRunning == False:
            update_diodes({'tl3Green': 1,'tl3Red': 0,'wl2': 0,'fl': 0,'tl5Green': 0,'tl5Yellow': 0,'tl5Red': 1,'tl4Green': 1, # 3nd shift register from H to A
                            'tl4Yellow': 0, 'tl4Red': 0, 'pl1Green': 0,'pl1Red': 1, 'wl1': 0,'tl2Green': 1,'tl2Yellow': 0,'tl2Red': 0,
                            'tl1Green': 1,'tl1Yellow': 0, 'tl1Red': 0,'pa1': 0, 'pl1Flashing': 0, 'tl5Flashing': 0, 'pa1HighFreq': 0, 'q24':0})
            display()
            
        time.sleep(0.01)

except KeyboardInterrupt:
    print("Program exiting")
    update_diodes({'tl3Green': 0,'tl3Red': 0,'wl2': 0,'fl': 0,'tl5Green': 0,'tl5Yellow': 0,'tl5Red': 0,'tl4Green': 0, # 3nd shift register from H to A
                    'tl4Yellow': 0, 'tl4Red': 0, 'pl1Green': 0,'pl1Red': 0, 'wl1': 0,'tl2Green': 0,'tl2Yellow': 0,'tl2Red': 0,
                    'tl1Green': 0,'tl1Yellow': 0, 'tl1Red': 0,'pa1': 0, 'pl1Flashing': 0, 'tl5Flashing': 0, 'pa1HighFreq': 0, 'q24':0})
    display()
    time.sleep(0.1)
    board.shutdown()