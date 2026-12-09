"""
Blinks LED in blue of all connected HerkuleX servos.
"""

import pyherkulex as hx
import serial as s
import time
serie = s.Serial("/dev/serial0",115200)
servo = hx.Servo(0xFD,serie)
servo.reboot()

#paramètres de départ, avec des butées très proche du centre
angle_mot_centre = 495   
angle_mot_max = 565 #droite 
angle_mot_min = 425 #gauche

angle_degre_max = +18 #vers la gauche
angle_degre=0

def set_direction_degre(angle_degre) :
    global angle_mot_centre
    global angle_mot_max
    global angle_mot_min
    #print("angle_degre",angle_degre)
    if angle_degre < 0 :
        angle = angle_mot_centre - angle_degre * (angle_mot_max - angle_mot_centre) / angle_degre_max
    if angle_degre >= 0 :
        angle = angle_mot_centre - angle_degre * (angle_mot_centre - angle_mot_min) / angle_degre_max
    if angle > angle_mot_max : 
        angle = angle_mot_max
    if angle < angle_mot_min :
        angle = angle_mot_min
    #print("angle_mot",angle)
    servo.control_position(angle, 0.0, led = hx.LED_GREEN )

servo.led = hx.LED_BLUE
time.sleep(0.2)
servo.led = hx.LED_OFF
time.sleep(0.2)

# Check first if there is any error status
if servo.status[0]:
    # Print status and raise an exception
    servo.print_status()
    raise Exception('Please check your HerkuleX servo error status.')

# Print initial position (in step)
print('position actuelle du servo : ', servo.position)
print('angle actuel du servo : ', servo.angle)

# Enable control mode before sending control instructions
servo.mode = hx.MODE_CONTROL

# Wait for control instruction to be completed
time.sleep(0.1)

# Go back to initial position
# to be reached in an operating goal time of 1.5 second
# and light LED in green
set_direction_degre(0.0)

# Switch off LED of servo 1
servo.led = hx.LED_OFF

print("réglage des butées, Q pour quitter")
print("valeur numérique pour tester un angle de direction")
print("+ et - pour régler la valeur centrale")
print("g pour diminuer la butée gauche et G pour l'augmenter")
print("d pour diminuer la butée droite et D pour l'augmenter")

while True :
    a = input("angle, +, -, g, G, d, D ?")
    try :
        angle_degre=int(a)
        print("a = ",a)
        set_direction_degre(angle_degre)
    except :
        if a == '+' :
            angle_mot_centre += 5
            print("nouvel angle centre : " + str(angle_mot_centre))
            set_direction_degre(0)
        elif a == '-' :
            angle_mot_centre -= 5
            print("nouvel angle centre : " + str(angle_mot_centre))
            set_direction_degre(0)       
        elif a == "g" :
            angle_mot_min += 5
            print("nouvelle butée gauche : " + str(angle_mot_min))
            set_direction_degre(18)
        elif a == "G" :
            angle_mot_min -= 5
            print("nouvelle butée gauche : " + str(angle_mot_min))
            set_direction_degre(18)
        elif a == "d" :
            angle_mot_max -= 5
            print("nouvelle butée droite : " + str(angle_mot_max))
            set_direction_degre(-18)
        elif a == "D" :
            angle_mot_max += 5
            print("nouvelle butée droite : " + str(angle_mot_max))
            set_direction_degre(-18)
        else :
            break

print("nouvelles valeurs")
print("angle_mot_centre : "    + str(angle_mot_centre))
print("angle_mot_max (G): "    + str(angle_mot_max))
print("angle_mot_min (D): "    + str(angle_mot_min))


