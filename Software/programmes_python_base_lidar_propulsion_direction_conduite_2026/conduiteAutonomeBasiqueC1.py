from pyrplidar import PyRPlidar
import numpy as np
import pyherkulex as hx
import serial as s
import time
from rpi_hardware_pwm import HardwarePWM

#paramètres de la fonction vitesse_m_s
direction_prop = 1 # -1 pour les variateurs inversés ou un petit rapport correspond à une marche avant
pwm_stop_prop = 7.4
point_mort_prop = 0.34
delta_pwm_max_prop = 1

vitesse_max_m_s_hard = 8 #vitesse que peut atteindre la voiture
vitesse_max_m_s_soft = 2 #vitesse maximale que l'on souhaite atteindre


#paramètres de la fonction set_direction_degre
angle_mot_centre = 495   
angle_mot_max = 565 #droite 
angle_mot_min = 425 #gauche
angle_degre_max = +18 #vers la gauche
angle_degre=0

pwm_prop = HardwarePWM(pwm_channel=0, hz=50)
pwm_prop.start(pwm_stop_prop)

def set_vitesse_m_s(vitesse_m_s):
    if vitesse_m_s > vitesse_max_m_s_soft :
        vitesse_m_s = vitesse_max_m_s_soft
    elif vitesse_m_s < -vitesse_max_m_s_hard :
        vitesse_m_s = -vitesse_max_m_s_hard
    if vitesse_m_s == 0 :
        pwm_prop.change_duty_cycle(pwm_stop_prop)
    elif vitesse_m_s > 0 :
        vitesse = vitesse_m_s * (delta_pwm_max_prop)/vitesse_max_m_s_hard
        pwm_prop.change_duty_cycle(pwm_stop_prop + direction_prop*(point_mort_prop + vitesse ))
    elif vitesse_m_s < 0 :
        vitesse = vitesse_m_s * (delta_pwm_max_prop)/vitesse_max_m_s_hard
        pwm_prop.change_duty_cycle(pwm_stop_prop - direction_prop*(point_mort_prop - vitesse ))
        
def recule():
    set_vitesse_m_s(-vitesse_max_m_s_hard)
    time.sleep(0.2)
    set_vitesse_m_s(0)
    time.sleep(0.2)
    set_vitesse_m_s(-1)
    
serie = s.Serial("/dev/serial0",115200)
servo = hx.Servo(0xFD,serie)
servo.reboot()

# Check first if there is any error status
if servo.status[0]:
    # Print status and raise an exception
    servo.print_status()
    raise Exception('Please check your HerkuleX servo error status.')

# Enable control mode before sending control instructions
servo.mode = hx.MODE_CONTROL

# Wait for control instruction to be completed
time.sleep(0.1)

def set_direction_degre(angle_degre) :
    global angle_mot_centre
    global angle_mot_max
    global angle_mot_min
    if angle_degre < 0 :
        angle = angle_mot_centre - angle_degre * (angle_mot_max - angle_mot_centre) / angle_degre_max
    if angle_degre >= 0 :
        angle = angle_mot_centre - angle_degre * (angle_mot_centre - angle_mot_min) / angle_degre_max
    if angle > angle_mot_max : 
        angle = angle_mot_max
    if angle < angle_mot_min :
        angle = angle_mot_min
    servo.control_position(angle, 0.0, led = hx.LED_GREEN )
    
#connexion et démarrage du lidar
lidar = PyRPlidar()
try :
    lidar.connect(port="/dev/ttyUSB0", baudrate=460800, timeout=3)
    print (lidar.get_info())
    print (lidar.get_scan_modes())
except :
    lidar.stop();
    lidar.set_motor_pwm(0);
    lidar.disconnect()
    time.sleep(1)
    lidar.connect(port="/dev/ttyUSB0", baudrate=460800, timeout=3)
    print (lidar.get_info())
    print (lidar.get_scan_modes())

lidar.set_motor_pwm(500)
time.sleep(1)

lidar_arriere = False

tableau_lidar_mm = [0]*360 #création d'un tableau de 360 zéros
scan_generator = lidar.start_scan()
t0 = time.time()
set_direction_degre(0.0)
try : 
    while True :
        for n, scan in enumerate(scan_generator()):
            #rangement des données dans le tableau
            angle = min(359,max(0,359-int(scan.angle))) 
            tableau_lidar_mm[angle]=scan.distance
            if angle <=100 or angle >= 260 :
                lidar_arriere = False
            if angle < 260 and angle > 100 and lidar_arriere == False :
                lidar_arriere = True
                break    
        #############################################
        ## Code de conduite (issu du simulateur ou non)
        #############################################
            
        #l'angle de la direction est la différence entre les mesures  
        #des rayons du lidar à -60 et +60°  
        angle_degre = 0.02*(tableau_lidar_mm[60]-tableau_lidar_mm[300])
        set_direction_degre(angle_degre)
        vitesse_m_s = 0.5
        set_vitesse_m_s(vitesse_m_s)    
        ##############################################
        
except KeyboardInterrupt: #récupération du CTRL+C
    print("fin des acquisitions")

#arrêt et déconnexion du lidar et des moteurs
#arrêt et déconnexion du lidar
lidar.stop();
lidar.set_motor_pwm(0);
lidar.disconnect()
pwm_prop.start(pwm_stop_prop)


