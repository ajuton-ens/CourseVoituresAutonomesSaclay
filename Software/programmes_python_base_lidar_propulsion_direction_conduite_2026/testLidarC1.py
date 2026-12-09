from pyrplidar import PyRPlidar
import numpy as np
import time
import matplotlib.pyplot as plt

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

lidar.set_motor_pwm(100)
time.sleep(1)

lidar_arriere = False

tableau_lidar_mm = [0]*360 #création d'un tableau de 360 zéros
scan_generator = lidar.start_scan()
t0 = time.time()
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
        
        # ~ scat.set_offsets(np.c_[teta,tableau_lidar_mm])   
        # ~ scat.set_array(tableau_lidar_mm)
        # ~ fig.canvas.draw_idle()
        # ~ plt.pause(0.001)
        print(time.time()-t0, " dist[60] ", tableau_lidar_mm[60]," dist[0] ",tableau_lidar_mm[0]," dist[-60] ",tableau_lidar_mm[300] )                       
        print(time.time()-t0, " dist[61] ", tableau_lidar_mm[60]," dist[1] ",tableau_lidar_mm[0]," dist[-59] ",tableau_lidar_mm[300] )                       
        print(time.time()-t0, " dist[62] ", tableau_lidar_mm[60]," dist[2] ",tableau_lidar_mm[0]," dist[-58] ",tableau_lidar_mm[300] )

except KeyboardInterrupt: #récupération du CTRL+C
    print("fin des acquisitions")

teta = [0]*360 #création d'un tableau de 360 zéros
for i in range(360) : #remplissage avec les angles en radians
    teta[i]=i*np.pi/180

fig = plt.figure()
ax = plt.subplot(111, projection='polar')
line = ax.scatter(teta, tableau_lidar_mm, s=5)
line.set_array(tableau_lidar_mm)
ax.set_rmax(8000)
ax.grid(True)
plt.show()

#arrêt et déconnexion du lidar
lidar.stop();
lidar.set_motor_pwm(0);
lidar.disconnect()

#affichage des données acquises sur l'environnement




