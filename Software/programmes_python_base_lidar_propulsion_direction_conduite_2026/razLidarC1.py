from pyrplidar import PyRPlidar
import time

lidar = PyRPlidar()
lidar.disconnect()
time.sleep(1)
lidar.connect(port="/dev/ttyUSB0", baudrate=460800, timeout=3)
try :
    print (lidar.get_info())
except :
    print("la communication ne s'est pas établie correctement")
lidar.set_motor_pwm(500)
time.sleep(1)   
lidar.set_motor_pwm(0)
time.sleep(1)
lidar.disconnect()
