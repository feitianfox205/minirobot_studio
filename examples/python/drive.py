from minirobot_sdk import Robot
import time
robot=Robot()
try:
    for _ in range(200):
        distance=robot.front_distance()
        print(f'front distance: {distance:.2f} m')
        if distance<0.8: break
        robot.set_velocity(0.6,0.0)
        time.sleep(0.1)
finally:
    robot.stop()
