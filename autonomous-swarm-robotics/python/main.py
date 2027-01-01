import cv2
import time
from vision import SwarmVision
from controller import RobotUDP

def main():
    vision = SwarmVision()
    network = RobotUDP()
    print("Camera/localization test running. Press Q to quit.")
    try:
        while True:
            frame, objects = vision.read()
            if frame is None:
                time.sleep(0.05)
                continue

            network.receive_status()

            # Commissioning-safe mode: hold both robots stopped.
            # Autonomous task planning and motion are added after calibration.
            for rid in (1, 2):
                network.command(rid, 0.0, 0.0)

            for index, (name, (x, y)) in enumerate(objects.items()):
                cv2.putText(
                    frame, f"{name}: ({x:.0f}, {y:.0f}) mm",
                    (15, 25 + index * 24), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 0), 2
                )
            cv2.imshow("Swarm Robotics - DroidCam USB", frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                break
    finally:
        for rid in (1, 2):
            network.command(rid, 0.0, 0.0)
        network.close()
        vision.close()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
