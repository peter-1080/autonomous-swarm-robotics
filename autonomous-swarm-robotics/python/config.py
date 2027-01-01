# DroidCam USB camera index. Try 0, 1, 2 if needed.
CAMERA_INDEX = 0

# Replace with the IP addresses printed by each ESP32 serial monitor.
ROBOT_IPS = {1: "192.168.1.101", 2: "192.168.1.102"}
ROBOT_UDP_PORT = 5005
LAPTOP_UDP_PORT = 5006

# Measure and enter your actual arena dimensions.
ARENA_WIDTH_MM = 1000.0
ARENA_HEIGHT_MM = 700.0
TAG_SIZE_M = 0.080

# Corner tags: top-left, top-right, bottom-right, bottom-left.
CORNER_TAG_IDS = [1, 2, 3, 4]
ROBOT_TAG_IDS = {1: 5, 2: 6}
BOX_TAG_IDS = {"A": 7, "B": 8}

APRILTAG_FAMILY = "tag36h11"
