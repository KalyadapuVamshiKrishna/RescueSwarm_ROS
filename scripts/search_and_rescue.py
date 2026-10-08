import rclpy
from rclpy.node import Node
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from mavros_msgs.msg import GlobalPositionTarget
import time

# --- CONFIGURATION ---
# Exact Lat/Lon coordinates calculated from the SDF X/Y offsets
HUMAN_LOCATIONS = [
    {"lat": -35.364162, "lon": 149.163913, "name": "Human 1 (-120, -100)"},
    {"lat": -35.364432, "lon": 149.164796, "name": "Human 2 (-40, -130)"},
    {"lat": -35.364072, "lon": 149.165789, "name": "Human 3 (50, -90)"},
    {"lat": -35.364252, "lon": 149.166672, "name": "Human 4 (130, -110)"},
    {"lat": -35.363082, "lon": 149.163692, "name": "Human 5 (-140, 20)"},
    {"lat": -35.362722, "lon": 149.164575, "name": "Human 6 (-60, 60)"},
    {"lat": -35.363172, "lon": 149.165458, "name": "Human 7 (20, 10)"},
    {"lat": -35.362542, "lon": 149.166230, "name": "Human 8 (90, 80)"},
    {"lat": -35.362092, "lon": 149.166782, "name": "Human 9 (140, 130)"},
    {"lat": -35.362002, "lon": 149.164133, "name": "Human 10 (-100, 140)"},
]

CRUISE_ALT = 20.0  # Meters to fly between targets
DROP_ALT = 5.0     # Meters to drop to for "rescue"
DROP_WAIT = 5.0    # Seconds to wait at drop altitude

class SearchAndRescue(Node):
    def __init__(self):
        super().__init__('search_and_rescue')
        self.setpoint_pub = self.create_publisher(GlobalPositionTarget, '/mavros/setpoint_raw/global', 10)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.get_logger().info('Search and Rescue Mission Initialized.')

    def set_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode
        self.mode_client.call_async(req)
        time.sleep(1)

    def arm(self):
        req = CommandBool.Request()
        req.value = True
        self.arm_client.call_async(req)
        time.sleep(1)

    def fly_to(self, lat, lon, alt, name):
        self.get_logger().info(f'Flying to {name} at {alt}m...')
        msg = GlobalPositionTarget()
        msg.coordinate_frame = 6 # FRAME_GLOBAL_REL_ALT
        msg.type_mask = 0b0000111111111000 # Position only
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = alt
        
        # Publish continuously for 25 seconds to ensure it reaches the furthest point (~200m)
        end_time = time.time() + 25.0
        while time.time() < end_time:
            self.setpoint_pub.publish(msg)
            time.sleep(0.1)
            
    def drop_sequence(self, name, lat, lon):
        self.get_logger().info(f'--- Starting Drop Sequence for {name} ---')
        # 1. Lower altitude
        self.fly_to(lat, lon, DROP_ALT, f"{name} (Drop)")
        self.get_logger().info(f'Waiting {DROP_WAIT}s at {DROP_ALT}m (Simulating Drop)...')
        time.sleep(DROP_WAIT)
        # 2. Gain altitude
        self.fly_to(lat, lon, CRUISE_ALT, f"{name} (Climb)")
        self.get_logger().info(f'--- Drop Sequence Complete for {name} ---')

    def run_mission(self):
        self.get_logger().info('Starting Mission...')
        
        # 1. Arm and Takeoff
        self.set_mode('GUIDED')
        self.arm()
        self.get_logger().info(f'Taking off to {CRUISE_ALT}m...')
        req = CommandTOL.Request()
        req.altitude = CRUISE_ALT
        self.takeoff_client.call_async(req)
        time.sleep(20) # Wait for takeoff to complete
        
        # 2. Visit each human
        for human in HUMAN_LOCATIONS:
            self.fly_to(human['lat'], human['lon'], CRUISE_ALT, human['name'])
            self.drop_sequence(human['name'], human['lat'], human['lon'])
            
        # 3. Return to Launch
        self.get_logger().info('Mission Complete. Returning to Launch...')
        self.set_mode('RTL')

def main(args=None):
    rclpy.init(args=args)
    node = SearchAndRescue()
    time.sleep(5) # Give MAVROS time to connect
    node.run_mission()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
