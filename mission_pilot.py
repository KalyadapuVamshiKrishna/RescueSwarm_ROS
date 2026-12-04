import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

class MissionPilot(Node):
    def __init__(self):
        super().__init__('mission_pilot')
        # Listen to the mission manager's commands
        self.cmd_sub = self.create_subscription(String, '/mission/command', self.cmd_callback, 10)
        
        # Connect to MAVROS flight services
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        
        self.get_logger().info('Mission Pilot ready. Waiting for /mission/command...')

    def cmd_callback(self, msg):
        cmd = msg.data
        self.get_logger().info(f'Received command: {cmd}')
        
        if cmd == 'TAKEOFF':
            self.get_logger().info('Executing TAKEOFF sequence...')
            
            # 1. Set GUIDED mode
            mode_req = SetMode.Request()
            mode_req.custom_mode = 'GUIDED'
            if self.mode_client.wait_for_service(timeout_sec=2.0):
                self.mode_client.call_async(mode_req)
            
            # 2. Arm the drone
            arm_req = CommandBool.Request()
            arm_req.value = True
            if self.arm_client.wait_for_service(timeout_sec=2.0):
                self.arm_client.call_async(arm_req)
            
            # 3. Command Takeoff to 5 meters
            takeoff_req = CommandTOL.Request()
            takeoff_req.altitude = 5.0 
            if self.takeoff_client.wait_for_service(timeout_sec=2.0):
                self.takeoff_client.call_async(takeoff_req)
                
        elif cmd == 'RETURN_TO_LAUNCH':
            self.get_logger().info('Executing RTL...')
            mode_req = SetMode.Request()
            mode_req.custom_mode = 'RTL'
            if self.mode_client.wait_for_service(timeout_sec=2.0):
                self.mode_client.call_async(mode_req)
                
        elif cmd == 'BEGIN_SEARCH_PATTERN':
            self.get_logger().info('Search pattern received (Staying in GUIDED for now).')

def main(args=None):
    rclpy.init(args=args)
    node = MissionPilot()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
