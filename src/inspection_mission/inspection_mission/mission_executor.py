import math
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from inspection_mission.waypoint_generator import generate_orbit_waypoints

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1
)

class MissionExecutor(Node):
    def __init__(self):
        super().__init__('mission_executor')
        
        self.declare_parameter('tank_center_x', 50.0)
        self.declare_parameter('tank_center_y', 0.0)
        self.declare_parameter('tank_radius', 5.0)
        self.declare_parameter('flight_altitude', 11.0)
        self.declare_parameter('n_waypoints', 16)
        self.declare_parameter('altitude_layers', 3)
        self.declare_parameter('altitude_step', 3.0)
        self.declare_parameter('standoff', 6.0)
        self.declare_parameter('dwell_time', 2.0)
        self.declare_parameter('waypoint_threshold', 0.5)

        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)

        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.position_callback, PX4_QOS)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4',
                                 self.status_callback, PX4_QOS)
        
        self.status = VehicleStatus()
        self.local_pos = VehicleLocalPosition()
        self.waypoints = []
        self.wp_idx = 0
        self.wp_arrival_time = None
        self.counter = 0
        
        self.landing_sent = False

        self.build_mission()
        self.create_timer(0.1, self.tick)  # 10 Hz

    def position_callback(self, msg):
        self.local_pos = msg

    def status_callback(self, msg):
        self.status = msg
        
    def tick(self):
        self.publish_offboard_mode()
        
        if self.counter < 10:
            if self.waypoints:
                self.publish_setpoint(*self.waypoints[0])
                self.counter += 1
                return
            
        
        if self.counter == 10:
            if not self.local_pos.xy_valid:
                self.get_logger().warn('Waiting for EKF xy_valid...', throttle_duration_sec=2.0)
                return
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                                  param1=1.0, param2=6.0)
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                  param1=1.0)
            self.counter += 1
            return
        
        if self.wp_idx >= len(self.waypoints):
            if not self.landing_sent:
                self.get_logger().info('Mission complete — landing at home')
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.landing_sent = True
            return
        
        wp = self.waypoints[self.wp_idx]
        self.publish_setpoint(*wp)
        
        if self.at_waypoint(*wp):
            if self.wp_arrival_time is None:
                self.wp_arrival_time = self.get_clock().now()
            elapsed = (self.get_clock().now() - self.wp_arrival_time).nanoseconds / 1e9
            if elapsed >= self.get_parameter('dwell_time').value:
                self.wp_idx += 1
                self.wp_arrival_time = None
                self.get_logger().info(f'Waypoint {self.wp_idx}/{len(self.waypoints)}')
                
    def at_waypoint(self, x, y, z):
        threshold = self.get_parameter('waypoint_threshold').value
        dx = self.local_pos.x - x
        dy = self.local_pos.y - y
        dz = self.local_pos.z - z
        return math.sqrt(dx**2 + dy**2 + dz**2) < threshold
            
    def publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)
        
    def publish_setpoint(self, x, y, z):
        tank_ned_north = self.get_parameter('tank_center_y').value  # ENU y → NED north
        tank_ned_east  = self.get_parameter('tank_center_x').value  # ENU x → NED east
        yaw = math.atan2(tank_ned_east - y, tank_ned_north - x)

        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.acceleration = [math.nan, math.nan, math.nan]
        msg.yaw = yaw
        msg.yawspeed = math.nan
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)
        
    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(msg)
    
    def build_mission(self):
        raw = generate_orbit_waypoints(
            self.get_parameter('tank_center_x').value,
            self.get_parameter('tank_center_y').value,
            self.get_parameter('tank_radius').value,
            altitude=self.get_parameter('flight_altitude').value,
            n_waypoints=self.get_parameter('n_waypoints').value,
            standoff=self.get_parameter('standoff').value,
            altitude_layers=self.get_parameter('altitude_layers').value,
            altitude_step=self.get_parameter('altitude_step').value,
        )
        if raw:
            high_z    = raw[0][2] - 8.0                      # 8m above orbit altitude in NED
            liftoff   = (0.0,        0.0,        high_z)     # climb straight up at home
            approach  = (raw[0][0],  raw[0][1],  high_z)     # transit to above first orbit wp
            exit_wp   = (raw[-1][0], raw[-1][1], high_z)     # climb out above last orbit wp
            home_high = (0.0,        0.0,        high_z)     # return above home before landing
            self.waypoints = [liftoff, approach] + raw + [exit_wp, home_high]
        else:
            self.waypoints = raw
        self.get_logger().info(f'Mission: {len(self.waypoints)} waypoints')
        
        
        
def main(args=None):
    rclpy.init(args=args)
    node = MissionExecutor()
    rclpy.spin(node)
        
    node.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()
    
        