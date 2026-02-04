import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

class SllidarSubscriber(Node):

    def __init__(self):
        super().__init__('sllidar_subscriber')
        self.subscription = self.create_subscription(LaserScan, 'scan', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.angle_tab = []
        self.distance_tab = []
        self.quality_tab = []

    def listener_callback(self, data):
        angle_tab = []
        distance_tab = []
        quality_tab = []
        
        for i, ranges in enumerate(data.ranges):
            if str(ranges) != "inf":
                angle_tab.append(map_range(i, 0, (len(data.ranges) - 1), 0, 359))
                distance_tab.append(round(ranges * 1000))
                quality_tab.append(data.intensities[i])

                #self.get_logger().info("angle : " + str(angle_tab[-1]) + "    distance : " + str(distance_tab[-1]) + "    quality_tab : " + str(quality_tab[-1]))

                self.angle_tab = angle_tab
                self.distance_tab = distance_tab
                self.quality_tab = quality_tab
