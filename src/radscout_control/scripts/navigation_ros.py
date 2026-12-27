"""Publish explicitly idealised endpoint scans and observed occupancy evidence."""
import json
import math
from pathlib import Path
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy
from navigation_core import (Mapper, BEAMS, ANGLE_MIN, ANGLE_STEP, RANGE_MIN, RANGE_MAX,
                             SIZE, RESOLUTION, ORIGIN, SENSOR_FRAME, MAP_FRAME)

class NavigationRecorder:
    def __init__(self,node,directory):
        self.mapper=Mapper()
        self.path=Path(directory)
        (self.path/"navigation.jsonl").touch(exist_ok=False)
        self.scan_pub=node.create_publisher(LaserScan,"/radscout/navigation/scan",10)
        self.map_pub=node.create_publisher(OccupancyGrid,"/radscout/navigation/map",
                                           QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def record(self,cycle,stamp,xyz,yaw,measured_xyz,measured_yaw):
        s=self.mapper.record(cycle,stamp,xyz,yaw,measured_xyz,measured_yaw)
        scan=LaserScan()
        scan.header.frame_id=SENSOR_FRAME
        scan.header.stamp.sec,scan.header.stamp.nanosec=divmod(stamp,10**9)
        scan.angle_min=ANGLE_MIN;scan.angle_increment=ANGLE_STEP
        scan.angle_max=ANGLE_MIN+(BEAMS-1)*ANGLE_STEP
        scan.range_min=RANGE_MIN;scan.range_max=RANGE_MAX
        scan.ranges=[math.inf if r is None else r for r in s["ranges"]]
        grid=OccupancyGrid()
        grid.header.stamp=scan.header.stamp;grid.header.frame_id=MAP_FRAME
        grid.info.map_load_time=scan.header.stamp
        grid.info.width=SIZE;grid.info.height=SIZE;grid.info.resolution=RESOLUTION
        grid.info.origin.position.x=ORIGIN;grid.info.origin.position.y=ORIGIN
        grid.info.origin.orientation.w=1.
        grid.data=s["grid"]
        self.scan_pub.publish(scan);self.map_pub.publish(grid)
        with (self.path/"navigation.jsonl").open("a") as f:
            f.write(json.dumps(s,allow_nan=False)+"\n")
        # Occupancy image, standard PGM, north up, dark obstacle / grey unknown.
        pixels=bytes({-1:128,0:245,100:15}[v] for j in reversed(range(SIZE))
                     for v in s["grid"][j*SIZE:(j+1)*SIZE])
        (self.path/"occupancy.pgm").write_bytes(f"P5\n{SIZE} {SIZE}\n255\n".encode()+pixels)
        return s
    def snapshot(self):
        return self.mapper.latest
