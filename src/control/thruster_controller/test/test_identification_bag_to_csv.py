import csv
from pathlib import Path
import subprocess
import tempfile
import unittest

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from std_msgs.msg import Float32MultiArray


class BagToCsvTest(unittest.TestCase):
    def test_resamples_applied_duty_and_body_odometry(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = str(Path(directory) / 'bag')
            output = Path(directory) / 'out.csv'
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                        rosbag2_py.ConverterOptions('', ''))
            for topic, kind in [('/odometry/filtered/local', 'nav_msgs/msg/Odometry'),
                                ('/micon/applied_duty', 'std_msgs/msg/Float32MultiArray')]:
                writer.create_topic(rosbag2_py.TopicMetadata(
                    id=0, name=topic, type=kind, serialization_format='cdr'))
            odom = Odometry()
            odom.child_frame_id = 'base_link'
            odom.twist.twist.linear.x = 0.25
            duty = Float32MultiArray()
            duty.data = [0.1, -0.1, 0.2]
            for i in range(300):
                stamp = 1_000_000_000 + i * 50_000_000
                writer.write('/odometry/filtered/local', serialize_message(odom), stamp)
                writer.write('/micon/applied_duty', serialize_message(duty), stamp + 1_000_000)
            del writer
            tool = Path(__file__).parents[1] / 'scripts' / 'identification_bag_to_csv.py'
            subprocess.run(['python3', str(tool), bag, str(output)], check=True, capture_output=True)
            with output.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertGreater(len(rows), 100)
            self.assertAlmostEqual(float(rows[10]['vx']), 0.25)
            self.assertAlmostEqual(float(rows[10]['duty_2']), -0.1, places=6)


if __name__ == '__main__':
    unittest.main()
