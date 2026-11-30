"""Reuse existing real MCAP recorder with additional physical camera stream."""
from sensor_msgs.msg import Image
import record_tb3
record_tb3.TOPICS["/down_flow/image"]=(Image,"sensor_msgs/msg/Image")
if __name__=="__main__":record_tb3.main()
