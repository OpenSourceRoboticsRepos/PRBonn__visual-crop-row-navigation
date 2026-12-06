#!/usr/bin/env python
"""launch-prefix: wait until gzserver renders crops in the front camera, then exec the node.

agribot_vs_node moves its tracking window to (0,0) whenever it holds no crop points
(Compute_nh_ex returns zero points), so it must not start on the blank first frames."""
import os
import sys
import numpy as np
import rospy
from sensor_msgs.msg import Image

rospy.init_node('wait_for_crops', anonymous=True, disable_signals=True)
topic = os.environ.get('VS_WAIT_TOPIC', '/agribot/front_camera/image_raw')
green = 0
while not rospy.is_shutdown():
    m = rospy.wait_for_message(topic, Image)
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1).astype(int)
    green = ((img[..., 1] > 200) & (img[..., 0] < 200)).sum()   # emissive green crops
    if rospy.get_time() > 2.0 and green > 500:
        break
rospy.signal_shutdown('ok')
sys.stdout.write('[wait_for_crops] crops visible (%d px) at sim t=%.1f s, starting %s\n'
                 % (green, rospy.get_time(), os.path.basename(sys.argv[1])))
sys.stdout.flush()
os.execv(sys.argv[1], sys.argv[1:])
