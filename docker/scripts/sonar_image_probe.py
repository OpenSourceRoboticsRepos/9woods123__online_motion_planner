#!/usr/bin/env python3
"""Optional probe for the GPU demo (SONAR_IMAGE=1): subscribes to the NPS plugin's depth image,
which makes the plugin run its CUDA sonar model (sonar_calculation_wrapper) every frame, and to the
resulting sonar image; logs rates every 30 s and saves the last sonar image as sonar_image.png.
(In the authors' launch nobody subscribes to these topics, so only the depth-camera point cloud,
not the CUDA beam-forming, is computed; voxblox uses the point cloud.)"""
import os, time
import numpy as np
import rospy
from sensor_msgs.msg import Image

out = os.environ.get('RESULTS', '/tmp/omp_results')
rospy.init_node('sonar_image_probe', anonymous=True)
cnt = {'depth': 0, 'sonar': 0}
last = {}

def cb(name):
    def f(m):
        cnt[name] += 1
        if name == 'sonar':
            last['img'] = m
    return f

rospy.Subscriber('/eca_a9/blueview_m450/image_depth', Image, cb('depth'), queue_size=1)
rospy.Subscriber('/eca_a9/blueview_m450/sonar_image', Image, cb('sonar'), queue_size=1)
t0 = time.time(); prev = dict(cnt); tp = t0
log = open(os.path.join(out, 'sonar_image_probe.log'), 'a')
while not rospy.is_shutdown():
    time.sleep(30)
    now = time.time()
    rates = {k: (cnt[k] - prev[k]) / (now - tp) for k in cnt}
    line = '[sonar_probe] wall=%5.0fs depth_image %.2f Hz, sonar_image %.2f Hz (total %d sonar images)' % (
        now - t0, rates['depth'], rates['sonar'], cnt['sonar'])
    print(line, flush=True); log.write(line + '\n'); log.flush()
    prev = dict(cnt); tp = now
    if 'img' in last:
        m = last['img']
        try:
            import cv2
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * (m.step // m.width)]
            a = a.reshape(m.height, m.width, -1)
            cv2.imwrite(os.path.join(out, 'sonar_image.png'), a)
        except Exception as e:  # noqa
            log.write('png save failed: %s (%s)\n' % (e, m.encoding))
