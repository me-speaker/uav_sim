import airsim
import time
import numpy as np
import cv2
from cv_bridge import CvBridge
from pathlib import Path
host_ip = '192.168.3.4'
host_port = 41451
client = airsim.MultirotorClient(
                        ip=host_ip,
                        port=host_port,
                        timeout_value=5  # 5秒超时
                    )
client.confirmConnection()
print('已连接')

vehicle_name = 'uav01'
path = Path('/home/speaker/sim_ws/uav_airsim_ws/src/ros2_airsim_bridge/ros2_airsim_bridge/bin/imgs')
bridge = CvBridge()
request = airsim.ImageRequest("0", airsim.ImageType.Scene, pixels_as_float=False, compress=False)  # uncompressed RGB

start = time.time()
for i in range(100):
    kinematics = client.getMultirotorState(vehicle_name=vehicle_name).kinematics_estimated
end = time.time()

print(f"AirSim raw FPS: {100 / (end - start):.2f}")
    # lidar_data = client.getLidarData(vehicle_name='uav01')
    # responses = client.simGetImages([request])
    # if responses:
    #     response = responses[0]
    #     img1d = np.frombuffer(response.image_data_uint8, dtype=np.uint8)
    #     # 不做任何 ROS 发布！
    #     img_rgb = img1d.reshape(response.height, response.width, 3)
    #     # # 注意：AirSim 返回的是 RGB，不是 BGR！ 
    #     # img_bgr = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)  # 如果你需要 BGR
    #     # img_msg = bridge.cv2_to_imgmsg(img_bgr, encoding="rgb8")
    #     save_path = path / (str(i) + '.png')
    #     cv2.imwrite(save_path,img_rgb)