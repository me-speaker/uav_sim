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

client.simEnableWeather(True)

client.simSetTimeOfDay(True, start_datetime="2018-04-1 23:00:00", is_start_datetime_dst=True)

# 沙尘
# client.simSetWeatherParameter(airsim.WeatherParameter.Snow, 1)