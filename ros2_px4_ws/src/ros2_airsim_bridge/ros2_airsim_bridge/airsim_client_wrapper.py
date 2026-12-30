# airsim_client_wrapper.py

import airsim
import time
import logging


class AirSimClient:
    """
    封装 AirSim 连接 + 自动重连 + 心跳检测的通用客户端
    无 ROS 依赖，可在任意节点中复用
    """

    def __init__(self, host_ip='127.0.0.1', host_port=41451, vehicle_name='Drone1',
                 reconnect_interval_sec=2.0, logger=None):
        self.host_ip = host_ip
        self.host_port = host_port
        self.vehicle_name = vehicle_name
        self.reconnect_interval = reconnect_interval_sec
        self.logger = logger or logging.getLogger(__name__)

        self.client = None
        self.connected = False

    def connect(self):
        """尝试连接 AirSim，成功返回 True"""
        if self.connected and self.client:
            return True

        try:
            self.client = airsim.MultirotorClient(
                ip=self.host_ip,
                port=self.host_port,
                timeout_value=5
            )
            self.client.confirmConnection()
            self.connected = True
            self.logger.info(f"✅ 成功连接 AirSim ({self.host_ip}:{self.host_port})")
            return True
        except Exception as e:
            self.logger.warn(f"⚠️ 连接 AirSim 失败: {e}")
            self.disconnect()
            return False

    def disconnect(self):
        """安全断开"""
        self.connected = False
        self.client = None

    def ensure_connected(self):
        """确保连接可用，若断开则尝试重连"""
        if self.connected:
            # 心跳检测
            try:
                self.client.ping()
                return True
            except:
                self.logger.warn("💔 AirSim 连接丢失，准备重连...")
                self.disconnect()

        # 尝试重连
        while not self.connect():
            time.sleep(self.reconnect_interval)
        return True

    def get_client(self):
        """获取客户端（自动保证已连接）"""
        self.ensure_connected()
        return self.client