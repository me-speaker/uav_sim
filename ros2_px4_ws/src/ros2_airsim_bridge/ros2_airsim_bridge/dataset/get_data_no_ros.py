import airsim
import numpy as np
from nav_msgs.msg import Odometry
from pathlib import Path
import time


def pub_lidar(lidar_data,pth):
    '''处理和发布点云'''
    points = np.array(lidar_data.point_cloud, dtype=np.float32).reshape(-1, 3)
    lidar_ext = np.column_stack([points , np.ones([points.shape[0],1],np.float32)])
    lidar_ext.astype('float32').tofile(pth)

def get_odom_pose(odom_state, pth):
        # 获取状态

    odom = Odometry()

    kinematics = odom_state
                   
    odom.pose.pose.position.x = kinematics.position.x_val
    odom.pose.pose.position.y = kinematics.position.y_val
    odom.pose.pose.position.z = kinematics.position.z_val
    
    odom.pose.pose.orientation.w = kinematics.orientation.w_val
    odom.pose.pose.orientation.x = kinematics.orientation.x_val
    odom.pose.pose.orientation.y = kinematics.orientation.y_val
    odom.pose.pose.orientation.z = kinematics.orientation.z_val
            

    with open(pth, 'w') as f:
        line = f"{odom.pose.pose.position.x} {odom.pose.pose.position.y} {odom.pose.pose.position.z} {odom.pose.pose.orientation.w} {odom.pose.pose.orientation.x} {odom.pose.pose.orientation.y} {odom.pose.pose.orientation.z}"
        f.write(line)

def main():            
    vehicle_name = 'uav01'
    client = airsim.MultirotorClient(
    ip='192.168.3.4',
    port=41451,
    timeout_value=5
    )
    print(client.confirmConnection())

    save_path = Path("/mnt/disk01/datasets/UAVFormer/test/")
    odom_path = save_path / 'test_odom.txt'
    lidar_path = save_path / 'test_lidar.bin'
    client.simPause(False)
    time.sleep(5)
    client.simPause(True)
    lidar_data = client.getLidarData(vehicle_name=vehicle_name)
    odom_state = client.simGetGroundTruthKinematics(vehicle_name=vehicle_name)
    get_odom_pose(odom_state,odom_path)
    pub_lidar(lidar_data,lidar_path)

if __name__ == '__main__':
    main()
