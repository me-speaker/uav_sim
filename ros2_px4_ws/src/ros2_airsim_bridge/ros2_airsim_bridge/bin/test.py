import numpy as np
from shapely.geometry import Polygon, LineString
from shapely.affinity import rotate
import yaml

def generate_coverage_path_ned_relative(
    quad_vertices_ned,
    start_point_ned,
    flight_heigt,
    spacing=5.0,
    scan_angle_deg=0.0
):
    """
    在 NED 坐标系下规划覆盖路径，并输出相对于起始点的坐标，
    且交换 x<->y（输出格式：[ΔEast, ΔNorth, ΔDown]）。

    参数:
        quad_vertices_ned: list of [n, e, d]，四边形四个顶点（d 可任意，仅用 n,e）
        start_point_ned: [n0, e0, d0]，起始点（NED）
        flight_heigt: float，巡检时的 Down 坐标（NED 中的 z 值）
        spacing: 扫描间距（米，在 NE 平面上）
        scan_angle_deg: 扫描方向（0° = 沿 North 方向扫描？注意！见下方说明）

    返回:
        path_out: list of [x_out, y_out, z_out]，
                  其中 x_out = ΔEast, y_out = ΔNorth, z_out = ΔDown
    """
    # 提取 North-East 平面上的二维点（忽略 Down）
    ne_vertices = [(v[1], v[0]) for v in quad_vertices_ned]  # (east, north)

    poly = Polygon(ne_vertices)
    if not poly.is_valid or poly.area == 0:
        raise ValueError("四边形无效")

    # 注意：scan_angle_deg 定义为从 East 轴逆时针旋转的角度（数学标准）
    # 0° → 沿 East 方向飞行（扫描线为 constant-north）
    # 90° → 沿 North 方向飞行（扫描线为 constant-east）
    if abs(scan_angle_deg) > 1e-6:
        rotated_poly = rotate(poly, -scan_angle_deg, origin=(0, 0))
    else:
        rotated_poly = poly

    min_e, min_n, max_e, max_n = rotated_poly.bounds

    # 生成扫描线（沿旋转后的 n 方向）
    n_vals = np.arange(min_n, max_n + spacing / 2, spacing)
    segments = []

    for n_val in n_vals:
        line = LineString([(min_e - 10, n_val), (max_e + 10, n_val)])
        inter = rotated_poly.intersection(line)
        if inter.is_empty:
            continue
        elif inter.geom_type == 'LineString':
            segments.append(list(inter.coords))
        elif inter.geom_type == 'MultiLineString':
            segs = [list(seg.coords) for seg in inter.geoms]
            segs.sort(key=lambda s: s[0][0])  # 按 east 排序
            segments.extend(segs)

    # 蛇形连接
    path_rotated_en = []
    for i, seg in enumerate(segments):
        if i % 2 == 1:
            seg = seg[::-1]
        path_rotated_en.extend(seg)

    # 旋转回原始 EN 坐标
    if abs(scan_angle_deg) > 1e-6:
        path_en = [
            rotate(LineString([pt]), scan_angle_deg, origin=(0, 0)).coords[0]
            for pt in path_rotated_en
        ]
    else:
        path_en = path_rotated_en

    # 转为 NED 巡检点：[north, east, flight_heigt]
    inspection_ned = [[n, e, flight_heigt] for (e, n) in path_en]

    # 起飞逻辑：从 start_point_ned 到 [n0, e0, flight_heigt]
    n0, e0, d0 = start_point_ned
    climb_point_ned = [n0, e0, flight_heigt]

    full_path_ned = [start_point_ned, climb_point_ned] + inspection_ned

    # 转换为相对坐标，并交换 x<->y：输出 [Δe, Δn, Δd]
    path_out = []
    for n, e, d in full_path_ned:
        dx = e - e0      # ΔEast → output x
        dy = n - n0      # ΔNorth → output y
        dz = flight_heigt      # ΔDown → output z
        path_out.append([dx, dy, dz])

    return path_out


# ========================
# 示例使用
# ========================
if __name__ == "__main__":
    # NED 坐标：[North, East, Down]
    quad_ned = []
    wp_file_path = "/home/speaker/sim_ws/uav_airsim_ws/src/ros2_airsim_bridge/config/waypoints.yaml"
    with open(wp_file_path, 'r') as f:
        data = yaml.safe_load(f)
        initial_wps = data.get('patrol_rectangle', [])
        for wp in initial_wps:
            if all(k in wp for k in ['x', 'y', 'z']):
                quad_ned.append([wp['x'],wp['y'],wp['z']])
        print(f'Loaded {len(initial_wps)} initial waypoints from {wp_file_path}.')        
    print(quad_ned)

    start_ned = [-324.6, 116.8, 110]  # 起飞点：北-10，东-10，地面
    flight_d = 20.0            # 巡检深度：在参考点下方 50 米（NED 中 z=50）

    path = generate_coverage_path_ned_relative(
        quad_vertices_ned=quad_ned,
        start_point_ned=start_ned,
        flight_heigt=flight_d,
        spacing=10.0,
        scan_angle_deg=0.0   # 沿 East 方向飞行（扫描线南北等距）
    )

    print(f"✅ 生成 {len(path)} 个相对航点")
    print("前5个输出点（[ΔEast, ΔNorth, ΔDown]）:")
    for i, pt in enumerate(path[:5]):
        print(f"  {i}: x={pt[0]:6.1f}, y={pt[1]:6.1f}, z={pt[2]:6.1f}")

    # 可视化（在 ΔEast-ΔNorth 平面）
    import matplotlib.pyplot as plt
    # from matplotlib import font_manager
    x_vals, y_vals, _ = zip(*path)
    quad_rel = [[e - start_ned[1], n - start_ned[0]] for (n, e, _) in quad_ned]
    qx, qy = zip(*quad_rel)
    qx = list(qx) + [qx[0]]
    qy = list(qy) + [qy[0]]
    
    plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    plt.figure(figsize=(8, 6))
    plt.plot(qx, qy, 'k-', linewidth=2, label='range')
    plt.plot(x_vals, y_vals, 'b.-', markersize=4, label='fly path')
    plt.scatter([0], [0], c='red', label='start point')
    plt.xlabel('ΔEast (x_out)')
    plt.ylabel('ΔNorth (y_out)')
    plt.title('inspection path')
    plt.axis('equal')
    plt.grid(True)
    plt.legend()
    plt.show()