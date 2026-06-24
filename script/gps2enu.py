import math
import numpy as np

class GPSToENUConverter:
    def __init__(self, origin_lat=None, origin_lon=None, origin_alt=None):
        """
        初始化转换器, 原点经纬高可选. 若提供则立即计算原点参数, 否则需后续调用set_origin。
        """
        # WGS84椭球参数
        self.WGS84_A = 6378137.0           # 长半轴 [m]
        self.WGS84_E_SQ = 6.69437999014e-3  # 第一偏心率的平方
        self.WGS84_E = math.sqrt(self.WGS84_E_SQ) # 第一偏心率
        self.origin_lat = None
        self.origin_lon = None
        self.origin_alt = None
        self.x0 = self.y0 = self.z0 = None
        self.R = None
        if origin_lat is not None and origin_lon is not None and origin_alt is not None:
            self.set_origin(origin_lat, origin_lon, origin_alt)

    def wgs84_to_ecef(self, lat, lon, alt):
        """
        将WGS84坐标系(纬度,经度,高度)转换为地心地固ECEF坐标系(X,Y,Z)
        """
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        N = self.WGS84_A / math.sqrt(1 - self.WGS84_E_SQ * math.sin(lat_rad)**2)
        x = (N + alt) * math.cos(lat_rad) * math.cos(lon_rad)
        y = (N + alt) * math.cos(lat_rad) * math.sin(lon_rad)
        z = (N * (1 - self.WGS84_E_SQ) + alt) * math.sin(lat_rad)
        return x, y, z

    def _calc_enu_rotation_matrix(self, lat, lon):
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        sin_lat = math.sin(lat_rad)
        cos_lat = math.cos(lat_rad)
        sin_lon = math.sin(lon_rad)
        cos_lon = math.cos(lon_rad)
        R = np.array([
            [-sin_lon,          cos_lon,          0      ],
            [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
            [cos_lat * cos_lon,  cos_lat * sin_lon, sin_lat]
        ])
        return R

    def set_origin(self, origin_lat, origin_lon, origin_alt):
        """
        设置原点经纬高, 并计算原点ECEF和ENU旋转矩阵(只计算一次, 重复设置会覆盖)
        """
        self.origin_lat = origin_lat
        self.origin_lon = origin_lon
        self.origin_alt = origin_alt
        self.x0, self.y0, self.z0 = self.wgs84_to_ecef(origin_lat, origin_lon, origin_alt)
        self.R = self._calc_enu_rotation_matrix(origin_lat, origin_lon)

    def wgs84_to_enu(self, target_lat, target_lon, target_alt):
        """
        将目标点从WGS84直接转换到相对原点的ENU坐标系
        """
        if self.R is None or self.x0 is None:
            raise ValueError("原点尚未设置，请先调用set_origin或在初始化时传入原点参数。")
        x, y, z = self.wgs84_to_ecef(target_lat, target_lon, target_alt)
        dx = x - self.x0
        dy = y - self.y0
        dz = z - self.z0
        enu = self.R.dot(np.array([dx, dy, dz]))
        return enu[0], enu[1], enu[2]

class gaol2pose:
    def __init__(self):
        """
        初始化目标点坐标
        :param lat: 纬度(度)
        :param lon: 经度(度)
        :param alt: 海拔(m)
        """
        self.lat = 1.0
    # 本体系到发射系旋转矩阵（根据飞行器的姿态角）
    def rotation_matrix(self,phi, theta, psi):
        # 滚转角phi，俯仰角theta，偏航角psi，单位rad（弧度制）
        # 滚转角二维旋转矩阵：绕x轴旋转，，
        R_roll = np.array([
            [1, 0, 0],
            [0, np.cos(phi), -np.sin(phi)],
            [0, np.sin(phi), np.cos(phi)]
        ])
        # 俯仰角二维旋转矩阵：绕y轴旋转
        R_pitch = np.array([
            [np.cos(theta), 0, np.sin(theta)],
            [0, 1, 0],
            [-np.sin(theta), 0, np.cos(theta)]
        ])
        
        # 偏航角二维旋转矩阵：绕z轴旋转
        R_yaw = np.array([
            [np.cos(psi), -np.sin(psi), 0],
            [np.sin(psi), np.cos(psi), 0],
            [0, 0, 1]
        ])
        # 组合旋转矩阵，本体系到发射系，滚转→俯仰→偏航
        return np.dot(R_yaw, np.dot(R_pitch, R_roll))

    # 通过摄像头图像计算质心发射坐标系下的目标矢量（下视摄像头）
    def Target_Vector(self,phi, theta, psi, f, HFOV, VFOV, width_pixels, height_pixels, x1, x2, y1, y2):
        # 滚转角phi，俯仰角theta，偏航角psi，单位rad（弧度制）
        # 摄像头焦距f,单位mm
        # 水平视场角HFOV，垂直视场角VFOV，单位deg（角度制）
        # 图像的宽高像素总个数width_pixels, height_pixels(图像分辨率)，无单位整数（偶数）
        # 框选点的像素坐标x1, x2, y1, y2，无单位整数
        # 建议：用像素焦距(fx,fy)和像素坐标构造无量纲的方向向量，
        # 避免将 mm 与 m 混用。函数返回归一化后的视线向量（单位向量）。
        HFOV_rad = np.deg2rad(HFOV)
        VFOV_rad = np.deg2rad(VFOV)

        # 焦距（像素为单位）：fx = (width/2) / tan(HFOV/2)
        fx = (width_pixels / 2.0) / np.tan(HFOV_rad / 2.0)
        fy = (height_pixels / 2.0) / np.tan(VFOV_rad / 2.0)

        # 框中心像素坐标（左上为原点，向右为x正，向下为y正）
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0

        # 归一化图像坐标（与原代码符号保持一致：右/下 为正，使用负号匹配相机坐标系约定）
        x_norm = (cx - width_pixels / 2.0) / fx
        y_norm = (cy - height_pixels / 2.0) / fy

        # 相机坐标系下的视线向量（下视摄像头 -> 需要把相机坐标与机体系对应）
        # 原代码采用 T_S = [T_z, T_y, -T_x]，转换为归一化形式：
        T_S = np.array([- y_norm, - x_norm, -1.0], dtype=float)

        # 计算飞行器的旋转矩阵（rotation_matrix 接受弧度）
        R = self.rotation_matrix(phi, theta, psi)

        # 在质心发射坐标系下的目标视线矢量（通过旋转矩阵转换）并归一化
        T_L = np.dot(R, T_S)
        n = np.linalg.norm(T_L)
        if n == 0:
            return T_L
        return T_L / n

    # 根据无人机自身位置与目标方向矢量，计算目标位置（默认目标与起飞点同高）
    def Target_Position(self,position, T_L):
        # 无人机自身位置矢量position，起飞坐标系（前左上）
        # 无人机到目标的目标视线矢量T_L，起飞坐标系（前左上）
        pos = np.array(position, dtype=float)
        if abs(T_L[2]) < 1e-8:
            raise ValueError("视线向量近似平行地面，无法计算交点")
        # 计算目标方向矢量与目标实机矢量的比例（默认目标与起飞点同高）
        k = - pos[2] / T_L[2]
        # 计算目标位置并返回 numpy 数组
        Target_position = pos + k * T_L
        return Target_position
    
    def car_target_vector(self, r,p,y, f, HFOV, VFOV, width_pixels, height_pixels, x1, x2, y1, y2):
        """
        为前视摄像头计算目标的视线矢量（Line-Of-Sight, LOS）计算相机坐标系下的目标向量，并对其归一化。
        """
        # 建议：使用像素单位的焦距并返回单位向量，避免混用长度单位。
        HFOV_rad = np.deg2rad(HFOV)
        VFOV_rad = np.deg2rad(VFOV)

        fx = (width_pixels / 2.0) / np.tan(HFOV_rad / 2.0)
        fy = (height_pixels / 2.0) / np.tan(VFOV_rad / 2.0)

        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0

        # 归一化图像坐标（与相机坐标系符号保持一致）
        x_norm = (cx - width_pixels / 2.0) / fx
        y_norm = (cy - height_pixels / 2.0) / fy

        # 相机坐标系（前-左-上）下的视线向量（前视相机）
        T_S = np.array([1.0, - x_norm, - y_norm], dtype=float)

        # 计算车辆姿态的旋转矩阵（注意输入为弧度）
        R = self.rotation_matrix(r, p, y)

        # 在质心/车体坐标系下的视线向量并归一化
        T_L = np.dot(R, T_S)
        n = np.linalg.norm(T_L)
        if n == 0:
            return T_L
        return T_L / n

# 测试用例
if __name__ == "__main__":
    # 原点坐标 (示例值)
    origin_lat = 47.397742  # 纬度(度)
    origin_lon = 8.545594   # 经度(度)
    origin_alt = 488.0      # 海拔(m)
    
    # 目标点坐标 (原点附近偏移)
    target_lat = origin_lat + 0.0001  # 约11米偏移
    target_lon = origin_lon + 0.0001  # 约8米偏移
    target_alt = origin_alt + 10.0    # 10米高度差
    
    # 创建转换器（不传原点参数，后续设置）
    converter = GPSToENUConverter()
    converter.set_origin(origin_lat, origin_lon, origin_alt)
    # 转换计算
    e, n, u = converter.wgs84_to_enu(target_lat, target_lon, target_alt)
    
    # 输出结果 (期望: E≈11m, N≈8m, U≈10m)
    print(f"东向坐标(E): {e:.2f} m")
    print(f"北向坐标(N): {n:.2f} m")
    print(f"天向坐标(U): {u:.2f} m")