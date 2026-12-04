"""独立定位工具使用显式位姿先验，时间戳仅属于当前定位数据。"""
import numpy as np
from scipy.spatial.transform import Rotation


def add_initial_pose_argument(parser):
    """要求独立命令行提供地图本地坐标及弧度欧拉角。"""
    parser.add_argument('--initial-pose', type=float, nargs=6, required=True,
                        metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'),
                        help='定位初值，地图本地坐标与弧度欧拉角，启动后执行位置和航向搜索')


def pose_matrix(values):
    """将显式六维先验转换为有效的齐次矩阵。"""
    if len(values) != 6 or not np.isfinite(values).all():
        raise ValueError('initial-pose 必须为六个有限数值')
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
    matrix[:3, 3] = values[:3]
    return matrix
