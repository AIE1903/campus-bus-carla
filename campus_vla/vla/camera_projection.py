"""把六路相机的安装参数算成模型要的 ``projection_mat``（lidar2img）。

为什么单独一个文件
------------------
``projection_mat`` 是 UniDriveVLA 的 conditioning 输入之一：模型在训练时拿到的是
Bench2Drive 的 ``lidar2img``（自车系 → 图像像素的 4×4 齐次变换），用来把「看到的
东西在哪」落到图上。给单位阵等于告诉模型「六路相机都装在原点、一律直看前方」，
六路之间的重叠与朝向信息全被抹平。

这里的输入**不需要另做标定**：``sim.camera_specs.CameraSpec`` 已经有完整外参
（``x_m`` / ``y_m`` / ``z_m`` + ``roll_deg`` / ``pitch_deg`` / ``yaw_deg``）和
``fov_deg``，``bev.contracts`` 的 ``pinhole()`` 之所以没给 yaw，是因为它只服务
地面测距，不服务投影。

三套坐标系与两次换算（**最容易错的地方**）
------------------------------------------
1. **self/ego 系**：CARLA 约定，``x`` 向前、``y`` 向右、``z`` 向上，原点在车辆
   actor 原点。``CameraSpec`` 的平移就在这个系里。
2. **CARLA 相机系**：同样 ``x`` 前 / ``y`` 右 / ``z`` 上，只是原点在相机、
   光轴是 ``+x``。用 CARLA 的欧拉角换算得到：

   ``R = Rz(yaw) @ Ry(-pitch) @ Rx(roll)``

   ``pitch`` 取负号很容易搞反。CARLA 的 ``pitch`` 正值是**抬头**（``FRotator``
   的惯例），所以 ``-19`` 是低头 19°；用 ``Ry(-pitch)`` 才能让
   ``R @ [1,0,0] = (cos p, 0, sin p)``，与 ``get_forward_vector()`` 一致。
3. **图像系**：``x`` 右、``y`` 下、``z`` 前（针孔模型的标准朝向）。从 CARLA
   相机系转过去是固定换轴 ``A``：右 = CARLA ``y``，下 = −CARLA ``z``，前 = CARLA ``x``。

于是 ``ego → 像素`` 的外参是 ``E = [A @ Rᵀ | −A @ Rᵀ @ t]``，内参 ``K`` 由水平
FOV 给出，``projection_mat = K4 @ E``。

分辨率口径
----------
``CameraSpec`` 记的是**传感器分辨率**（640×360），而模型吃的是缩放后的
（默认 960×544）。水平方向等比缩放，所以水平 FOV 不变，可以按模型分辨率直接
重算焦距；垂直方向 960/640 与 544/360 差 0.7%，按等焦距处理。
"""

from __future__ import annotations

import math
from typing import Any, Iterable, Mapping, Optional, Sequence

import numpy as np

#: CARLA 相机系（x 前 / y 右 / z 上）→ 图像系（x 右 / y 下 / z 前）的换轴矩阵。
AXIS_SWAP = np.array(
    [
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """CARLA 欧拉角 → 相机三轴在 ego 系下的表示（3×3，列向量是轴）。

    校验点（可直接单测）：
    - ``(0, 0, 0)``  → 单位阵，光轴 ``+x``；
    - ``(0, 0, 90)`` → 光轴 ``+y``（车体右侧）；
    - ``(0, -90, 0)`` → 光轴 ``-z``（正下方），即 ``pitch`` 负值低头。
    """
    roll = math.radians(float(roll_deg))
    pitch = math.radians(float(pitch_deg))
    yaw = math.radians(float(yaw_deg))

    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(-pitch), math.sin(-pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float64)
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def intrinsics(fov_deg: float, width: int, height: int) -> np.ndarray:
    """水平 FOV + 图像尺寸 → 3×3 针孔内参。

    ``fov_deg`` 是**水平**视场角（CARLA camera 的 ``fov`` 就是这个口径）。
    主点取图像中心；宽高比失真由调用方按等焦距处理。
    """
    if width <= 0 or height <= 0:
        raise ValueError("图像宽高必须为正数，得到 %dx%d" % (width, height))
    fov = float(fov_deg)
    if not 0.0 < fov < 180.0:
        raise ValueError("fov_deg 必须在 (0, 180) 内，得到 %r" % (fov_deg,))
    focal = (width / 2.0) / math.tan(math.radians(fov) / 2.0)
    return np.array(
        [
            [focal, 0.0, width / 2.0],
            [0.0, focal, height / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def extrinsics(spec: Any) -> np.ndarray:
    """``CameraSpec`` → ego 系到图像系的 4×4 外参。"""
    rotation = rotation_matrix(spec.roll_deg, spec.pitch_deg, spec.yaw_deg)
    to_image = AXIS_SWAP @ rotation.T
    translation = np.array(
        [float(spec.x_m), float(spec.y_m), float(spec.z_m)], dtype=np.float64
    )
    offset = -to_image @ translation
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = to_image
    matrix[:3, 3] = offset
    return matrix


def projection_matrix(
    spec: Any,
    *,
    output_width: Optional[int] = None,
    output_height: Optional[int] = None,
) -> np.ndarray:
    """单路相机的 ``lidar2img``（4×4）：``ego`` 齐次点 → 像素齐次坐标。

    ``output_width/height`` 是**模型实际吃进去的图像尺寸**，默认取 spec 上的
    传感器分辨率。图像被缩放时焦距与主点要跟着换，否则投出来的像素会偏。
    """
    width = int(output_width if output_width is not None else spec.width)
    height = int(output_height if output_height is not None else spec.height)
    k = intrinsics(spec.fov_deg, width, height)
    e = extrinsics(spec)
    k4 = np.eye(4, dtype=np.float64)
    k4[:3, :3] = k
    return k4 @ e


def projection_matrices(
    specs: Sequence[Any],
    *,
    camera_order: Iterable[str],
    camera_id_map: Mapping[str, str],
    output_width: Optional[int] = None,
    output_height: Optional[int] = None,
) -> np.ndarray:
    """按模型的相机通道顺序拼出 ``(1, N, 4, 4)`` 的投影矩阵块。

    Args:
        specs: ``CameraSpec`` 序列（``camera_id`` 是**传感器**名，如 ``left_front``）。
        camera_order: 模型要的通道顺序（**位置名**，如 ``front`` / ``front_left``）。
        camera_id_map: 位置名 → 传感器 ``camera_id``。用的是适配器侧那份
            ``UNIDRIVEVLA_CAMERA_MAP``，不在这里另写一套。
        output_width/output_height: 模型输入分辨率。

    Raises:
        ValueError: 有位置名在 specs 里找不到对应 sensor，或 specs 缺某一路。
    """
    by_id = {}
    for spec in specs:
        by_id[str(spec.camera_id)] = spec

    matrices = []
    missing = []
    for position in camera_order:
        sensor_id = camera_id_map.get(position)
        if sensor_id is None:
            missing.append("%s(无映射)" % position)
            continue
        spec = by_id.get(sensor_id)
        if spec is None:
            missing.append("%s→%s(无规格)" % (position, sensor_id))
            continue
        matrices.append(
            projection_matrix(
                spec, output_width=output_width, output_height=output_height
            )
        )
    if missing:
        raise ValueError("投影矩阵缺相机：%s" % ", ".join(missing))
    if not matrices:
        raise ValueError("投影矩阵为空：至少需要一路相机")
    return np.stack(matrices, axis=0)[None, ...]


__all__ = [
    "AXIS_SWAP",
    "extrinsics",
    "intrinsics",
    "projection_matrices",
    "projection_matrix",
    "rotation_matrix",
]
