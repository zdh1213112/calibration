# 接入新的机械臂

在 `handeye/robots/` 增加模块。每个适配器负责连接、读取位姿、单位和坐标系转换、释放连接。导入模块时不应连接硬件。把厂商 SDK 的导入写在工厂内部，其他人仍能单独运行离线标定。

以下伪代码中的 SDK 接口需按实际厂商替换。假设设备返回米和外旋 XYZ 欧拉角（度）。

```python
from contextlib import contextmanager
from math import radians

@contextmanager
def myarm(address):
    from vendor_sdk import Client

    arm = Client(address)
    def read_pose():
        status, values = arm.get_tcp_pose()
        if status != 0:
            raise RuntimeError(f"读取失败 {status}")
        x, y, z, rx, ry, rz = values
        return [1000*x, 1000*y, 1000*z, radians(rx), radians(ry), radians(rz)]

    try:
        yield read_pose
    finally:
        arm.disconnect()
```

1. 在 `handeye/robots/__init__.py` 导入工厂，添加 `ROBOTS["myarm"] = myarm`。按需在 pyproject.toml 的 optional-dependencies 声明 SDK。
2. 运行 `handeye capture --help` 确认名称，随后用 `handeye capture --robot myarm --address 控制器地址` 采集。
3. 用已知位姿测试单位和旋转顺序，模拟断线验证失败时不会写入样本。最后用独立姿态验证实际坐标变换。

## 位姿约定

`read_pose()` 返回 6 个有限数值 `[x, y, z, rx, ry, rz]`，表示 **TCP 到基座** 的变换。平移使用毫米，角度使用弧度。旋转矩阵为 `Rz(rz) @ Ry(ry) @ Rx(rx)`，对应 SciPy 的 `Rotation.from_euler("xyz", angles)`。如果 SDK 返回旋转向量、四元数或反向变换，应先按厂商约定转换。两种模式的求解器都接收同一格式，适配器无需按模式求逆。

## 离线导入其他相机数据

每组数据独占一个文件夹，图像为原始分辨率的 RGB 彩色 PNG。图片和位姿按数字编号配对，缺少位姿或角点检测失败的图像会跳过。不可在同组中混用不同的内参、图像裁剪方式、TCP 或参考坐标系。

- `0.png`、`1.png` 等对应 `xarm_data.txt` 中的编号。这个历史文件名适用于所有机械臂，每行例如 `0:[420.0, 15.0, 630.0, 0.12, -0.5, 1.2]`。
- `calib_para.txt` 每行一个键值，以下仅为格式示例。使用与彩色图像匹配的 OpenCV 针孔模型内参和畸变系数。鱼眼等其他模型需预先矫正并更新内参。

```text
fx:653.56
fy:651.95
ppx:641.70
ppy:363.26
width:1280
height:720
angle_unit:rad
dist_coeffs:0,0,0,0,0
```

旧数据可省略分辨率和畸变系数，缺失畸变系数时会警告并按零畸变处理。旧文件未注明角度单位时会按原有规则逐行推断，较小的度数可能被误解为弧度。导入已有数据时建议写明 `angle_unit:rad` 或 `angle_unit:deg`。
