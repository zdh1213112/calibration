# 机械臂手眼标定

用 RealSense 彩色图像、棋盘格和机械臂 TCP 位姿求解相机外参。可以先用仓库里的 10 组样例离线跑通，再接入设备。离线计算不依赖相机、机械臂 SDK 或图形桌面。

## 1. 安装与样例

推荐使用 Linux 和 Python 3.10。通过当前仓库页面的「Code」按钮复制克隆地址，用 `git clone` 克隆后进入仓库根目录。使用独立环境可避免已有 OpenCV 和 Qt 包冲突。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
handeye solve --folder data/calib_20260430 --type eye_in_hand \
  --chess-x 11 --chess-y 8 --chess-len 25
```

预期识别 10 组，平移约为 `[-10.1, -99.2, 47.0]` mm。不同 OpenCV 版本会有小幅差异。样例用于检查流程，实际设备需要单独采集。也可以用 `python -m handeye` 代替 `handeye`。

## 2. 确定安装方式

| 模式 | 相机 | 棋盘格 | 输出矩阵 |
| --- | --- | --- | --- |
| `eye_in_hand` 眼在手上 | 固定在末端 | 固定在工作台 | RGB 相机 → TCP |
| `eye_to_hand` 眼在手外 | 固定在外部 | 固定在末端 | RGB 相机 → 基座 |

位姿统一为 TCP 相对基座的位姿。整组采集保持工具、用户坐标系和相机安装关系一致。使用自定义用户坐标系时，计算中的基座就是该参考系。

## 3. 连接设备并采集

在有桌面的电脑上安装采集依赖。按实际控制器 IP 或服务地址选择一条命令。

```bash
python -m pip install -e '.[capture]'
handeye capture --robot dobot --address 192.168.5.102
```

| 适配器 | 地址示例 | 前提 |
| --- | --- | --- |
| `dobot` | `192.168.5.102` | Nova 5 控制器使用 TCP/IP 模式，Dashboard 端口 29999，GetPose 返回 mm 和度 |
| `franka` | `http://127.0.0.1:5000` | 自备 HTTP 服务，POST /getpos_euler 返回 `{"pose":[x,y,z,rx,ry,rz]}`，单位 m、rad |
| `jaka` | `10.5.5.100` | 需要匹配系统和 Python ABI 的 jkrc.so、libjakaAPI.so。默认读取当前目录下的 model/，可设置环境变量 JAKA_SDK_DIR |
| `xarm` | `192.168.1.200` | 另装 `python -m pip install -e '.[capture,xarm]'` |

### 选择 RealSense

可在接入机械臂前单独检查相机。下列命令只列出设备型号、序列号和 SDK 提供的 BGR8 彩色模式，不开流。

```bash
handeye cameras
```

通用采集窗口和 Nova 5 专用控制面板共用相机选择栏。通用窗口只读取机械臂位姿，不发送运动指令。采集只使用 RGB，默认 1280×720、30 fps。

- **未检测到设备**时，检查 USB 连接并点击“刷新设备”。相机未开启时无法保存。
- **只有一台**且支持请求的模式时自动开启。模式不支持时从下拉框选择可用的分辨率和帧率，再点击“开启相机”。
- **多台设备**按序列号选择。也可用 `handeye capture --robot dobot --address 192.168.5.102 --serial 你的序列号` 或 `python get_data_dobot_nova5_qt.py 192.168.5.102 --serial 你的序列号` 直接指定。通用命令还支持 `--width`、`--height` 和 `--fps`。
- **换相机或模式**前先点“关闭相机”。重新开流会建立新的采集目录。设备断开或预览连续 3 秒无帧时会停止采集，重新插入后点击“刷新设备”。程序优先恢复上一次选择的序列号和模式，找不到时等待手动选择。
- `calib_para.txt` 和求解后的 `calib_result.json` 包含实际开流的型号、序列号、分辨率及帧率。旧数据缺少这些字段仍可计算。

### 采集步骤

1. 将平整的棋盘格固定好，实测单格边长。保证每张图都能看到完整棋盘格，避免反光和模糊。
2. 使用示教器调整姿态，等机械臂和画面稳定后点击“保存数据”。图像和位姿按顺序读取，移动中采集会产生时间误差。
3. 建议采集 20～30 组，覆盖视野中心和边缘，绕至少两个不平行的轴做明显旋转。只平移无法求解。
4. 记下相机栏或终端中的目录。每次成功开流都会新建 `data/calib_日期_时间_微秒/`，也可用 `--root` 改存储位置。

## 4. 计算和检查外参

将示例路径换成本次采集目录。以下是相机安装在机械臂末端时的命令。固定相机使用 `--type eye_to_hand`。

```bash
handeye solve --folder data/calib_20260430 --type eye_in_hand \
  --chess-x 11 --chess-y 8 --chess-len 25 --debug
```

`--chess-x` 和 `--chess-y` 是横、纵**内角点数**。例如 12×9 个方格对应 11×8 个内角点。`--chess-len` 是单格边长，单位 mm。默认值对应样例，使用 [其他标定板](docs/assets/) 时请按实物调整。

默认写入 `outputs/<采集目录名>/<模式>/`。同名结果会更新，比较多组参数时用 `--output` 分开保存。

- `calib_result.txt` 为逗号分隔的 4×4 齐次矩阵，左乘 RGB 光学坐标系下的列向量 `[x, y, z, 1]ᵀ`，平移和点坐标均以 mm 表示。
- `calib_result.json` 记录矩阵、坐标变换方向、棋盘参数和有效样本编号。
- `--debug` 生成 `debug_view/`。检查各图角点起点和方向是否对应同一个实体角点，尤其注意对称棋盘的 180° 歧义。

用未参与求解的姿态验证。眼在手上时，将棋盘格角点依次转换到 TCP 和基座，同一固定角点在基座中的位置应保持一致。眼在手外时，将角点转换到基座再用当前 TCP 位姿的逆矩阵转换到末端，检查它在末端坐标系下的位置是否稳定。结果用于控制前需独立实测。

## 开发与兼容

- [增加机械臂适配器及数据格式](docs/adapters.md) · [历史坐标系示意图](docs/legacy.md)
- `handeye/` 包含命令行、RealSense、采集窗口、数据保存和离线计算。机械臂适配器在 `handeye/robots/`。运行 `python -m unittest discover -s tests -v` 完成离线回归，安装采集依赖后也会运行模拟窗口测试。
- `get_data_dobot_nova5.py`、`get_data_franka.py`、`get_data_jaka.py` 和 `data/get_data_xarm.py` 转到通用采集窗口。xArm 旧路径不再自动使能或点动。历史控制和 LeRobot 代码在 `extras/`，不参与安装。
- `get_data_dobot_nova5_qt.py IP` 保留带运动控制的 Nova 5 采集界面。`dobot_nova5_tcp_qt.py` 为独立控制面板。这两个入口可发送运动指令，反馈端口为 30004。
- 旧命令 `python cal_cali.py --folder 路径 --type eye_in_hand` 默认把结果和预览写回数据目录。省略目录会选择最新有位姿记录的目录，省略模式默认为眼在手外。历史别名 `eye_on_hand` 仍按 `eye_to_hand` 处理。新命令要求显式指定目录和模式。
