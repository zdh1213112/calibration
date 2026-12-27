# 机械臂手眼标定

用 RealSense 彩色图像、棋盘格和机械臂 TCP 位姿求解相机外参。可以先用仓库里的 10 组样例离线跑通，再接入设备。离线计算不依赖相机、机械臂 SDK 或图形桌面。

## 1. 安装与样例

推荐使用 Linux 和 Conda 或 Mamba。克隆仓库后进入根目录，首次运行时用 `environment.yml` 创建 Python 3.12 环境，再在该环境中安装项目。使用 Mamba 时可将下面的 `conda` 换成 `mamba`。

```bash
conda env create -f environment.yml
conda run -n robot-handeye bash scripts/install_conda_hooks.sh
conda activate robot-handeye
python -m pip install -e .
handeye solve --folder data/calib_20260430 --type eye_in_hand \
  --chess-x 11 --chess-y 8 --chess-len 25
```

预期识别 10 组，平移约为 `[-10.1, -99.2, 47.0]` mm。不同 OpenCV 版本会有小幅差异。样例用于检查流程，实际设备需要单独采集。也可以用 `python -m handeye` 代替 `handeye`。

以后打开新终端只需 `conda activate robot-handeye`。也可用 `conda run -n robot-handeye handeye --help` 直接执行。环境激活时会禁用用户级 Python 包，并临时清空 `PYTHONPATH` 和 `LD_LIBRARY_PATH`，避免 ROS 的 Python 包和 Pinocchio 库干扰标定。执行 `conda deactivate` 后恢复原设置。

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
| [`elite-cs66`](#elite-cs66) | `192.168.1.200` | 安装子模块 libpyelite，控制器 RTSI 端口 30004 可达 |
| `franka` | `http://127.0.0.1:5000` | 自备 HTTP 服务，POST /getpos_euler 返回 `{"pose":[x,y,z,rx,ry,rz]}`，单位 m、rad |
| `jaka` | `10.5.5.100` | 需要匹配系统和 Python ABI 的 jkrc.so、libjakaAPI.so。默认读取当前目录下的 model/，可设置环境变量 JAKA_SDK_DIR |
| `xarm` | `192.168.1.200` | 另装 `python -m pip install -e '.[capture,xarm]'` |

### Elite CS66

从仓库根目录、已激活的虚拟环境中运行。使用 Linux、Python 3.10～3.13、CMake ≥ 3.18 和 C++17 编译器。仅 CS66 需要编译此 SDK。主仓库锁定了 `third_party/libpyelite` 的版本，下面的 Git 命令也会用 HTTPS 拉取它的嵌套 SDK。

```bash
git -c 'url.https://github.com/.insteadOf=git@github.com:' submodule update --init --recursive third_party/libpyelite
python -m pip install -e '.[capture]'
python -m pip install ./third_party/libpyelite
```

先将示例 IP 换成控制器的实际地址，在机械臂静止时读取一次实际 TCP，核对示教器上基座坐标系下的位置和姿态。再启动通用采集窗口。

```bash
export ELITE_IP=192.168.1.200
handeye pose --robot elite-cs66 --address "$ELITE_IP"
handeye capture --robot elite-cs66 --address "$ELITE_IP"
```

- `pose` 不启动相机。两个命令都只订阅 RTSI 输出，不使能、不调整工具、不发送运动命令。保存时若 0.5 秒内没有新的有效反馈，则跳过该次保存。
- **基座与法兰**：控制器返回活动 TCP 在基座下的位姿。若需要相机相对法兰的外参，在采集前确认活动工具相对法兰的位置和旋转偏移均为零。否则眼在手上标定结果为相机相对该 TCP 的外参。整组数据保持工具设置不变。
- 返回顺序为 `[x, y, z, roll, pitch, yaw]`。适配器将米换算为毫米，RPY 保持弧度，旋转顺序为 `Rz @ Ry @ Rx`。本项目直接使用控制器欧拉角，不经过运动规划器的旋转向量转换。
- 若已加载 ROS，出现 `libpinocchio` 或 `undefined symbol` 错误，请在未加载 ROS 的终端激活环境，或在上述命令前加 `env -u LD_LIBRARY_PATH -u PYTHONPATH`。这样只影响当前命令。
- 安装后可用 `TEST_ELITE_RTSI=1 python -m unittest discover -s tests -p test_elite_loopback.py -v` 验证真实 SDK 与本机模拟控制器的连接。此测试需要本机回环端口 30004 空闲，不访问外部设备。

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

### 通用窗口操作

![通用采集窗口使用样例数据回放](docs/assets/capture-window.jpg)

1. 固定棋盘格，按安装方式选择模式。默认眼在手上，横纵内角点为 11 × 8，单格边长为 25 mm。按实物核对参数，首张保存后本组设置锁定。工具备注可留空，填写 Tool 0 或 Tool 1 只作记录。请在示教器上确认当前活动 TCP。
2. 预览可旋转、显示十字线、角点和坐标轴。右侧显示活动 TCP 相对基座的位姿，位置为 mm，RPY 显示为度，文件中仍用弧度。棋盘格深度取原点在相机光轴上的 Z 值，清晰度适合在相同相机和分辨率下比较。
3. 使用示教器调整姿态，等机械臂和画面稳定后按 **空格** 或点“保存数据”。保存会重新读取原图和位姿，旋转和叠加只影响预览。图像和位姿按顺序读取，移动中采集会产生时间误差。
4. **未识别、偏模糊、靠边、重投影偏高、位姿变化或接近已有姿态都只提示，仍可保存。** 缺少图像或有效位姿时不会新增配对。预览采用快速检测，缩略图显示原图复查结果。复查完成后双击缩略图可切换检测图和原图，悬停查看位姿。
5. **Ctrl+Z** 排除最后一组保留的样本，也可选中缩略图后点“排除所选”或“恢复所选”。操作只影响计算，原图和位姿始终保留。每次开流新建 `data/calib_日期_时间_微秒/`，可用 `--root` 指定根目录。
6. 点击“开始标定”计算并保存结果。目标 25 组仅作参考，建议采集 20～30 组，覆盖视野中心和边缘。求解会跳过未能识别棋盘格的图像，至少需要 3 组有效配对，姿态要绕至少两个不平行的轴旋转。

通用窗口每次保存都会用原图生成对应的棋盘格检测图。例如 `0.png` 对应采集目录下的 `debug_view/vis_0.png`。识别成功时标出内角点、连线和坐标轴，未识别时标注 `NOT DETECTED`。关闭预览叠加或旋转预览不影响检测图，标定始终读取原图。

通用窗口在采集目录写入 `capture.json`，记录模式、棋盘格参数、工具备注、排除编号及样本信息。窗口和命令行计算均跳过排除的样本。Nova 5 专用运动控制窗口仍使用原来的采集操作。

## 4. 计算和检查外参

将示例路径换成本次采集目录。以下是相机安装在机械臂末端时的命令。固定相机使用 `--type eye_to_hand`。

```bash
handeye solve --folder data/calib_20260430 --type eye_in_hand \
  --chess-x 11 --chess-y 8 --chess-len 25 --debug
```

`--chess-x` 和 `--chess-y` 是横、纵**内角点数**。例如 12×9 个方格对应 11×8 个内角点。`--chess-len` 是单格边长，单位 mm。`handeye solve` 优先使用明确指定的棋盘参数，其余参数从 `capture.json` 读取。旧目录缺少该文件时默认使用样例的 11 × 8、25 mm。使用 [其他标定板](docs/assets/) 时请按实物调整。

默认写入 `outputs/<采集目录名>/<模式>/`。同名结果会更新，比较多组参数时用 `--output` 分开保存。

- `calib_result.txt` 为逗号分隔的 4×4 齐次矩阵，左乘 RGB 光学坐标系下的列向量 `[x, y, z, 1]ᵀ`，平移和点坐标均以 mm 表示。
- `calib_result.json` 记录矩阵、坐标变换方向、棋盘参数、有效样本编号和重投影 RMS（px）。平移和旋转 RMS 衡量本组样本中棋盘格在固定参考系下的离散程度，不能代替独立精度验证。
- 离线命令加 `--debug` 会在结果目录的 `debug_view/` 生成参与计算的样本检测图。检查各图角点起点和方向是否对应同一个实体角点，尤其注意对称棋盘的 180° 歧义。

用未参与求解的姿态验证。眼在手上时，将棋盘格角点依次转换到 TCP 和基座，同一固定角点在基座中的位置应保持一致。眼在手外时，将角点转换到基座再用当前 TCP 位姿的逆矩阵转换到末端，检查它在末端坐标系下的位置是否稳定。结果用于控制前需独立实测。

## 开发与兼容

- [增加机械臂适配器及数据格式](docs/adapters.md) · [历史坐标系示意图](docs/legacy.md)
- `handeye/` 包含命令行、RealSense、采集窗口、数据保存和离线计算。机械臂适配器在 `handeye/robots/`。运行 `python -m unittest discover -s tests -v` 完成离线回归，安装采集依赖后也会运行模拟窗口测试。
- `get_data_dobot_nova5.py`、`get_data_franka.py`、`get_data_jaka.py` 和 `data/get_data_xarm.py` 转到通用采集窗口。xArm 旧路径不再自动使能或点动。历史控制和 LeRobot 代码在 `extras/`，不参与安装。
- `get_data_dobot_nova5_qt.py IP` 保留带运动控制的 Nova 5 采集界面。`dobot_nova5_tcp_qt.py` 为独立控制面板。这两个入口可发送运动指令，反馈端口为 30004。
- 旧命令 `python cal_cali.py --folder 路径 --type eye_in_hand` 默认把结果和预览写回数据目录。省略目录会选择最新有位姿记录的目录，省略模式默认为眼在手外。历史别名 `eye_on_hand` 仍按 `eye_to_hand` 处理。新命令要求显式指定目录和模式。
