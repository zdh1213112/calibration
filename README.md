1. 棋盘格标定版生成网站
https://calib.io/pages/camera-calibration-pattern-generator

2. 眼在手外验证方法
<p align="center">
  <img src="data/Franka.png" alt="Demo" width="80%" />
</p>
绘制当前的相机坐标系和基座坐标系，当前为:
<p align="center">
  <img src="data/eye_on_hand.png" alt="Demo" width="50%" />
</p>

* 找出基座坐标系下相机坐标系的值，当前状态下，是[-z,x,-y],
* 相机坐标系需要从[x,y,z]转化为[-z,x,-y],故旋转矩阵是[0,0,-1],[1,0,0],[0,-1,0]，即RT*cam = base,
* 同样的，对于xyz,转换时是先旋转，后平移，需要从机械臂坐标系出发，x+932,y+50,z+191,
* 故最终的标定矩阵为[[0,0,-1,932],[1,0,0,50],[0,-1,0,191],[0,0,0,1]]

3. 眼在手上验证方法
找到任意姿态，通过get_pos获取当前的机械臂末端矩阵，如当前姿态下，RT_end_to_base = [[1,0,0],[0,-1,0],[0,0,1]]，所以末端的坐标系相对于基座，是[x,-y,-z]
根据相对关系，可以求解出相机相对于基座的关系，是[]
从而回到眼在手外的问题，可以计算出从末端运动到相机，该如何运动，xyz的值要从末端出发

<p align="center">
  <img src="data/eye_in_hand.png" alt="Demo" width="50%" />
</p>

4. Nova 5 眼在手外标定

- 采集程序: `python get_data_dobot_nova5.py 192.168.5.1` #替换成你自己的真实ip 
- 默认使用 `model/calib_franka.ui` 界面，操作方式与 `franka/jaka` 一致：
  - `开启相机`：打开 RealSense 预览
  - `保存数据`：保存当前 RGB 图像和 Nova 5 当前 TCP 位姿
- 采集数据保存在 `data/calib_当天日期/`
  - 图片: `0.png, 1.png, ...`
  - 位姿: `xarm_data.txt`
  - 相机内参: `calib_para.txt`
- Nova 5 的 `GetPose()` 返回姿态是角度，采集脚本内部已自动转为弧度后再保存
- 新采集的数据会在 `calib_para.txt` 中额外保存 `dist_coeffs`，标定脚本会优先使用真实畸变参数；旧数据如果没有该字段，会回退为零畸变模型
- 计算标定:
  - 眼在手外: `python cal_cali.py --folder data/calib_20260424 --type eye_to_hand --chess-x 8 --chess-y 11 --chess-len 25`
  - 眼在手上: `python cal_cali.py --folder data/calib_20260424 --type eye_in_hand --chess-x 8 --chess-y 11 --chess-len 25`
  - 如果不传 `--folder`，默认自动选择最新的 `data/calib_*`
- 为兼容旧命令，`--type eye_on_hand` 会被自动视为 `eye_to_hand`，但后续建议不要再使用这个旧名字

5. Nova 5 使用前提

- 机械臂控制模式需切到 TCP/IP 模式
- 当前脚本通过 `29999` 端口调用 Dashboard 接口读取 `GetPose()`
- 如 `Tool` 或 `User` 坐标系不是默认 `0`，请先在控制器里确认当前全局坐标系设置；本脚本默认读取全局用户/工具坐标系下的 TCP 位姿
