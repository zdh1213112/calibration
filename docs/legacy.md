> 历史坐标系示例。当前用法和数据目录请参见 [项目首页](../README.md)。

1. 棋盘格标定版生成网站
https://calib.io/pages/camera-calibration-pattern-generator

2. 眼在手外验证方法
<p align="center">
  <img src="assets/Franka.png" alt="Demo" width="80%" />
</p>
绘制当前的相机坐标系和基座坐标系，当前为:
<p align="center">
  <img src="assets/eye_on_hand.png" alt="Demo" width="50%" />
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
  <img src="assets/eye_in_hand.png" alt="Demo" width="50%" />
</p>
