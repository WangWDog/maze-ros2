# TurtleBot 4 迷宫巡检

仅用于 Gazebo 仿真。需要 Ubuntu 24.04、ROS 2 Jazzy、TurtleBot 4 Gazebo 仿真包（含 maze 世界）、Nav2、opennav_docking、SLAM Toolbox、Cyclone DDS、Python 3 与 NumPy、SciPy、Matplotlib、PyYAML、Pillow。使用系统安装的模型和控制插件。A* 迁移自 ros2_ws8，许可见 maze_lab/LICENSE.ws8。

在 WSL 的新目录克隆本仓库为 ~/ros/turtlebot4_warehouse_ws，进入仓库根目录。各命令串行执行。

```bash
source environment.sh
chmod +x tools/gz
bash maze_lab/lab.sh init
bash maze_lab/lab.sh doctor
cd maze_lab
mkdir -p docking/experiment
python3 docking/setup.py
cd ..
bash maze_lab/lab.sh trial astar RPP
LAB_DOMAIN=95 bash maze_lab/patrol_run.sh docking/experiment/A maps/maze-slam.yaml navfn RPP
LAB_DOMAIN=96 bash maze_lab/docking/run.sh docking/experiment/Bv1 maps/maze-slam.yaml navfn RPP
```

后两轮将 A 和 Bv1 分别换成 A2、Bv2 和 A3、Bv3。进入 maze_lab 后执行 python3 docking/analyze.py。输出目录须未使用，分析会更新 evaluation 中的汇总。自动建图执行 bash maze_lab/lab.sh mapping。全图任务按 patrol/stations.json 顺序执行。控制台单独部署，见 maze-console。
