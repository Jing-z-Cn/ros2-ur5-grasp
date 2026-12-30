# ROS 2 机械臂抓取 · UR5 pick and place

UR5 机械臂在 Gazebo 仿真里完成一次抓取和放置:接近 → 下降 → 夹紧 → 抬起 → 搬运 → 放下 → 撤离。
方块靠夹爪接触夹起来,没有「吸附」或瞬移。

> OpenLabs 课程项目源码。你可以在自己的仓库里继续改。

## 目录

| 位置 | 内容 |
|---|---|
| `src/ur5_grasp/ur5_grasp/learner.py` | 六个末端位置的路径规划 `plan_waypoints` |
| `src/ur5_grasp/ur5_grasp/kinematics.py` | 从官方 URDF 读取运动学链,数值求逆解 |
| `src/ur5_grasp/ur5_grasp/experiment.py` | 完整抓放流程:夹爪、轨迹、阶段日志 |
| `src/ur5_grasp/config/` | 场景、夹爪模型、运动参数 |
| `src/ur5_lab/` | 启动入口和一个关节轨迹示例 |

## 运行

需要 Linux、ROS 2、Gazebo(`gz`),以及 `ur_simulation_gz`、`ros_gz_bridge`、`control_msgs`、`xacro`、`numpy`、`scipy`。
在已加载 ROS 2 环境的终端里:

```bash
colcon build
source install/setup.bash
ros2 launch ur5_grasp grasp.launch.py
```

没有图形界面时加 `gui:=false`。

只检查路径规划,不需要安装 ROS:

```bash
cd src/ur5_grasp/test
PYTHONPATH=.. python3 -m unittest test_lesson
```

## 可以动手改的地方

改 `src/ur5_grasp/config/grasp.yaml` 后重新构建并运行:

- `motion_seconds`:每段运动的时间,2 到 15 秒
- `close_position`:夹爪闭合量;设为 `0` 就是不闭合,可以看到抓取失败
- `clearance`:抬升高度,0.06 到 0.3 米

## 范围

方块位置是已知的,没有视觉识别,也没有通用碰撞规划。轨迹只适用于这个固定的仿真场景,不要直接用在真实机械臂上。
