# 04 · 键盘遥控：让机器人动起来

> **目标**：用键盘控制底盘前进 / 后退 / 原地转向，验证差速控制器整条链路
> （`cmd_vel` → `diff_drive_controller` → 轮子关节 → 里程计）。
>
> **前置**：[仿真能启动、两个控制器 active](#0-前置检查)。
> **产物**：`scripts/keyboard_teleop.py`、`CMakeLists.txt` 里的安装规则。
>
> 控制器从零建立、排错和调参的完整过程见
> [05 · 控制器建立全记录](05-controller-build-log.md)。

---

## 0. 前置检查

先启动仿真：

```bash
cd ~/caogao/3d_slam
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robocon_sim simulation.launch.py
```

另开终端确认控制器已经起来：

```bash
ros2 control list_controllers
```

期望两个控制器都是 `active`：

```
joint_state_broadcaster  joint_state_broadcaster/JointStateBroadcaster  active
diff_drive_controller    diff_drive_controller/DiffDriveController      active
```

> 如果这里报 `Failed to load system plugin [libign_ros2_control-system.so]`、
> 两个 spawner 一直 `waiting for service /controller_manager/list_controllers`，
> 说明 Gazebo 找不到 `ign_ros2_control` 插件——Fortress 读的是
> `IGN_GAZEBO_SYSTEM_PLUGIN_PATH`，而 `gz_ros2_control` 的环境钩子只设置了
> 新名字 `GZ_SIM_SYSTEM_PLUGIN_PATH`。`simulation.launch.py` 里已补上两个变量。

---

## 1. 控制话题：`cmd_vel_unstamped`，不是 `cmd_vel`

`diff_drive_controller` 用一个**私有话题**接收速度指令，名字取决于
`config/ros2_controllers.yaml` 里的 `use_stamped_vel`：

| `use_stamped_vel` | 订阅的话题 | 消息类型 |
|---|---|---|
| `false`（本项目） | `/diff_drive_controller/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` |
| `true` | `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` |

**最容易踩的坑**：想当然往 `/cmd_vel` 或 `/diff_drive_controller/cmd_vel` 发，
控制器根本没订阅，轮子当然不动，而且不会报错。

随时用这条命令核对真实话题名：

```bash
ros2 topic list | grep diff_drive
```

本项目实测输出：

```
/diff_drive_controller/cmd_vel_unstamped
/diff_drive_controller/odom
/diff_drive_controller/transition_event
```

---

## 2. 新增文件

### `scripts/keyboard_teleop.py`

键盘 → `Twist` 的 ROS 2 节点，核心逻辑：

- **按住才走，松开自动停**。终端只能收到 keydown，收不到 keyup；
  按住按键时终端会以 ~20–33 Hz 自动重复发送同一个字符，松开就停止。
  节点记录「最近一次按键时间」，超过 `hold_timeout`（默认 0.6 s）
  没有新按键就判定为松开并停车；
- 以 20 Hz 固定频率发布，原因是控制器有 `cmd_vel_timeout`（默认 0.5 s），
  不持续发就会被判为指令过期并自动停车；
- 节点显式使用**真实时间**（`use_sim_time = False`）。否则 Gazebo 暂停时，
  定时器跟着仿真时钟停掉，键盘就没反应了；
- 退出（Ctrl+C）前补发一次零速度，避免机器人继续跑。

按键表：

| 键 | 作用 |
|---|---|
| `w` / `s` | 按住前进 / 后退，松开停 |
| `a` / `d` | 按住左转 / 右转，松开停 |
| 空格 | 立即停车 |
| `+` / `-` | 线速度、角速度整体缩放（0.1x ~ 2.0x） |
| Ctrl+C | 退出 |

可调参数（`--ros-args -p 名字:=值`）：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `topic` | `/diff_drive_controller/cmd_vel_unstamped` | 发布话题 |
| `linear_speed` | `0.3` | 基础线速度 m/s |
| `angular_speed` | `0.8` | 基础角速度 rad/s |
| `publish_rate` | `20.0` | 发布频率 Hz，需大于 `1/cmd_vel_timeout` |
| `hold_timeout` | `0.6` | 松开判定时间 s；调大更「粘」，调小停车更灵敏 |
| `speed_scale_step` | `0.1` | 每次 ± 的缩放步长 |
| `min_speed_scale` / `max_speed_scale` | `0.1` / `2.0` | 缩放上下限 |

> 某些终端（或远程 SSH、tmux 配置）会关闭按键自动重复，此时按住也会在
> `hold_timeout` 后停下。需要的话把 `hold_timeout` 调大，或关掉该终端的
> 「禁用按键重复」设置。

### `CMakeLists.txt` 安装规则

脚本必须安装成可执行文件，`ros2 run` 才能找到：

```cmake
install(PROGRAMS
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME keyboard_teleop
)
```

改完重新编译：

```bash
cd ~/caogao/3d_slam
colcon build --packages-select robocon_sim
source install/setup.bash
```

---

## 3. 运行

```bash
# 终端 1：仿真（保持运行）
ros2 launch robocon_sim simulation.launch.py

# 终端 2：键盘遥控
ros2 run robocon_sim keyboard_teleop
```

启动后终端会打印按键说明；按 `w` 机器人前进，状态行会实时显示当前速度：

```
当前: 线速度 +0.30 m/s  角速度 +0.00 rad/s  速度倍率 1.0x
```

自定义速度：

```bash
ros2 run robocon_sim keyboard_teleop --ros-args \
  -p linear_speed:=0.2 \
  -p angular_speed:=0.6
```

---

## 4. 实现要点（自己写同类节点时注意）

1. **必须用真实终端运行，不能用 launch 启动。**
   launch 启动的子进程拿不到终端 stdin，键盘输入无效。所以这里没有写
   `teleop.launch.py`，只能 `ros2 run`。

2. **终端模式用 `tty.setcbreak(fd, termios.TCSANOW)`。**
   默认的 `tty.setcbreak` 用 `TCSAFLUSH`，会把进入程序前已经按下的键丢掉；
   `TCSANOW` 立即生效、不丢输入。同时保留 `ISIG`，Ctrl+C 仍是正常信号。

3. **发布频率要高于控制器超时。**
   `cmd_vel_timeout` 默认 0.5 s，20 Hz 发布有 10 倍余量。

4. **不要用 `/cmd_vel`。** 见第 1 节。

5. **终端没有 keyup，所以「按住」靠按键自动重复实现。**
   松开后最多 `hold_timeout` 秒才停；想要更跟手可以调小，但调得比终端
   自动重复间隔还小会导致移动断续。

---

## 4.5 底盘能正常应答的前提（已在本项目中配置）

遥控只是指令源；如果车能收到指令却走不直 / 转不动，问题在底盘配置：

| 配置 | 位置 | 作用 |
|---|---|---|
| 左右轮分组按 FK 实测 | `config/ros2_controllers.yaml` | `joint3_3_2/joint5_3_2` 在 `base_link` x<0 侧为左，`joint3_2_2/joint5_2_2` 为右。配成前后对角会导致差速方向全错 |
| `base_footprint` 中间坐标系 | `simulation.launch.py` + yaml | CAD 的 `base_link` 是 +Y 朝车头；绕 Z 转 −90° 得到 REP-103 的 +X 朝前 |
| 转向关节锁死 | `steering_locker`（位置控制器） | 四个转向关节是自由铰链，不锁会自己摆动 |
| 各向异性摩擦 | `build_sim_sdf()` 注入 `fdir1` | 四轮平行结构，各向同性摩擦无法原地转向（`mu=1, mu2=0.05`） |
| 生成点周围留空 | launch 的 `-x/-y` | 原出生点 `(0, −4.6)` 前方 0.24 m 就是 0.6 m 高的平台侧壁，会「顶墙空转」。现改为 `(4.5, −4.6)` |

> 排查口诀：**轮子在转但车不动 → 先看有没有被挡住**（`ign model -m br -p`
> 对比位置）；**能直行不能转 → 查各向异性摩擦**；**转向方向反 → 查左右轮分组**。

---

## 5. 验收

### 检查 1：机器人真的动了

按住 `w` 约 3 秒（或直接发指令），对比**仿真里的真实位姿**，不要只看里程计
（编码器在打滑/顶墙时也会累积）：

```bash
ign model -m br -p
```

期望沿车头方向前进约 0.9 m（0.3 m/s × 3 s）；实测直线段 4 s 走了 1.69 m。

### 检查 2：原地转向

```bash
ros2 topic pub -r 20 /diff_drive_controller/cmd_vel_unstamped \
  geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

`ign model -m br -p` 的 yaw 应约 +1.5 rad/3 s；实测 4 s 为 +1.99 rad。

### 检查 3：松开按键自动停

按住 `w` 两秒后松开，约 0.6 s 内车会停，位置不再变化。

### 检查 4：不按键时状态为 0

```bash
ros2 topic echo /diff_drive_controller/cmd_vel_unstamped --once
```

松键后应看到 `linear.x: 0.0`、`angular.z: 0.0`，且持续以 20 Hz 发布。

### 检查 5：关节在转

```bash
ros2 topic echo /joint_states --once | grep -A2 joint3_2_2
```

前进时四个驱动轮 `joint3_2_2 / joint3_3_2 / joint5_2_2 / joint5_3_2`
的 `velocity` 应非零。

### 检查 6：TF 正常

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
```

移动时 `odom → base_footprint` 的平移会随里程计变化。

---

## 6. 常见问题

| 现象 | 原因 | 解决 |
|---|---|---|
| 轮子不动，但节点没报错 | 发到了 `/cmd_vel` 或 `/diff_drive_controller/cmd_vel` | 用 `cmd_vel_unstamped`，见第 1 节 |
| `ros2 run` 一启动就退出 | 在 launch 或非终端环境里运行，stdin 不是 TTY | 在真实终端中运行 |
| 按住键却走一下就停 | 终端关闭了按键自动重复，或 `hold_timeout` 太小 | 调大 `hold_timeout`；检查终端按键重复设置 |
| 松键后还会多走一段 | `hold_timeout` 比终端重复间隔大 | 调小 `hold_timeout`（默认 0.6 s） |
| 发布频率低于 `cmd_vel_timeout` 也会停 | `cmd_vel_timeout` 默认 0.5 s | 提高 `publish_rate` 或持续发布 |
| Gazebo 暂停时按键无反应 | 节点误用了 `use_sim_time` | 保持 `use_sim_time = False` |
| 能启动但看不到按键说明 | 输出被日志覆盖 | 用 `--log-level warn` 降低 ROS 日志噪声 |
| 转向方向反了 | `left/right_wheel_names` 配反 | 对照 `ros2_controllers.yaml` 检查左右轮 |
| 轮子转但车完全不动 | 前方被挡（如出生点正对平台侧壁），或驱动轮没接触地面 | `ign model -m br -p` 看位置是否变化；检查出生点 |
| 能直行、转不动 / 转向变成平移 | 各向同性摩擦锁死横向滑移 | 确认 `build_sim_sdf()` 的 `fdir1` 注入生效（用 `-file` 生成，而不是 `-topic`） |
| RViz RobotModel 部分 link 变红 / `No transform` | 被动关节没在 `<ros2_control>` 注册，`/joint_states` 里没有它们 | 给其余 11 个关节补只读 `state_interface`；`ros2 topic echo /joint_states --once` 应看到 **15** 个关节 |
| RobotModel 不显示但仿真正常 | `robot_description` 没发布或 QoS 不匹配 | `ros2 topic echo /robot_description --once \| head -1` 确认有内容 |

---

## 7. 后续：建图与导航的接入点

本节点只是一条手动指令源，后续两套代码接在同一条链路上：

```
导航/遥控指令源  →  /diff_drive_controller/cmd_vel_unstamped  →  底盘
                         ↑
          里程计 /diff_drive_controller/odom  +  TF odom→base_footprint
```

- **建图**：直接消费 `/diff_drive_controller/odom` 和雷达点云
  （当前经 bridge 发布到 `/points`，`sensor_msgs/PointCloud2`，frame `mid360_link`）；
  2D SLAM 需要先用 `pointcloud_to_laserscan` 转出 `/scan`。
- **导航**：Nav2 默认发 `/cmd_vel`，需要 remap 到
  `/diff_drive_controller/cmd_vel_unstamped`；遥控节点保留作手动接管，
  注意不要和 Nav2 同时发指令。

> 待补充：SLAM 与 Nav2 的 launch、参数与验收文档。

---

## 验收清单

- [ ] `ros2 run robocon_sim keyboard_teleop` 能打印按键说明
- [ ] `w/s` 前进后退、`a/d` 原地转向方向正确
- [ ] **按住才走，松手约 0.6 s 内自动停车**
- [ ] 空格能立即停车
- [ ] `+/−` 速度倍率生效
- [ ] 按住 `w` 3 秒，真实位姿前进约 0.9 m
- [ ] 纯角速度指令能原地偏航（不跑偏）
- [ ] Ctrl+C 退出后机器人停车
- [ ] `/joint_states` 包含 **15** 个关节，RViz RobotModel 无红色 link
