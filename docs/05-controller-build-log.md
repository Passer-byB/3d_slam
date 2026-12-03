# 05 · 从零建立控制器：完整操作记录与复盘

> 本文档按时间顺序记录「让机器人能受控移动」的全过程：每一步做了什么、
> 看到什么现象、为什么这么做、最终怎么验证。
> 适合作为 ros2_control + Gazebo 的入门复盘，也方便下次换机器人时照方抓药。
>
> 关联文档：[04 · 键盘遥控](04-teleop.md)

---

## 0. 先建立整体架构认识

```
┌────────────────────────── Gazebo（Ignition Fortress）──────────────────────────┐
│                                                                               │
│   physics 步进 ──► ign_ros2_control 插件（libign_ros2_control-system.so）      │
│                         │                                                     │
│                         ├─ 读取 robot_description 里的 <ros2_control> 硬件描述  │
│                         ├─ 在插件内部创建一个 controller_manager（ROS 节点）     │
│                         ├─ 加载 config/ros2_controllers.yaml 里的控制器          │
│                         └─ 每个物理步调用硬件的 read()/write()                   │
│                                                                               │
└───────────────────────────────────────────────────────────────────────────────┘
                                   ▲
                                   │ 控制器（JointStateBroadcaster / DiffDrive / ...）
                                   │ 由 ROS 侧的 spawner 进程加载、激活
                          ┌────────┴────────┐
                          │ spawner（ros2 run controller_manager spawner ...）│
                          └─────────────────┘
```

几个容易误解的点：

1. **不要另外启动 `ros2_control_node`。** 控制器管理器由 Gazebo 插件自己创建，
   再起一个会抢同一批控制器，典型报错 `Failed to configure controller`。
2. **spawner 只负责「加载 / 配置 / 激活」控制器**，它不是控制器本身。
3. **`<ros2_control>` 块决定哪些关节参与控制**：有 `command_interface` 的能接收指令，
   只有 `state_interface` 的只上报状态。
4. **URDF 只负责「长什么样 + 怎么连」，`config/*.yaml` 负责「怎么控」**。

本项目版本：Ubuntu + ROS 2 Humble，Gazebo Fortress（`ign gazebo` v6.18.0），
`ros2_control` 2.54.3，`ign_ros2_control` / `gz_ros2_control` 已安装。

---

## 1. 阶段一：控制器完全加载不出来

### 现象

`ros2 launch robocon_sim simulation.launch.py` 后：

```
[Err] [SystemLoader.cc:94] Failed to load system plugin
      [libign_ros2_control-system.so] : couldn't find shared library.
```

随后两个 spawner 一直刷：

```
[spawner_joint_state_broadcaster] waiting for service
  /controller_manager/list_controllers to become available...
```

`ros2 topic list` 里没有 `/diff_drive_controller/cmd_vel_unstamped`，
`ros2 control list_controllers` 报找不到 controller_manager。

### 排查过程

1. 确认库文件存在：`find /opt/ros/humble -name "libign_ros2_control-system.so"`
   → `/opt/ros/humble/lib/libign_ros2_control-system.so`，文件没问题。
2. 查环境变量：

   ```bash
   grep -rn "SYSTEM_PLUGIN_PATH" /opt/ros/humble/share/*/environment/*.dsv
   ```

   结果只有一条：

   ```
   /opt/ros/humble/share/gz_ros2_control/environment/gz_ros2_control.dsv:
     prepend-non-duplicate;GZ_SIM_SYSTEM_PLUGIN_PATH;/opt/ros/humble/lib
   ```

3. 结论：**Fortress 通过 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` 查找系统插件**，
   而 `gz_ros2_control` 包的环境钩子只写了 Garden 之后的新名字
   `GZ_SIM_SYSTEM_PLUGIN_PATH`。Fortress 读不到，于是「库明明在，但找不到」。

### 修复

在 `simulation.launch.py` 里显式设置两个变量（新老名字都设，方便日后升级）：

```python
gz_plugin_path = os.path.join(get_package_prefix('ign_ros2_control'), 'lib')

SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', gz_plugin_path),
SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', gz_plugin_path),
```

### 验证

日志出现：

```
[gz_ros2_control]: Loading controller_manager
[spawner_joint_state_broadcaster]: Configured and activated joint_state_broadcaster
[spawner_diff_drive_controller]: Configured and activated diff_drive_controller
```

`ros2 control list_controllers` 能看到 `active`。

> 顺带发现：如果从 VS Code 的 **snap 版集成终端**启动，rviz2 会崩：
> `libpthread ... undefined symbol __libc_pthread_init`。
> 原因是 snap 泄漏了 `GTK_PATH` / `GIO_MODULE_DIR` 等变量，指向 core20 的旧 glibc。
> 解决：启动前 `unset GTK_PATH GIO_MODULE_DIR GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR`。

---

## 2. 阶段二：RViz RobotModel 缺 link / 变红

### 现象

控制器 active 了，但 RViz 里 RobotModel 部分 link 报 `No transform`。

### 排查

```bash
ros2 topic echo /joint_states --once | sed -n '/name:/,/position:/p' | grep -c '^- '
```

结果 **4**，只有四个驱动轮。而 URDF 有 15 个可动关节。

### 原因

`joint_state_broadcaster` **只发布在 `<ros2_control>` 里注册过的关节**。
其余 11 个关节没有 `/joint_states` → `robot_state_publisher` 算不出它们的 TF。

### 修复

在 URDF 的 `<ros2_control>` 里给 11 个被动关节补上「只读」注册：

```xml
<joint name="joint1_1">
  <state_interface name="position"/>
  <state_interface name="velocity"/>
</joint>
```

只写 `state_interface`、不写 `command_interface` —— 它们只上报、不受控。

补齐的关节：
`joint1_1`、`joint2_1`、`joint3_1_1`、`joint3_2_1`、`joint3_3_1`、`joint4_1`、
`joint5_1_1`、`joint5_2_1`、`joint5_3_1`、`front_support_left_wheel_joint`、
`front_support_right_wheel_joint`。

### 验证

- `/joint_states` 里 15 个关节
- `tf2_echo base_link link1_1`、`tf2_echo base_link mid360_link` 都有结果
- RViz RobotModel 无红色 link

---

## 3. 阶段三：写键盘遥控节点

### 3.1 先确认指令话题

`diff_drive_controller` 的话题名由 `use_stamped_vel` 决定：

| `use_stamped_vel` | 话题 | 类型 |
|---|---|---|
| `false` | `/diff_drive_controller/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` |
| `true` | `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` |

第一版想当然写成 `/diff_drive_controller/cmd_vel`，实测话题根本不存在；
用下面的命令核对后改成 `cmd_vel_unstamped`：

```bash
ros2 topic list | grep diff_drive
```

### 3.2 节点要点

`scripts/keyboard_teleop.py`：

- 以 20 Hz 持续发布 `Twist`（`cmd_vel_timeout` 默认 0.5 s，不发就自动停）；
- `use_sim_time = False`：否则 Gazebo 一暂停，定时器也停，键盘无响应；
- `tty.setcbreak(fd, termios.TCSANOW)`：默认 `TCSAFLUSH` 会丢掉缓冲区里已按下的键；
- 退出前补发一次零速度；
- **必须用真实终端 `ros2 run`，不能通过 launch 启动**——launch 子进程拿不到 stdin。

### 3.3 安装

```cmake
install(PROGRAMS
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME keyboard_teleop
)
```

---

## 4. 阶段四：轮子能转，但「不好用」

这是耗时最长的一段，也是最有学习价值的一段。这里把踩过的坑按「发现顺序」列出。

### 4.1 排查方法论（重要）

不要只看里程计。`diff_drive_controller` 的 odom 是**用轮子编码器推算**的，
轮子打滑、悬空、顶墙时它照样「前进」。必须看仿真里的**真实位姿**：

```bash
ign model -m br -p          # 世界坐标下的真实位姿
ign model -m br -l <link> -p  # 某个 link 相对模型的位置（排查接触高度）
```

对比「odom 位移」和「真实位移」，差值就是打滑/被挡。

### 4.2 左右轮分组配成了「对角」

实测四个轮子相对 `base_link` 的位置：

| 关节 | (x, y) | 侧别 |
|---|---|---|
| joint3_2_2 | (+0.211, +0.225) | 一侧 |
| joint3_3_2 | (−0.211, +0.225) | 同侧 |
| joint5_2_2 | (+0.239, −0.225) | 另一侧 |
| joint5_3_2 | (−0.239, −0.225) | 另一侧 |

原 yaml：`left = [joint3_2_2, joint5_2_2]`、`right = [joint3_3_2, joint5_3_2]`，
把前后对角线当成了左右——控制器按差速公式算出来完全是错的。

### 4.3 CAD 的 `base_link` 是 +Y 朝车头

用 TF 量轮轴方向：

```bash
ros2 run tf2_ros tf2_echo base_link link3_2_2
```

发现四个轮子的旋转轴都沿 `base_link` 的 X 轴——说明车头是 `base_link` 的 **+Y**，
而 REP-103 / Nav2 / diff_drive 都要求本体坐标系 **+X 朝前**。

修复：插入中间坐标系（静态 TF，绕 Z 转 −90°）：

```
base_footprint --(yaw -90°)--> base_link
```

于是 `base_footprint +X = base_link +Y = 车头`，控制器 `base_frame_id` 改成
`base_footprint`。左右轮也按这个坐标系重新分组：

```yaml
left_wheel_names:  [joint3_3_2, joint5_3_2]   # base_link x<0
right_wheel_names: [joint3_2_2, joint5_2_2]   # base_link x>0
```

### 4.4 转向关节是自由铰链

四个转向关节（`joint3_2_1` 等）在 URDF 里是 revolute，但没有任何控制器，
物理上可以自由摆动——车一跑，轮子就在乱转。

修复：加一个位置控制器把它们锁在 0：

```yaml
controller_manager:
  ros__parameters:
    steering_locker:
      type: position_controllers/JointGroupPositionController

steering_locker:
  ros__parameters:
    joints: [joint3_2_1, joint3_3_1, joint5_2_1, joint5_3_1]
```

同时给这四个关节补 `command_interface position`，并在 launch 里加对应 spawner。

### 4.5 四个轮子的轴方向不一致

URDF 里的 `axis` 看起来是 `(0,1,0)` / `(0,-1,0)` 混用。经过父坐标系的 ±90° 旋转后，
**有两个轮子的转向其实是反的**，同一条指令会让它们互相打架。

对照旧项目验证过的 URDF：四个驱动轮统一 `axis xyz="0 1 0"`。

> 排查方法：把 URDF 转成 SDF 后，逐级合成父链旋转，看每个关节轴在模型系里的实际方向；
> 或者用 TF 量轮子的姿态。

### 4.6 轮子没真正压到地面（接触高度差 1–2 mm）

真实模型水平放置时，四个驱动轮最低点相差约 2 mm，前支撑小轮又比驱动轮低 1.3 mm，
结果只有后轮着地、其余轮子悬空/虚接触，轮子空转。

做的几何微调（都在 `urdf/br_gazebo.urdf`）：

| 调整 | 数值 | 原因 |
|---|---|---|
| 四个驱动轮轮心下移 | 3 mm | 让四轮都接触 |
| 前支撑小轮抬高 | 4 mm | 它们原本把车头撑起来，驱动轮够不到地 |
| `link4_1`（升降机构）碰撞体抬高 | 5 mm | 它的网格擦地，成为额外摩擦源 |

> 这部分是「模型→物理」的常见问题：CAD 是理想刚体，仿真有接触容差，
> 差 1–2 mm 就会让某些轮子不受力。先量清楚每个 link 的最低点，再动模型。

### 4.7 能直行、转不动（各向同性摩擦）

修完以上，直线正常，但 `angular.z` 只让车平移、不偏航。
原因是四个平行轮要偏航必须同时横向滑移，DART 默认各向同性摩擦（mu=1）
把横向滑移锁死。

修复：`fdir1` 各向异性摩擦——纵向 mu=1（抓地），横向 mu2=0.05（打滑）。
**URDF 无法表达 `fdir1`**，所以在 URDF→SDF 转换后注入：

```python
# launch 里的 build_sim_sdf()
sdf = subprocess.run(['ign', 'sdf', '-p', tmp_urdf], ...).stdout
# 给每个驱动轮的 collision 注入：
#   <mu>1.0</mu><mu2>0.05</mu2><fdir1>1 0 0</fdir1>
```

然后用 `ros_gz_sim create -file <sdf>` 生成模型。

> ⚠️ 这里必须用 `-file`，不能再用 `-topic /robot_description`：
> 后者会重新从 URDF 转换，注入的摩擦参数会丢失。
> `robot_state_publisher` 仍然发布原始 URDF，TF 和控制不受影响。

### 4.8 出生点正对平台侧壁（最容易被误判为「打滑」）

排查过程中出现一个极具迷惑性的现象：轮子转速正常、里程计在涨，但真实位姿
**每次只前进 0.24 m 就不动了**，反复测试数值一模一样。

原因：世界模型里，出生点 `(0, −4.6)` 正前方 `Cube.006_slope` 在 `y=−4.0 ~ −3.0`，
是一块 0.6 m 高的平台侧壁。车头伸出约 0.3 m，刚好在前进 0.24 m 后顶住。

排查方法：读世界 SDF，列出所有 collision 的 pose，看附近有没有障碍：

```bash
grep -n "<collision name=\|<pose>" models/robocon_ground/model.sdf
```

修复：出生点改为开阔处 `(4.5, −4.6)`（launch 里的 `-x/-y`）。

> **经验**：真实位姿「精确地」停在同一个值，几乎一定是被挡住；
> 打滑的位移通常每次都略有差别。

### 4.9 最终验证数据

全部修完后用真实位姿验证：

| 指令 | 时长 | 期望 | 实测 |
|---|---|---|---|
| `linear.x = 0.3` | 4–5 s | ≈ 0.9–1.5 m 直线 | 1.69 m，x 不变、yaw 不变 |
| `angular.z = 0.5` | 4 s | +2.0 rad | **+1.99 rad** |
| `linear 0.3 + angular −0.3` | 3 s | 弧线，yaw −0.9 | yaw −0.72，方向正确 |
| `linear.x = −0.3` | 3 s | 沿车尾后退 | 方向正确 |

---

## 5. 阶段五：键盘改成「按住才走」

终端只有 keydown、没有 keyup。利用终端**按住按键时会自动重复发送字符**
（~20–33 Hz）这一点：

- 记录每次按键的时间；
- 定时器里检查「距上次按键」> `hold_timeout`（默认 0.6 s）就归零；
- 松开后最多 0.6 s 自动停车。

按住 2 秒的 pty 测试：按住期间前进，停止按键后 0.6 s 内停下，位置不再变化。

> 如果终端关闭了按键重复，按住也会在 `hold_timeout` 后停——把参数调大即可。

---

## 6. 最终文件与参数清单

| 文件 | 关键内容 |
|---|---|
| `urdf/br_gazebo.urdf` | `<ros2_control>`：4 个轮子 velocity 指令、4 个转向关节 position 指令、11 个被动关节只读；四轮 axis 统一 `0 1 0`；接触高度微调 |
| `config/ros2_controllers.yaml` | `joint_state_broadcaster`、`steering_locker`、`diff_drive_controller`；左右轮分组；`base_frame_id: base_footprint`；`use_stamped_vel: false` |
| `launch/simulation.launch.py` | 插件路径环境变量；`base_footprint` 静态 TF；`build_sim_sdf()` 摩擦注入；`-file` 生成；出生点 `(4.5,-4.6)` |
| `scripts/keyboard_teleop.py` | 遥控节点；`cmd_vel_unstamped`；20 Hz；真实时间；按住才走 |
| `CMakeLists.txt` | 安装脚本到 `lib/robocon_sim` |

---

## 7. 常用诊断命令速查

```bash
# ---- 控制器 ----
ros2 control list_controllers                 # 三个控制器是否 active
ros2 control list_hardware_interfaces         # 硬件接口是否存在

# ---- 话题 ----
ros2 topic list | grep diff_drive             # 真实话题名
ros2 topic info /diff_drive_controller/cmd_vel_unstamped
ros2 topic echo /diff_drive_controller/odom --once
ros2 topic echo /joint_states --once

# ---- 真实位姿（不要只看 odom）----
ign model -m br -p                            # 模型世界位姿
ign model -m br -l link3_2_2 -p               # link 相对模型位姿

# ---- TF ----
ros2 run tf2_ros tf2_echo base_link link3_2_2
ros2 run tf2_ros tf2_echo odom base_footprint

# ---- 直接发指令（绕过遥控）----
ros2 topic pub -r 20 /diff_drive_controller/cmd_vel_unstamped \
  geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

# ---- 仿真实时率 ----
ign topic -e -t /stats -n 1
```

---

## 8. 经验教训

1. **先看日志里的第一条 `[Err]`**，本次第一个问题就是一行
   `Failed to load system plugin`，比后面所有现象都直接。
2. **环境变量是新旧版本兼容的高发区**：Fortress 用 `IGN_*`，Garden+ 用 `GZ_*`。
3. **`<ros2_control>` 的注册范围决定 `/joint_states` 的范围**，也决定 RViz 是否报红。
4. **控制器话题是私有名**（`~/cmd_vel_unstamped`），一定要用
   `ros2 topic list` 核对，不要靠记忆。
5. **odom ≠ 真实运动**。编码器不知道打滑、悬空、顶墙。
6. **真实位姿精确重复同一个值 → 被障碍挡住**；位移有波动 → 打滑/摩擦问题。
7. **CAD 坐标系 ≠ ROS 坐标系**：+Y 朝前要补 `base_footprint`，这一步影响所有上层导航。
8. **URDF 表达不了的东西（fdir1）要在 SDF 阶段处理**，而一旦改了 SDF，
   生成方式就得同步改成 `-file`。
9. **四轮平行结构必须用各向异性摩擦**，否则能直行不能原地转。
10. **改模型接触几何前先用 `ign model -l` 量最低点**，别凭感觉改。
