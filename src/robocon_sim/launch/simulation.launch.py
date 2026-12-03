
import os
import re
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch_ros.actions import Node


DRIVE_WHEELS = ['link3_2_2', 'link3_3_2', 'link5_2_2', 'link5_3_2']


def build_sim_sdf(urdf_text, out_path):
    """URDF -> SDF，并给四个驱动轮注入各向异性摩擦。

    四个平行轮要产生偏航，轮子必须能横向打滑。DART 默认各向同性摩擦
    （mu=1）会把横向滑移锁死，表现是「只能平移、原地转不动」。
    各向异性摩擦：fdir1 沿轮轴方向，纵向 mu=1（抓地），横向 mu2=0.05（打滑）。
    URDF 无法表达 fdir1，只能在 URDF->SDF 转换后注入，再用 -file 生成。
    """
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(urdf_text)
        tmp_urdf = f.name

    try:
        result = subprocess.run(
            ['ign', 'sdf', '-p', tmp_urdf],
            check=True, capture_output=True, text=True)
        sdf = result.stdout
    finally:
        os.unlink(tmp_urdf)

    for wheel in DRIVE_WHEELS:
        pattern = re.compile(
            r"(<collision name='%s_collision'>.*?<friction>\s*<ode>)(.*?)(</ode>)"
            % wheel, re.S)
        sdf, n = pattern.subn(
            lambda m: (m.group(1) +
                       '\n              <mu>1.0</mu>\n'
                       '              <mu2>0.05</mu2>\n'
                       '              <fdir1>1 0 0</fdir1>\n            ' +
                       m.group(3)),
            sdf)
        if n != 1:
            raise RuntimeError(
                '生成仿真 SDF 失败：未能给 %s 注入摩擦参数' % wheel)

    with open(out_path, 'w') as f:
        f.write(sdf)
    return out_path


def generate_launch_description():

    pkg_share = get_package_share_directory('robocon_sim')

    models_dir = os.path.join(pkg_share, 'models')
    # Gazebo 不认 ROS 的 package://，加载 URDF 时会把 package://robocon_sim/...
    # 改写成 model://robocon_sim/...，再到资源路径下查找。所以资源路径必须包含
    # “robocon_sim” 这一级目录，而 pkg_share 本身就是 .../share/robocon_sim，
    # 因此取它的上一级 .../share 作为查找根目录。
    gz_resource_root = os.path.dirname(pkg_share)
    world_file = os.path.join(pkg_share, 'worlds', 'robocon.world')
    robot_file = os.path.join(pkg_share, 'urdf', 'br_gazebo.urdf')
    rviz_file = os.path.join(pkg_share, 'rviz', 'sim.rviz')
    pkg_share = get_package_share_directory('robocon_sim')
    controllers_file = os.path.join(pkg_share,'config','ros2_controllers.yaml')

    # ign_ros2_control 插件的共享库装在 <prefix>/lib 下，Gazebo Fortress 通过
    # IGN_GAZEBO_SYSTEM_PLUGIN_PATH 查找系统插件（Garden 及之后用 GZ_SIM_SYSTEM_PLUGIN_PATH）。
    # gz_ros2_control 包的环境钩子只写了 GZ_SIM_* 这个新名字，Fortress 读不到，
    # 所以这里两个都显式设置，避免 libign_ros2_control-system.so 找不到。
    gz_plugin_path = os.path.join(get_package_prefix('ign_ros2_control'), 'lib')

    with open(robot_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    robot_description = robot_description.replace(
        '$(find robocon_sim)/config/ros2_controllers.yaml',
        controllers_file
    )

    # 生成注入了各向异性摩擦的 SDF，用 -file 生成机器人
    sim_sdf_path = os.path.join(tempfile.gettempdir(), 'robocon_br_sim.sdf')
    build_sim_sdf(robot_description, sim_sdf_path)
    # 启动 Gazebo
    gazebo = ExecuteProcess(
        cmd=[
            'ign',
            'gazebo',
            '-r',
            '-v',
            '4',
            world_file
        ],
        output='screen'
    )

    # Spawn 机器人
    spawn_robot = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'ros_gz_sim',
            'create',
            '-name', 'br',
            '-file', sim_sdf_path,
            '-x', '4.5',
            '-y', '-4.6',
            '-z', '0.25'
        ],
        output='screen'
    )

    # TF：URDF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    # CAD 的 base_link 是 +Y 朝车头，而 REP-103 / diff_drive_controller
    # 要求本体坐标系 +X 朝前。插入 base_footprint：绕 Z 转 -90° 后
    # base_footprint +X = base_link +Y（车头）。
    # 注意必须用新式 --roll/--pitch/--yaw，老式位置参数顺序是 yaw pitch roll。
    base_footprint_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_footprint_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '-1.5707963',
            '--frame-id', 'base_footprint', '--child-frame-id', 'base_link',
        ],
        parameters=[
            {
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    # # 暂时使用关节状态发布器代替控制器
    # joint_state_publisher = Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     name='joint_state_publisher',
    #     parameters=[
    #         {
    #             'use_sim_time': True
    #         }
    #     ],
    #     output='screen'
    # )

    # Gazebo PointCloudPacked -> ROS PointCloud2
    # GNU lidar 在 Gazebo 里实际发布两个话题：
    #   /points        -> LaserScan
    #   /points/points -> PointCloudPacked  (这才是点云)
    # 方向符号：[ = Gazebo -> ROS，] = ROS -> Gazebo
    # Gazebo 给的 frame_id 是 "br/base_link/mid360_sim"（TF 里不存在），
    # 用 override_frame_id 改写成 URDF 里的 mid360_link。
    pointcloud_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[
            {
                'use_sim_time': True,
                'override_frame_id': 'mid360_link'
            }
        ],
        arguments=[
            '/points/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked'
        ],
        # bridge 两端默认同名；把 ROS 端 /points/points 重映射成 RViz 订阅的 /points
        remappings=[
            ('/points/points', '/points')
        ],
        output='screen'
    )

    # RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', rviz_file
        ],
        parameters=[
            {
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'
        ],
        output='screen'
    )

    joint_state_broadcaster=Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager',
                '/controller_manager'
            ],
            parameters=[
                {
                    'use_sim_time': True
                }
            ],
            output='screen'
        )

    # 锁死四个转向关节：它们是自由铰链，不锁会在行驶时自己摆动
    steering_locker = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'steering_locker',
            '--controller-manager',
            '/controller_manager'
        ],
        parameters=[
            {
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    diff_drive_controller=Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'diff_drive_controller',
                '--controller-manager',
                '/controller_manager'
            ],
            parameters=[
                {
                    'use_sim_time': True
                }
            ],
            output='screen'
        )


    return LaunchDescription([

        # 配置 Gazebo 资源路径：
        #   gz_resource_root 让 model://robocon_sim/models/... 能解析（URDF 里的 package:// 被改写而来）
        #   models_dir        让 world 里的 model://robocon_ground 能解析
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.pathsep.join([gz_resource_root, models_dir])
        ),
        SetEnvironmentVariable(
            name='IGN_GAZEBO_RESOURCE_PATH',
            value=os.pathsep.join([gz_resource_root, models_dir])
        ),
        SetEnvironmentVariable(
            name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
            value=gz_plugin_path
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=gz_plugin_path
        ),

        gazebo,

        TimerAction(
            period=5.0,
            actions=[
                robot_state_publisher,
                base_footprint_tf,
                clock_bridge,
                spawn_robot,
                # joint_state_publisher,
                pointcloud_bridge,
                joint_state_broadcaster,
                steering_locker,
                diff_drive_controller,
            ]
        ),

        TimerAction(
            period=4.0,
            actions=[rviz]
        )
    ])
