"""Robot con dos camaras de profundidad laterales sobre un chasis (caja).

Monta una Intel RealSense D435 y una Luxonis OAK-D en los laterales de un
``base_link`` y muestra en RViz AMBAS nubes de puntos referidas a ese mismo
chasis, junto con el modelo del cuerpo.

Arbol de TF (raiz = base_link):

    base_link
      |-- camera_link ...        (RealSense; static_transform_publisher)
      |     `-- camera_depth_optical_frame  -> /camera/camera/depth/color/points
      `-- oak ...                (OAK-D; el driver lo cuelga con parent_frame)
            `-- oak_rgb_camera_optical_frame -> /oak/rgbd/points

Por defecto la RealSense mira a la IZQUIERDA (+Y) y la OAK-D a la DERECHA (-Y).
Cambialo con realsense_side:=right (entonces la OAK-D pasa a la izquierda).

Ejemplos:
  ros2 launch robot_pointcloud robot_pointcloud.launch.py
  ros2 launch robot_pointcloud robot_pointcloud.launch.py realsense_side:=right
  ros2 launch robot_pointcloud robot_pointcloud.launch.py rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

# Media-anchura del chasis + un pequeno margen: a esa Y se montan las camaras.
# Debe casar con body_width (0.43) del urdf/robot_chassis.urdf.xacro:
# media anchura = 0.43/2 = 0.215, + ~0.015 de margen para quedar en la cara exterior.
MOUNT_Y = 0.23
HALF_PI = 1.5707963267948966  # 90 grados


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("robot_pointcloud")
    rs_pkg = get_package_share_directory("realsense2_camera")
    oak_pkg = get_package_share_directory("depthai_ros_driver_v3")

    xacro_file = os.path.join(pkg, "urdf", "robot_chassis.urdf.xacro")
    oak_params = os.path.join(pkg, "config", "oak_pointcloud.yaml")
    rviz_config = os.path.join(pkg, "rviz", "robot_pointcloud.rviz")

    # --- Lado de cada camara -------------------------------------------------
    # La camara apunta a lo largo del eje X de su frame "_link"; girando ese
    # frame con yaw=+90 deg el X mira a +Y (izquierda) y con yaw=-90 deg a -Y.
    realsense_side = LaunchConfiguration("realsense_side").perform(context)
    if realsense_side == "right":
        rs_y, rs_yaw = -MOUNT_Y, -HALF_PI
        oak_y, oak_yaw = MOUNT_Y, HALF_PI
    else:  # left (por defecto)
        rs_y, rs_yaw = MOUNT_Y, HALF_PI
        oak_y, oak_yaw = -MOUNT_Y, -HALF_PI

    # --- Chasis: robot_state_publisher --------------------------------------
    # Publica el modelo en /chassis_description (no en /robot_description) para
    # no chocar con el robot_state_publisher interno de la OAK-D. La TF de
    # base_link igual sale a /tf_static normalmente.
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )
    chassis_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="chassis_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
        remappings=[("robot_description", "chassis_description")],
    )

    # --- RealSense D435 ------------------------------------------------------
    # Driver con la nube de puntos a color habilitada (igual que realsense_pointcloud).
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rs_pkg, "launch", "rs_launch.py")
        ),
        launch_arguments={
            "pointcloud.enable": "true",
            "pointcloud.ordered_pc": "true",
            "enable_color": "true",
            "enable_depth": "true",
            # align_depth produce un topic de profundidad alineada extra y es
            # caro en CPU; la nube a color NO lo necesita (el filtro pointcloud
            # ya mapea el color con las extrinsics depth->color). Off por defecto.
            "align_depth.enable": LaunchConfiguration("align_depth"),
            # Perfiles fijos y ligeros: bajar resolucion/fps reduce ancho de
            # banda USB y latencia. Subelos si necesitas mas densidad/detalle.
            "depth_module.depth_profile": LaunchConfiguration("rs_depth_profile"),
            "rgb_camera.color_profile": LaunchConfiguration("rs_color_profile"),
        }.items(),
    )
    # La RealSense publica camera_link como raiz (sin padre): lo colgamos del chasis.
    realsense_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_realsense",
        arguments=[
            "--x", "0.0", "--y", str(rs_y), "--z", "0.0",
            "--yaw", str(rs_yaw), "--pitch", "0.0", "--roll", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "camera_link",
        ],
    )

    # --- OAK-D --------------------------------------------------------------
    # Su driver ya sabe colgarse de un parent_frame con una pose dada, asi que
    # le pasamos base_link y el offset/giro hacia su lado.
    oak = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(oak_pkg, "launch", "rgbd_pcl.launch.py")
        ),
        launch_arguments={
            "name": "oak",
            "params_file": oak_params,
            "parent_frame": "base_link",
            "cam_pos_x": "0.0",
            "cam_pos_y": str(oak_y),
            "cam_pos_z": "0.0",
            "cam_roll": "0.0",
            "cam_pitch": "0.0",
            "cam_yaw": str(oak_yaw),
            "use_rviz": "false",
        }.items(),
    )

    # --- RViz ---------------------------------------------------------------
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return [chassis_rsp, realsense, realsense_tf, oak, rviz]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "realsense_side",
                default_value="left",
                choices=["left", "right"],
                description="Lado al que mira la RealSense (la OAK-D va al opuesto).",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Abrir RViz con las dos nubes precargadas.",
            ),
            DeclareLaunchArgument(
                "align_depth",
                default_value="false",
                description="Alinear profundidad al color (caro en CPU; la "
                "nube a color no lo necesita). true para recuperar el topic.",
            ),
            DeclareLaunchArgument(
                "rs_depth_profile",
                default_value="640x480x15",
                description="Perfil de profundidad de la RealSense (WxHxFPS).",
            ),
            DeclareLaunchArgument(
                "rs_color_profile",
                default_value="640x480x15",
                description="Perfil de color de la RealSense (WxHxFPS).",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
