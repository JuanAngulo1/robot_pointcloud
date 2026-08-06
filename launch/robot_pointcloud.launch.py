"""Rover con dos camaras de profundidad en las esquinas delanteras.

Arranca los drivers de una Intel RealSense D435 (esquina delantera IZQUIERDA) y
una Intel RealSense D415 (esquina delantera DERECHA), publica la TF del rover a
partir de urdf/rover.urdf.xacro y muestra en RViz LAS DOS nubes de puntos
referidas al mismo base_link, junto con el modelo del rover.

Arbol de TF (raiz = base_footprint):

    base_footprint
      `- base_link                 (chasis del rover; robot_state_publisher)
           |-- camera_link ...     (RealSense D435, esquina delantera izquierda)
           |     `- camera_depth_optical_frame -> /camera/camera/depth/color/points
           |-- d415_link ...       (RealSense D415, esquina delantera derecha)
           |     `- d415_depth_optical_frame   -> /d415/d415/depth/color/points
           `- fl/fr/rl/rr steering + wheel links

Las poses de las dos camaras viven en el URDF (rover.urdf.xacro), no aqui: los
links se llaman igual que los frames raiz que publica cada driver, asi que el
robot_state_publisher ya les da padre y no hacen falta static_transform_publisher.
Para re-apuntar una camara, edita las propiedades mount_*/cam_pitch/*_splay del
xacro.

Las dos RealSense usan el mismo driver, asi que se distinguen por ``device_type``
(d435 / d415) y corren con nombre/namespace distintos para no pisarse los topics
ni los frames.

Ejemplos:
  ros2 launch robot_pointcloud robot_pointcloud.launch.py
  ros2 launch robot_pointcloud robot_pointcloud.launch.py d415:=false
  ros2 launch robot_pointcloud robot_pointcloud.launch.py d435:=false
  ros2 launch robot_pointcloud robot_pointcloud.launch.py rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    ResetLaunchConfigurations,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("robot_pointcloud")
    rs_pkg = get_package_share_directory("realsense2_camera")

    xacro_file = os.path.join(pkg, "urdf", "rover.urdf.xacro")
    rviz_config = os.path.join(pkg, "rviz", "robot_pointcloud.rviz")

    # --- Rover: robot_state_publisher ---------------------------------------
    # Publica el modelo en /robot_description y la TF de todo el rover, incluidas
    # base_link -> camera_link y base_link -> d415_link (los joints fijos de las
    # camaras del xacro).
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )
    rover_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )
    # Las ruedas y la direccion son joints moviles: sin nadie que publique
    # /joint_states, robot_state_publisher no emitiria su TF. Aqui no hay control
    # real, asi que publicamos todo a cero (rover parado, ruedas rectas).
    joint_states = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
    )

    # --- RealSense (comun a las dos) -----------------------------------------
    # rs_launch.py avisa por pantalla de toda launch configuration heredada que
    # no sea un parametro suyo, e imprime ademas la lista entera de parametros
    # soportados: con nuestros argumentos propios eso llena la consola de ruido
    # por cada camara. Por eso cada include va dentro de un GroupAction con el
    # scope limpio (ResetLaunchConfigurations) y le pasamos los argumentos ya
    # resueltos a texto, que sobreviven al reset.
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731

    def realsense_driver(extra_args, condition=None):
        return GroupAction(
            actions=[
                ResetLaunchConfigurations(),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(rs_pkg, "launch", "rs_launch.py")
                    ),
                    launch_arguments={
                        "pointcloud.enable": "true",
                        "pointcloud.ordered_pc": "true",
                        "enable_color": "true",
                        "enable_depth": "true",
                        # align_depth produce un topic de profundidad alineada
                        # extra y es caro en CPU; la nube a color NO lo necesita
                        # (el filtro pointcloud ya mapea el color con las
                        # extrinsics depth->color). Off por defecto.
                        "align_depth.enable": arg("align_depth"),
                        **extra_args,
                    }.items(),
                ),
            ],
            condition=condition,
        )

    # --- RealSense D435 (esquina delantera izquierda) ------------------------
    # Driver con la nube de puntos a color habilitada (igual que realsense_pointcloud).
    # Conserva el nombre/namespace por defecto ("camera"), de ahi que sus topics
    # sean /camera/camera/... y su frame raiz camera_link, que es el link que el
    # URDF cuelga de la esquina delantera izquierda del chasis.
    d435 = realsense_driver(
        {
            # Con dos RealSense conectadas hay que decirle a cada driver cual
            # coger; device_type es una regex sobre el nombre del dispositivo.
            "device_type": arg("rs_device_type"),
            "serial_no": arg("rs_serial_no"),
            # Perfiles fijos y ligeros: bajar resolucion/fps reduce ancho de
            # banda USB y latencia. Subelos si necesitas mas densidad/detalle.
            "depth_module.depth_profile": arg("rs_depth_profile"),
            "rgb_camera.color_profile": arg("rs_color_profile"),
        },
        condition=IfCondition(LaunchConfiguration("d435")),
    )

    # --- RealSense D415 (esquina delantera derecha) --------------------------
    # Mismo driver que la D435, pero con name/namespace propios ("d415") para
    # que no choquen ni los topics ni los frames: el driver prefija los frames
    # con el camera_name, asi que salen d415_link y d415_depth_optical_frame,
    # y la nube en /d415/d415/depth/color/points.
    d415 = realsense_driver(
        {
            "camera_name": "d415",
            "camera_namespace": "d415",
            "device_type": arg("d415_device_type"),
            "serial_no": arg("d415_serial_no"),
            "depth_module.depth_profile": arg("d415_depth_profile"),
            "rgb_camera.color_profile": arg("d415_color_profile"),
        },
        condition=IfCondition(LaunchConfiguration("d415")),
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

    return [rover_rsp, joint_states, d435, d415, rviz]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "d435",
                default_value="true",
                description="Arrancar la RealSense D435 (esquina delantera "
                "izquierda); false si no esta conectada.",
            ),
            DeclareLaunchArgument(
                "d415",
                default_value="true",
                description="Arrancar la RealSense D415 (esquina delantera "
                "derecha); false si no esta conectada.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Abrir RViz con el rover y las dos nubes precargadas.",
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
                description="Perfil de profundidad de la D435 (WxHxFPS).",
            ),
            DeclareLaunchArgument(
                "rs_color_profile",
                default_value="640x480x15",
                description="Perfil de color de la D435 (WxHxFPS).",
            ),
            DeclareLaunchArgument(
                "d415_depth_profile",
                default_value="640x480x15",
                description="Perfil de profundidad de la D415 (WxHxFPS).",
            ),
            DeclareLaunchArgument(
                "d415_color_profile",
                default_value="640x480x15",
                description="Perfil de color de la D415 (WxHxFPS).",
            ),
            # --- Como elige cada driver su camara --------------------------
            # device_type es una regex (sin distinguir mayusculas) contra el
            # nombre del dispositivo ("Intel RealSense D435"). Basta para dos
            # modelos distintos; si algun dia montas dos camaras del MISMO
            # modelo, fija los seriales (rs-enumerate-devices -s) con
            # rs_serial_no / d415_serial_no.
            DeclareLaunchArgument(
                "rs_device_type",
                default_value="d435",
                description="Modelo de la camara izquierda (regex sobre el "
                "nombre del dispositivo).",
            ),
            DeclareLaunchArgument(
                "d415_device_type",
                default_value="d415",
                description="Modelo de la camara derecha (regex sobre el "
                "nombre del dispositivo).",
            ),
            DeclareLaunchArgument(
                "rs_serial_no",
                default_value="",
                description="Numero de serie de la D435 (vacio = cualquiera "
                "que case con rs_device_type).",
            ),
            DeclareLaunchArgument(
                "d415_serial_no",
                default_value="",
                description="Numero de serie de la D415 (vacio = cualquiera "
                "que case con d415_device_type).",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
