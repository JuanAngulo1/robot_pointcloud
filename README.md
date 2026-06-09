# robot_pointcloud

Robot "chasis" (una caja que hace de cuerpo) con **dos cámaras de profundidad
montadas en los laterales**, cada una mirando hacia un lado, y visualización en
RViz de **ambas nubes de puntos** referidas al mismo `base_link`.

- **Intel RealSense D435** (sin IMU) → nube a color en `/camera/camera/depth/color/points`
- **Luxonis OAK-D** → nube a color en `/oak/rgbd/points`

ROS 2 Jazzy · Ubuntu 24.04.

## Árbol de TF

```
base_link                      (chasis, raíz)
  ├── camera_link …            RealSense  (static_transform_publisher)
  │     └── camera_depth_optical_frame   → /camera/camera/depth/color/points
  └── oak …                    OAK-D      (el driver la cuelga con parent_frame)
        └── oak_rgb_camera_optical_frame → /oak/rgbd/points
```

El chasis se describe en `urdf/robot_chassis.urdf.xacro` (caja 0.60×0.43×0.15 m,
centrada en `base_link`). Su `robot_state_publisher` publica el modelo en el
topic `/chassis_description` para no chocar con el `robot_state_publisher`
interno de la OAK-D, que usa `/robot_description`.

## Uso

```bash
# Por defecto: RealSense a la IZQUIERDA (+Y), OAK-D a la DERECHA (-Y)
ros2 launch robot_pointcloud robot_pointcloud.launch.py

# Intercambiar lados (RealSense derecha, OAK-D izquierda)
ros2 launch robot_pointcloud robot_pointcloud.launch.py realsense_side:=right

# Sin RViz (solo drivers + TF)
ros2 launch robot_pointcloud robot_pointcloud.launch.py rviz:=false
```

## Argumentos del launch

| Argumento        | Default | Descripción                                            |
|------------------|---------|--------------------------------------------------------|
| `realsense_side` | `left`  | Lado al que mira la RealSense (`left`/`right`); la OAK-D va al opuesto. |
| `rviz`           | `true`  | Abrir RViz con las dos nubes y el chasis precargados.  |

## Cómo se monta cada cámara

La cámara apunta a lo largo del eje **X** de su frame `*_link`. Para que mire a
un costado se gira ese frame con *yaw* de ±90°:

- mirar a la **izquierda** (+Y): `yaw = +90°`, offset `y = +0.23 m`
- mirar a la **derecha**  (−Y): `yaw = −90°`, offset `y = −0.23 m`

El offset `0.23 m` ≈ media anchura del chasis (`0.43/2 = 0.215`) + margen para
quedar en la cara exterior. Si cambias `body_width` en el xacro, ajusta
`MOUNT_Y` en el launch.

## Notas

- Necesita ambas cámaras conectadas por USB.
- La RealSense publica `camera_link` como raíz sin padre; por eso se cuelga del
  chasis con un `static_transform_publisher`. La OAK-D acepta `parent_frame` +
  pose directamente en su driver, así que se monta sin TF extra.
