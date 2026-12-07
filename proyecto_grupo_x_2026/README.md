# Proyecto Final: Introducción a ROS 2 Nav2

Paquete del proyecto final (IIC2685). La `x` del nombre es provisoria hasta confirmar el número de grupo.

## Estado

- [x] Actividad 1: simulador (kobuki, lidar, world_state), TF `base_link -> laser` y RViz
- [ ] Actividad 2: mapping con slam_toolbox
- [ ] Actividad 3: localización con AMCL
- [ ] Actividad 4: navegación con Nav2

## Estructura

```
proyecto_grupo_x_2026/
├── launch/actividad1.launch.xml   # simulador + TF del láser + RViz
└── maps/mapa_bodega.{pgm,yaml}    # mapa entregado con el enunciado
```

Las carpetas nuevas (por ejemplo `params/` o `rviz/`) hay que agregarlas al
`install(DIRECTORY ...)` de `CMakeLists.txt`; si no, `$(find-pkg-share ...)` no las encuentra.

## Cómo correrlo

```bash
cd ~/tu_workspace
colcon build --symlink-install --packages-select proyecto_grupo_x_2026
source install/setup.bash
ros2 launch proyecto_grupo_x_2026 actividad1.launch.xml
```

En RViz: Fixed Frame = `world_map`, Add → By topic → `/world_map` → Map, y en Topic poner
Durability Policy = Transient Local.

Mover el robot (en otra terminal):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Problemas conocidos

- **`AttributeError: module 'numpy' has no attribute 'float'`** al abrir `kobuki_simulator` o
  `world_state_gui`: la versión de `transforms3d` que viene por apt no es compatible con numpy ≥ 1.24.
  Se arregla con `pip3 install --user --upgrade "transforms3d>=0.4.1"`.
- **`/scan` con todas las distancias en 20.0**: el lidar no alcanzó a recibir el mapa, que se publica
  una sola vez al partir. Por eso en el launch el lidar va antes que `world_state_gui`. Si pasa igual, relanzar.
- **El láser no aparece en RViz con Fixed Frame `world_map`**: es normal en la actividad 1, porque
  todavía nadie publica `world_map -> odom` (eso lo hace AMCL en la actividad 3). Para ver el láser
  ahora, usar Fixed Frame `odom`.
