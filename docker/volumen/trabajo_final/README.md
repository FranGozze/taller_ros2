# `taller_final`

Paquete ROS 2 del trabajo final. El launch integra el mundo del laberinto
existente, SLAM Toolbox, Nav2, el Burger con antena roja y los tres nodos
propios:

- `detector`: detecta retornos aislados del lidar y publica JSON en
  `/objetos_detectados` y `/detecciones_visualizacion`.
- `explorador`: recibe `/map` y busca fronteras entre celdas libres y
  desconocidas. Envía objetivos nuevos al servidor Nav2, evita repetir
  posiciones visitadas, orienta cada objetivo en dirección de avance y cancela
  objetivos si la postura es insegura. Cuando `/scan` presenta más de 160 rayos
  infinitos, identifica la salida y detiene la exploración.
- `comparador`: escucha los reportes y la odometría, y publica la distancia
  entre el objeto informado y la posición actual del robot.

Desde un workspace ROS 2:

```bash
colcon build --packages-select taller_final
source install/setup.bash
ros2 launch taller_final trabajo_final.launch.py
```

El argumento `laberinto_launch` permite reemplazar la ruta del launch de
simulación si el volumen no está montado en `/root/ros2_ws`.
