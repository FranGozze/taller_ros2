# `taller_final`

Paquete ROS 2 del trabajo final. El launch integra el mundo del laberinto
existente, SLAM Toolbox, Nav2, el Burger vanilla y los tres nodos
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
cd /root/ros2_ws
colcon build --packages-select taller_final
source install/setup.bash
ros2 launch taller_final trabajo_final.launch.py
```

El argumento `laberinto_launch` permite reemplazar la ruta del launch de
simulación si el volumen no está montado en `/root/ros2_ws`.

El nodo `comparador` carga sus poses esperadas desde
`params/comparador.yaml`. El archivo debe usar el nombre del nodo
`comparador_objetos`; cada pose se escribe como una cadena con coordenadas
`[x, y]` o `[x, y, z]`:

```yaml
comparador_objetos:
  ros__parameters:
    poses:
      - "[1.0, 2.0]"
      - "[3.0, 4.0]"
    tolerance: 0.10
```

Edita la lista en ese archivo antes de lanzar, o indica otro archivo con el
argumento `comparador_params_file`:

```bash
ros2 launch taller_final trabajo_final.launch.py \
  comparador_params_file:=/ruta/a/comparador.yaml
```

Por defecto se lanzan Gazebo y RViz. Para ejecutar sin las interfaces
gráficas:

```bash
ros2 launch taller_final trabajo_final.launch.py gui:=false rviz:=false
```
