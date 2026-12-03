# Under Pressure AUV · Hafta 3

Bu dal bağımlılıklarıyla birlikte ROS 2 Humble ve Gazebo Fortress çalışma alanıdır. Üç paket `src/` altında ayrı ayrı derlenir.

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to up_week3
source install/setup.bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal
```

- [Kurulum, konular, TF, sensörler ve labirent planları](src/up_week3/README.md)
- [Hafta 3 raporu ve benchmark sonuçları](src/up_week3/docs/Hafta_3_Raporu.pdf)
- [Ekran görüntüleri ve kesintisiz Gazebo koşuları](src/up_week3/docs/README.md)
- [Video](https://youtu.be/P82qQuqX1PI)
