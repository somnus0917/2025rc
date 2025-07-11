

# mid360启动命令
## 启动雷达驱动
```
source ~/catkin_ws/devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360.launch
```

## 启动fastlivo2
```
source ~/catkin_ws/devel/setup.bash
roslaunch fast_livo mapping_avia.launch
```




位置数据存储在 `/aft_mapped_to_init` 话题中
```话题数据参考
---
header: 
  seq: 7800
  stamp: 
    secs: 1751961484
    nsecs: 812045828
  frame_id: "camera_init"
child_frame_id: "aft_mapped"
pose: 
  pose: 
    position: 
      x: 0.034797932713469516
      y: -0.004160403712248305
      z: 0.003107395777200996
    orientation: 
      x: -3.248866854860979e-05
      y: 0.0004115755769557101
      z: 0.012127871930782675
      w: 0.9999263694254998
  covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
twist: 
  twist: 
    linear: 
      x: 0.0
      y: 0.0
      z: 0.0
    asuper@omen:~$ rosrun dynamic_tf_pkg dynamic_tf_node.py
[rospack] Error: package 'dynamic_tf_pkg' not found
find: ‘’: No such file or directory
[rosrun] Couldn't find executable named dynamic_tf_node.py below 
find: ‘’: No such file or directory
super@omen:~$ 

ngular: 
      x: 0.0
      y: 0.0
      z: 0.0
  covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
---

```

## 矫正位置

```
rosrun dynamic_tf_pkg dynamic_tf_node.py
```

## 启动mid360定位
```
rosrun 2dlidar_location mid360location.py
```

## source命令
```
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
source ~/livox_ws/src/ws_livox/devel/setup.bash
source ~/rospacks/devel/setup.bash

```

