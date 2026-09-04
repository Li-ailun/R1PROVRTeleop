# ROS overlay source

这里只放移动底盘实验新增或明确 fork 的包。构建时先 source 旧实验的
`ros_ws/install/setup.bash` 作为已验证 underlay，再构建这里的 overlay。

不得用指向旧 `vendor/` 的可写符号链接代替 fork，否则会破坏 18D 回归基线。

