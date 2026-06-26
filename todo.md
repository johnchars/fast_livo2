问题点

1. ~~有崩溃情况，崩溃原因不明——内存爆炸~~同样由于计算不过来，数据积压引起;
2. ~~仿真环境中建图有"错位"、“投影错误”情况~~视觉vio计算不过来引起；
3. 输出位姿有振荡的情况, 跟速度有关，速度越快振动越明显；
4. 日志混乱；

安装依赖

```shell
sudo apt install libgoogle-glog-dev
sudo apt install libpango1.0-dev
sudo apt install ros-humble-pangolin
sudo apt install ros-humble-pcl-ros
sudo apt install ros-humble-gtsam ros-humble-sophus
```

