# 点云查看器调试窗口

重新启动节点后，顶栏 `View` 菜单可以打开或关闭各悬浮窗口。窗口可拖动；`Single Submap` 还可拖动边框调整大小。

## Single Submap：单子地图点云

- 下拉框选择已完成子地图的 ID；`Previous`、`Next` 切换到前一张、后一张。
- `Follow latest` 自动显示最新完成的子地图；手动选择或切换后自动取消跟随。
- 小窗始终显示子地图自身坐标系中的点云。图优化改变全局位姿后，小窗中的局部几何保持一致。
- 左键拖动旋转，右键拖动平移，滚轮缩放；`Fit view` 将完整子地图重新居中并复位观察距离。
- `Local axes` 显示子地图原点坐标轴，`Keyframes` 显示该子地图内的关键帧位置，`Point size` 调整小窗点大小。
- 窗口显示子地图 ID、降采样后点数和关键帧数。尚无已完成子地图时显示等待信息。
- 小窗复用已有 GPU 点云，使用独立相机和绘制参数，不受主窗口点云层开关、最近子地图数量限制影响。

## Rosbag Playback：ROS2 录包播放

1. 在新启动的 SLAM 会话中选择 rosbag2 目录、`metadata.yaml` 或单个 `.db3` 文件，点击 `Load`；成功后保持暂停。
2. `Play` / `Pause` 连续播放或暂停；`Slower / 2`、`Faster x 2` 和倍速输入支持 0.05～16 倍速。
3. `+1 s`、`+2 s` 或自定义 `Seconds` 播放指定长度的**录制时间**，完成后自动暂停。倍速只改变实际等待时间。
4. 选择 `Lidar topic`，使用 `Next lidar frame` 或自定义 `Frames` 按点云消息数量步进。支持 PointCloud2 和 Livox CustomMsg。
5. 帧步进会继续发布最后一帧之后、下一帧之前的 IMU 等辅助消息，以支持前端同步；统计的是已发布点云消息数，前端完成处理可能稍有延迟。

主动暂停期间不会因为后端空闲超时而切断子地图；播放结束或停止 SLAM 时仍会正常收尾。录包已发布消息后，加载另一份录包或从头重播需要重启 SLAM，以保持地图和时间状态一致。使用内置播放时，应避免同时由外部播放器发布同一组传感器话题。

压缩录包需要对应的 ROS2 解压插件；MCAP 需要相应存储插件。缺少消息类型的非支持话题会列在 `Skipped topics` 中。

## Display Layers：主窗口显示层

可独立切换已完成子地图、当前扫描、轨迹、图优化节点、子地图坐标轴、真实关键帧位置及坐标轴、里程计边、回环边。节点为青色，关键帧为黄色，里程计边为灰色，回环边为红色。

`Recent submaps=-1` 显示全部子地图点云，`0` 隐藏子地图点云，正数仅显示最近若干张。暂停时也可以切换，并恢复显示历史点云。

## 验证

启用 `LEGKILO_BUILD_TESTS=ON` 后，可运行：

```bash
ctest --test-dir build/legkilo -R 'rosbag_playback|backend_playback_pause' --output-on-failure
build/legkilo/test/test_viewer_debug /tmp/legkilo_viewer_debug.png
```

播放器测试在独立的 localhost ROS2 域中生成临时录包，验证加载、倍速、暂停、时间及帧步进、消息顺序和中途停止。图形测试需要本机 `DISPLAY` / OpenGL，使用独立隐藏窗口验证子地图切换及相机隔离，并输出预览图。
