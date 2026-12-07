本地原始密度 Point-LIO 彩色建图

启动（持续采集，Ctrl+C 停止并排空队列）：
  bash ~/pointlio_local_run.sh --export
10 秒测试并导出普通 PCD：
  bash ~/pointlio_local_run.sh --seconds 10 --export
仅分块保存，不合并大文件：
  bash ~/pointlio_local_run.sh

数据目录：~/lidar_maps/chunked_<时间>/
- chunks/*.pcd：每块最多25000点，原始XYZ/intensity/RGB，原子写入。
- chunks/*.pcd.rgb：历史上色产生的RGB补丁，不重写原始几何。
- images/*.jpg：相机原分辨率JPEG，连同位姿/内参存于index.sqlite。
- index.sqlite：磁盘索引、包围盒与补色进度，WAL模式。
- result.json：本次吞吐、内存、写入与保存结果。
--export 在停止后流式合并原始点和RGB补丁，输出完整PCD和纯彩色PCD。

采集、磁盘写入、历史补色三个独立进程。原始块约每秒进行一批磁盘同步，停止时排空队列并同步剩余块；突然断电可能影响最近未同步的数据。写入队列最多32帧；历史每批最多25000点，约每50ms处理一批；只保留最新相机输入、300个定位姿态。历史点和相机帧存在磁盘，不在RAM累计整张地图。历史补色通过相机位置附近的块查询，公平轮询尚未上色点，不能保证处理过每个相机视角；已保存图像和位姿可供后续离线精修。

输出不做体素降采样，10m范围；Point-LIO定位参数沿用当前配置。默认不启动Mesh、rosbridge或Web推流。磁盘剩余不足1GB或队列持续满时明确停止，已完成的块保留。共享SLAM锁防止重复启动；请先停止网页开启的SLAM。采集停止后不做整图补色扫描，只排空待写数据并按需合并导出。

RGB缺失保持NaN，纯黑RGB=0有效。当前沿用宽松历史投影，遮挡未过滤；内外参与相机到达时间同步沿用现有配置。分块/缓存方案不会消除外参误差、漂移或视场未覆盖造成的无色点。

