# XR SDK接入接口

更新日期：2026-11-02。状态：代码及静态检查，待Orin部署验证。

`remote_control.sdk`直接通过ctypes调用只读C ABI，复制同一回调的完整JSON；
Python包`xrobotoolkit-sdk`仅用于定位随包`libPXREARobotSDK.so`，不调用其分字段getter。
也可用`--sdk-library`指定匹配架构的库。日志记录实际库路径及SHA256。

ABI依据：[PXREARobotSDK.h](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/blob/main/vendor/include/PXREARobotSDK.h)。
固定结构为32字节设备标识和16352字节JSON字符数组；使用PXREAInit/PXREADeinit及服务／设备／JSON回调。
部署前将头文件和库版本固定并核对ABI。数据解析依据[上游回调实现](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/blob/main/bindings/py_bindings.cpp)。

## 输入配置

当前只读接入使用[config/input.json](config/input.json)，固定2026-11-02录制日志中的配置：
`quaternion_order=xyzw`、`position_scale_m=1.0`、`reference_space_id=pico-session-001`，
`validity_field`和`reference_space_field`为null，`valid_values`为空数组。
依据为`log/pico_input_001.jsonl`及同日两次`xr_watch`日志的metadata；实际轴向、距离与旋转方向仍待现场核对。

`xr_watch`默认读取同步后的源码配置，路径见[常驻输入测试](README.md#常驻输入测试)。
`setup.py`同时将配置安装到`share/remote_control/config/`。
其他输入约定可复制`config/input.example.json`填写，并用`--input-config`指定；`xr_record`始终显式指定该参数。

- `quaternion_order`：原始四元数顺序，xyzw或wxyz；位置缩放由`position_scale_m`转换为m。
- `validity_field`／`valid_values`：单侧Controller对象的跟踪状态字段及有效值，字段缺失或配置null时保留未知。
- `reference_space_field`：Tracking.value中的参考空间标识字段；配置null时使用显式reference_space_id。
  无上游重定位标识时，应用重定位后结束录制，以新reference_space_id重新录制。

## 命令与日志

2026-11-03的`log/xr_watch_20261103T124408_094273Z_f22b0cb9.jsonl`中，1764条Tracking回调
均包含`Head`及`Controller.left/right`，共享该回调的`timeStampNs`和本机接收时刻。
`Head.pose`为逗号分隔的3位置及4四元数，与手柄共用`position_scale_m`和`quaternion_order`配置。
`XRFrame.head`保存解析位姿，`head_status`原样保存`Head.status`；本次值为3，其有效性含义未核实，不用作门槛。
未开启Head时两字段为null；历史归一化帧缺少两字段时读回为null，维持`remote_control.xr.v1`可选字段扩展。
同一回调表示软件快照关联，头部与手柄的物理坐标一致性及朝向映射仍由现场验证。

操作命令见 [常驻输入测试](README.md#常驻输入测试)、[固定时长录制与发布](README.md#固定时长录制与发布)和 [独立 PICO 输入采集](README.md#独立-pico-输入采集)。

每条原始回调记录callback_seq、接收单调时间、类型、原始status、设备标识、Base64字节副本及队列积压。
每个完整输入帧记录独立seq及关联callback_seq。队列按FIFO消费，其他设备只记录原始数据。
SDK 确认关闭后，录制器按 FIFO 排空剩余原始回调。SDK 关闭失败时保留回调引用。
关闭失败、排空失败或发现已锁存的回调错误时，命令返回 1，日志分别使用
`close_failed`、`drain_failed`、`callback_failed` 作为 `exit` 事件的 `fields.reason`。
多项同时出现时，按上述顺序取首项作为退出原因，各项错误分别写入 `error` 事件。
排空期间按 Ctrl-C 且此前无失败时记录 `interrupted`，返回 130。
发布摘要写入失败且此前无失败时记录 `shutdown_failed`，返回 1。
源时间精度按安装版本核对；统计只使用本机接收间隔，不推算跨设备延迟。

JSONL schema为`remote_control.xr.v1`，事件包括metadata、sdk_event、xr_frame、session_invalidated、error、exit。
`recording.read_frames(path)`按文件顺序读回XRFrame，遇到异常、失联或源时间回退时报错停止。
`recording.summarize(path)`保留异常计数并输出P50/P95/P99/最大接收间隔、实际输入帧率和积压。
`recording_complete`核对有效帧、正常退出、异常及序号／时间完整性；统计命令退出0表示读回成功。
分析输入质量时，可进一步查看 `effective_input_hz`、`receive_interval_s`、`backlog`、`session_invalidations` 和原始回调序号缺口。

后续验证：检查ABI、动态库加载、设备标识、同帧快照、原始帧读回、断连记录及退出队列排空。

## 监听参数与状态

`xr_watch` 默认设备为 `TestDevice`，使用 `/home/agi/aimdk-fsc/src/remote_control/config/input.json` 和 `/opt/apps/roboticsservice/SDK/arm64/libPXREARobotSDK.so`。用 `--device-id`、`--input-config`、`--sdk-library` 覆盖默认值。应用重定位后，结束监听并更新 `reference_space_id` 再启动。

命令复用 `127.0.0.1:60061` 上已监听的服务，也可调用 `--service-script` 指定的脚本启动，默认最多等待 15 秒，可用 `--service-start-timeout` 调整。退出时保留后台或已复用的服务，并清理本次启动后仍在前台运行的脚本进程组。

`--duration` 以 SDK 启动后经过的秒数计，包含等待头显发送的时间。超时无完整帧返回 `1`。`--display-interval` 调整终端刷新间隔。`--log-dir` 指定日志目录，重名追加 `_1`、`_2`，同名 `.service.log` 记录服务脚本的输出。

终端状态包含 `window_frames`、`receive_hz`、`last_frame_age_s`、`backlog` 和最新手柄数据。`receive_hz` 按显示窗口内完整帧的接收时间计算，不足两帧显示 `null`。设备离线或服务断开时清除显示缓存并记录失联，头显重新发送后可观察是否恢复。服务进程重启后的 SDK 自动重连待现场验证。

## 原始 ROS 话题与对账

录制器开启 `--publish-xr-raw` 后，将原始 SDK 回调以 `std_msgs/msg/String` 发布到 `/remote_control/xr/raw`，QoS 为 Best Effort／Volatile。`remote_control.xr_raw.v1` 信封保存原始 Base64 载荷、回调类型、设备、`sdk_connection_id`、`callback_seq`、机器人侧系统／单调接收纳秒和退出排空标记。PICO 源时间保留在原始载荷中，MCAP 的记录时间采用采集器的 ROS 接收时戳。

`xr_raw_publish_summary` 保存发布尝试次数、正常返回的发布调用次数及首个错误。实际入包回调数以 MCAP 读回为准。`record_trial.py verify` 检查目标设备的 Tracking、可解析双手帧、断连和序号缺口，再按回调标识和内容与同次 JSONL 对账。XR 核验通过需要至少一帧按实际输入协议可解析的双手数据，以及同次对账一致。

完整试次从 `manifest.json` 获取目标设备、试次编号和 XR 日志路径，历史试次兼容 `experiment.json`。独立 XR 会话默认从同次 JSONL 读取输入配置和设备。操作命令见 [XR 对账与时间配对](README.md#xr-对账与时间配对)。
