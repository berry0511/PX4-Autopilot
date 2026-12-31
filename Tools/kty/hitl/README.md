# MicoAir H743 V2 / KTY HITL（仅台架）

本机工程根：/home/berry/ws/PX4-Autopilot。使用工程内的脚本；交付包中的脚本是同路径备份，不是脱离 PX4 源码运行的独立安装包。

1. 在工程根执行 Tools/kty/gazebo_hitl.sh --check。仅做本机依赖与 PTY 协议自检，不打开 USB、不启动世界。依赖 CMake、已初始化的 PX4 子模块、Gazebo Harmonic、系统 Python 3 的 gz.transport13、gz.msgs10、pyserial 和 MAVLink 生成依赖。本机使用 /opt/ros/jazzy/setup.bash。
2. 拆桨、断开电调动力和执行器，仅 USB 供电。使用兼容的 PX4 引导程序烧入 build/micoair_h743-v2_kty_hitl/micoair_h743-v2_kty_hitl.px4（板号 1179）。如不能识别引导程序或提示板号不符，请停止，不强刷。重新编译命令：make micoair_h743-v2_kty_hitl。不要用于实飞。
3. 本目标为 SYS_HITL=1，SYS_AUTOSTART 默认 1001，使用专属 SD 参数文件 /fs/microsd/kty_hitl.bson，不自动继承飞行或 SIH 的遥控标定。建议插入可写 FAT 卡；无卡无法持久保存设置。地面站默认接 UART1（TELEM1，板端 /dev/ttyS0），校验真实 SBUS/CRSF 接收机、校准和模式映射。使用独立 3.3 V TTL 转串口或兼容数传，TX/RX 交叉、共地，不接转接器供电。地面站选对应的独立端口，8N1、无流控，波特率按 SER_TEL1_BAUD（默认 57600）。默认 MAV_0 为 TELEM1 Normal，不转发，不运行电台配置；MAV_0/1/2 按 PX4 串口参数启动，USB 独立按 SYS_USB_AUTO 启动。连接前确认只有一个模拟器发送测量，禁止向多个入口转发同一测量；同一 MAVLink 链路和系统号的不同组件在原生 GPS 设备号中无法区分。
4. 保持未解锁，使用实际飞控端口：Tools/kty/gazebo_hitl.sh /dev/ttyACM0（也可选其他串口及其 /dev/serial/by-id/ 链接；环境变量 KTY_HITL_BAUD、KTY_HITL_SYSID、KTY_HITL_COMPID 默认 921600、242、158，非 USB 时核对板端串口速率和 HIL 流带宽）。脚本启动原生 default 世界并独占串口。默认 gz_x500 对应 1001；PX4_SIM_MODEL=gz_x500_lidar_down 对应本目标专用的 1003。两者均为四路同序电机，后者按 LW20 载荷调整名义惯量，不接入测距真值。切换机型前核对实际几何、惯量、响应和映射；保存值优先于机型默认值，握手不验证所有物理量。只需一个入口，不运行 make px4_sitl、不启动 SIH。Ctrl+C 结束，应先确认已上锁。
5. 等待对应编号的 HITL confirmed，查看 IMU 频率是否稳定在约 250 Hz。该提示只确认上锁的 HIL 心跳和关键参数匹配，不确认控制器已运行。缺少 KTY_HITL 诊断、诊断中断超过 4 秒或单项测量中断只告警，不补造数据。明确配置错误、心跳中断超过 3 秒、运行中执行器流中断超过 100 毫秒仍退出并尝试清零仿真输出；不能代替板端健康检查或实际停机。HIL 输出计数按实际消息统计，未解锁时可能为零。KTY status=0 且 ESO 计数增长才表示控制计算在推进，不代表飞行放行。无数据、断流、估计不稳定或预检异常应停止排查，不绕过预检。真板 USB 调度、实时性及闭环行为仍需实测。

运行架构：板上由 KTY 估计、KTY 统一飞行控制和原生控制分配器运行；仅 pwm_out_sim 虚拟输出，非物理电机驱动。四目标共用自稳、定高、定点和起飞、保持、降落控制链。板端自动模式未经实板验证。PC 复用 PX4 的 px4-rc.gzsim、Gazebo 模型与传感器；原生 POSIX gz_bridge 依赖同进程 uORB，不能直接连接 NuttX USB，因此只在传输边界使用 bridge.py。PC 只发送读参数请求及 HIL_SENSOR / HIL_GPS，接收 HIL_ACTUATOR_CONTROLS，不发解锁或飞行命令、不注入真值。电机传输协议仍为 2。新版诊断 data[37]=1；px4_enabled 表示 PX4 模式与执行器状态，
publishing 表示当前输出尚未清除。请同时检查 setpoints 增量和 clears（清零次数）。
first_reject 是本次解锁后首次拒收，不一定导致清零。8 为 IMU 时序或队列异常，
4 为无效手动输入，12 为计算结果过期，13 为设定值发布失败。使用配套脚本和固件。

同一 HIL_SENSOR 的加速度、角速度必须配对后积分。原生 X500、SIH 和 HITL
使用相同输入规则；物理传感器可以异步。先在未解锁状态下连续观察至少 90 秒：
检查 same_end=1、gyro 和 accel 的 dt_us 一致、deadline 与 timing_errors 的增量、
queue_gaps 和 ESO 的变化。same_end 是瞬时值，不代表每一帧；ESO 不增长或
错误计数持续增加时不要解锁。kind 是首次拒收的类别，reject_us、gyro_end、
accel_end 单位为飞控启动后微秒，gyro_dt、accel_dt 为积分长度。无新历史时
输出的是上一次历史的端点，并非新样本。paired_diag=unavailable 表示未看到
新版诊断字段。本次没有改变 8 ms 时间限制或增加控制权自动恢复。

当前两路时长分别为 dt_us（陀螺仪）和 accel_dt_us（加速度计）。
首次拒收会保留到控制器读到新的解锁周期，方便在上锁后回看；
读数属于哪次尝试需对照 reject_us 和解锁时间，不代表当前仍在拒收。
