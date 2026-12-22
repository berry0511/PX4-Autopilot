# MicoAir H743 V2 / KTY HITL（仅台架）

本机工程根：/home/berry/ws/PX4-Autopilot。使用工程内的脚本；交付包中的脚本是同路径备份，不是脱离 PX4 源码运行的独立安装包。

1. 在工程根执行 Tools/kty/gazebo_hitl.sh --check。仅做本机依赖与 PTY 协议自检，不打开 USB、不启动世界。依赖已初始化的 PX4 子模块、Gazebo Harmonic、系统 Python 3 的 gz.transport13、gz.msgs10、pyserial 和 MAVLink 生成依赖。本机使用 /opt/ros/jazzy/setup.bash。
2. 拆桨、断开电调动力和执行器，仅 USB 供电。使用兼容的 PX4 引导程序烧入 build/micoair_h743-v2_kty_hitl/micoair_h743-v2_kty_hitl.px4（板号 1179）。如不能识别引导程序或提示板号不符，请停止，不强刷。重新编译命令：make micoair_h743-v2_kty_hitl。不要用于实飞。
3. 本目标固定 SYS_HITL=1、SYS_AUTOSTART=1001，使用专属 SD 参数文件 /fs/microsd/kty_hitl.bson，不自动继承飞行或 SIH 的遥控标定。建议插入可写 FAT 卡；无卡无法持久保存设置。地面站改接 UART1（TELEM1，板端 /dev/ttyS0），校验真实 SBUS/CRSF 接收机、校准和模式映射。使用独立 3.3 V TTL 转串口或兼容数传，TX/RX 交叉、共地，不接转接器供电。地面站选对应的独立端口，8N1、无流控，波特率按 SER_TEL1_BAUD（默认 57600）。HITL 启动固定 MAV_0 为 TELEM1 Normal，不转发，不运行电台配置；UART1 启动失败不应影响 USB。配置工具关闭飞控 USB 自动连接，USB ACM 只给 Gazebo。
4. 保持未解锁，使用实际飞控端口：Tools/kty/gazebo_hitl.sh /dev/ttyACM0（也支持 /dev/serial/by-id/ 下对应的 ACM 链接）。脚本启动原生 default 世界与 x500_0，独占串口。只需一个入口，不运行 make px4_sitl、不启动 SIH。Ctrl+C 结束，应先确认已上锁。
5. 等待 HITL 1001 confirmed，查看 IMU 频率是否稳定在约 250 Hz。该提示确认 HIL 心跳、关键参数匹配且收到了 KTY_HITL 控制器状态，不能代替板端健康检查。HIL 输出计数按实际消息统计，未解锁时可能为零。KTY status=0 且 ESO 计数增长才表示控制计算在推进，不代表飞行放行。无数据、断流、估计不稳定或预检异常应停止排查，不绕过预检。真板 USB 调度、实时性及闭环行为仍需实测。

运行架构：板上由 KTY 估计、KTY 统一飞行控制和原生控制分配器运行；仅 pwm_out_sim 虚拟输出，非物理电机驱动。四目标共用自稳、定高、定点和起飞、保持、降落控制链。板端自动模式未经实板验证。PC 复用 PX4 的 px4-rc.gzsim、Gazebo 模型与传感器；原生 POSIX gz_bridge 依赖同进程 uORB，不能直接连接 NuttX USB，因此只在传输边界使用 bridge.py。PC 只发送读参数请求及 HIL_SENSOR / HIL_GPS，接收 HIL_ACTUATOR_CONTROLS，不发解锁或飞行命令、不注入真值。接口版本 2 要求固件与脚本一同更新：虚拟输出层编码停转 0、最低转速 0.15，电脑仅乘 1000 换算为 rad/s，禁止从解锁标志推断怠速。关闭或超时清零只针对仿真模型，不能代替真实飞控上锁。

## 电脑端积压诊断

- 握手前不缓存测量。确认后，若本会话从未报告解锁且未解锁心跳新鲜，遇到队列溢出、数据超过 8 ms 或 IMU 时钟间隔明显不匹配，丢弃该批数据，等待新的连续采样。不会提高飞控的采样率或修改固件。
- queue_peak 是上个报告周期的队列峰值；resyncs、dropped 是累计重同步次数与丢弃的测量条数。首次报告包含握手耗时。若计数持续增长、实际采样率不稳定或 KTY 状态异常，保持未解锁，记录输出；可用 HEADLESS=1 对比无界面的负载。
- 本会话一旦观察到解锁信号，遇到上述积压不再重同步，而是退出并尝试向仿真模型发送零输出。模拟器的零输出不表示飞控已上锁。

接口版本 2：ready 表示准入准备状态，session 表示本次解锁的控制会话已建立；
仍须看 setpoints 是否增长。first_reject 记录会话准备或生效期间首次拒收，
如 8 为 IMU 时序或队列异常，4 为手动输入异常，12 为时效异常。
拒收不一定等于已撤销；另看 revocations 和飞控日志。不要混用旧固件或旧脚本。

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
