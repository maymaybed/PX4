# MovingBase 消息定义总入口：车载参考、机载快照、公共诊断在此统一维护。
# 每个“# MESSAGE 名称”开始一个独立结构，直到下一段；字段保留各自中文说明。
# msg/CMakeLists.txt 只在编译目录拆分为标准 .msg，再交给原生 uORB 生成器。
# 不将三类字段拼成运行时大结构，不改变既有 topic、类型、字段布局及 MAVLink 线协议。
# 请保留三个段名；# TOPICS 仅对所在段生效，禁止跨角色混用状态或解锁许可。

# MESSAGE MovingBaseReference
# 车载导航参考：仅提供数据，不授权解锁，也不直接修改估计器。
# 全部时间戳属于车载飞控的单调启动时钟，单位 us；0 表示该时刻不可用。
# 不得用发送/接收时刻替代采样时刻；远端时钟转换由机载独立接收层负责。

uint64 timestamp                        # 车载参考发布时间
uint64 timestamp_attitude_sample        # 车载 vehicle_attitude.timestamp_sample
uint64 timestamp_velocity_sample        # 车载 vehicle_local_position.timestamp_sample
uint64 timestamp_angular_velocity_sample # 车载 vehicle_angular_velocity.timestamp_sample

float32[4] q                            # Hamilton 四元数 [w,x,y,z]：车载 FRD 机体系到 NED 地理系
float32[3] velocity                     # 车载导航参考点的北、东、地速度，单位 m/s
float32[3] angular_velocity             # 偏置修正后的车载 FRD 角速度，单位 rad/s

# 各量独立判定有效性：数值有限不等于有效；使用者必须检查对应有效位。
uint8 VALID_TILT = 1                    # 倾角有效
uint8 VALID_HEADING = 2                 # 航向有效，与倾角有效分开判定
uint8 VALID_HORIZONTAL_VELOCITY = 4     # 水平速度有效
uint8 VALID_VERTICAL_VELOCITY = 8       # 垂直速度有效
uint8 VALID_ANGULAR_VELOCITY = 16       # 角速度有效
uint8 validity_flags                    # 上述 VALID_* 位的组合；0 表示没有可用参考量

uint8 quat_reset_counter                # 原样转发车载姿态复位计数，按 uint8 回绕
uint8 vxy_reset_counter                 # 原样转发车载水平速度复位计数，按 uint8 回绕
uint8 vz_reset_counter                  # 原样转发车载垂直速度复位计数，按 uint8 回绕
uint8 estimator_instance                # 车载选中估计器编号；255 表示未知

# 不包含位置、对准完成、解锁许可或同步状态；这些信息不能由参考数据包自行授予。
# 来源重启或估计器切换后必须撤销历史。仅靠回绕复位计数不能识别完整的飞控重启。

# MESSAGE MovingBaseState
# 动平台机载数据快照；共用结构，但两个 topic 的语义和发布者保持独立。
# moving_base_received：通过协议校验的原始接收快照，remote_* 属于车载时钟，未做杆臂补偿。
# moving_base_aligned：映射到本地 IMU 时刻并插值后的参考；非零杆臂时速度转换到机载初始安装点。
# 未用于当前 topic 的字段保持零值。数据有效不代表主 EKF 已接纳，也不表示允许解锁。
# TOPICS moving_base_received moving_base_aligned

uint64 timestamp                         # 本机发布时间；原始快照中为本机接收时间，单位 us
uint64 timestamp_sample                  # 仅 aligned：对应的真实本地 vehicle_imu 采样时刻，单位 us
uint64 timestamp_reference_mapped        # 仅 received：映射后的车载发布时间；映射未就绪时为 0
uint64 remote_publication                # 仅 received：车载发布时刻，仍属车载单调时钟，单位 us
uint64 remote_attitude_sample            # 仅 received：车载姿态采样时刻，单位 us
uint64 remote_velocity_sample            # 仅 received：车载速度采样时刻，单位 us
uint64 remote_angular_velocity_sample    # 仅 received：车载角速度采样时刻，单位 us

uint32 gyro_device_id                    # 仅 aligned：本机目标 IMU 对应的陀螺设备标识
uint32 mapping_generation                # 私有时钟映射代次；代次变化后不得跨代插值
uint32 reference_epoch                   # 来源重启、复位或参考连续性改变后的数据代次
float32[4] q                             # Hamilton 四元数 [w,x,y,z]，车载 FRD 机体系到 NED 地理系
float32[3] velocity                      # 北、东、地速度，单位 m/s；是否补偿由 lever_arm_compensated 表示
float32[3] angular_velocity              # 车载 FRD 机体系角速度，单位 rad/s
float32 mapping_budget_us                # 仅 aligned：500 ppm 漂移假设下的映射预算，非实测绝对精度

uint8 validity_flags                     # 位 0/1/2/3/4：倾角/航向/水平速度/垂直速度/角速度有效；无效量不得使用
uint8 estimator_instance                 # 仅 received：车载选中估计器编号；255 表示未知
uint8 quat_reset_counter                 # 仅 received：车载姿态复位计数，按 uint8 回绕
uint8 vxy_reset_counter                  # 仅 received：车载水平速度复位计数，按 uint8 回绕
uint8 vz_reset_counter                   # 仅 received：车载垂直速度复位计数，按 uint8 回绕
uint8 source_system                      # 可信车载 MAVLink 系统编号
uint8 source_component                   # 可信车载 MAVLink 组件编号
bool lever_arm_compensated               # 仅 aligned：本帧至少一个有效速度通道已完成杆臂补偿

# MESSAGE MovingBaseStatus
# 动平台诊断共用结构；接收诊断与初始化诊断仍使用不同 topic，不能互相替代。
# moving_base_status：接收、时钟映射、插值与杆臂补偿诊断。
# moving_base_init_status：主 EKF 一次初始化、独立复核与地面就绪诊断。
# 未用于当前 topic 的字段保持零值；ready 不是空中姿态健康标志，也不替代原生起飞检查。
# TOPICS moving_base_status moving_base_init_status

uint64 timestamp                         # 本机诊断发布时间，单位 us
uint64 timestamp_sample                  # 仅 init_status：主导航 EKF 当前延迟 IMU 时刻，单位 us
uint64 injected_sample                   # 仅 init_status：实际接纳初值的延迟采样时刻，单位 us；0 表示未注入
uint64 last_reference                    # 仅 status：最近一次合格参考接收时间，单位 us
uint64 last_sync                         # 仅 status：最近一次合格私有时间同步样本时间，单位 us

uint32 accepted                          # 仅 status：通过协议/来源校验的参考输入数
uint32 rejected                          # 仅 status：未通过协议/来源校验的参考输入数
uint32 sync_accepted                     # 仅 status：通过私有同步校验的应答数
uint32 sync_rejected                     # 仅 status：未通过私有同步校验的应答数
uint32 aligned                           # 仅 status：最终至少保留一个有效量的对齐输出数，非补偿尝试次数
uint32 mapping_generation                # 仅 status：私有时钟映射代次
uint32 reference_epoch                   # 仅 status：参考连续性代次
float32 mapping_budget_us                # 仅 status：时钟映射预算，单位 us，不等同于实测同步误差
uint8 source_system                      # 仅 status：可信车载系统编号
uint8 source_component                   # 仅 status：可信车载组件编号
bool mapping_ready                       # 仅 status：私有时间映射满足当前就绪条件

uint32 filter_elapsed_us                 # 仅 init_status：本帧额外对准滤波耗时；复核/锁定阶段可为 0
uint32 filter_max_us                     # 仅 init_status：本估计器会话额外对准滤波的最大记录耗时
float32[4] candidate_q                    # 仅 init_status：候选四元数 [w,x,y,z]；注入后保留实际初值
float32[3] candidate_velocity             # 仅 init_status：候选 NED 速度，单位 m/s；注入后保留实际初值
float32 imu_angle_error                  # 仅 init_status：独立 IMU 积分与参考的姿态残差，单位 rad
float32 imu_velocity_error               # 仅 init_status：独立 IMU 积分与参考的速度残差，单位 m/s
float32 navigation_angle_error           # 仅 init_status：主导航姿态残差与输出跟踪误差的较大值，单位 rad
float32 navigation_velocity_error        # 仅 init_status：主导航速度残差与输出跟踪误差的较大值，单位 m/s
uint32 gyro_device_id                    # 仅 init_status：绑定主 EKF 的实际陀螺设备标识
uint32 selector_generation               # 仅 init_status：绑定时的 estimator_selector_status.instance_changed_count
uint8 estimator_instance                 # 仅 init_status：实际绑定的主 EKF 编号，不固定为 0
bool multi_mode                          # 仅 init_status：实际运行于原生多 EKF 模式
uint8 stage                              # 仅 init_status：0关闭、1积累、2候选、3复核、4就绪、5失败锁存、6解锁后锁定
bool injected                            # 仅 init_status：主 EKF 已接纳精确延迟时刻的初值
bool ready                               # 仅 init_status：地面复核通过且本模块条件有效；仍须原生检查
bool direct_warning                      # 仅 init_status：曾采用受保护直通；不代表可绕过复核

# reason 的取值随 topic 区分，不能把接收原因按初始化原因解释。
# status：0正常、1错源、2版本、3输入无效、4乱序、5等参考、6等同步、7缺插值区间、8超时、9关闭、10杆臂条件不足。
# init_status：0正常、1关闭、2时间、3来源/代次、4有效位、5双天线、6振动/削顶、7跳变、8积累、9直通降级、
#              10等注入、11复核、12解锁锁定、13配置、14 IMU 区间/数值、15地面条件、16偏置、17主实例/IMU改变。
uint8 reason                             # 当前 topic 对应的拒绝、等待或降级原因
