"""全局配置。所有可调参数集中在这里，不在业务代码里写死常数。"""

from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
RUNS_DIR = ROOT_DIR / "runs"
SCENARIOS_DIR = ROOT_DIR / "scenarios"

# ---------- CARLA 连接 ----------
CARLA_HOST = "127.0.0.1"
CARLA_PORT = 2000
CARLA_TIMEOUT_S = 20.0

#: 验收用例用的 **测试直道**（80 m），不是真实校园地图。
#:
#: 真实校园地图是整片下院 `undergarden/Maps/undergarden_real/undergarden_real`。
#: 八条验收用例（横穿 / 跟驰）的出生点、行人横穿距离、跟驰距离都在 LG600 上校准过，
#: 换到别的图上跑，用例不适用（实测：下院里自车从第一个 spawn point 出不去，0.01 m/s）。
CAMPUS_MAP = "map_package/Maps/LG600/LG600"

#: 验收 / 测试期望的地图。服务端不在这张图上时，world.py 会自动切过来。
#:
#: ★ 这层保护是给直道用例用的。跑真实下院路线时它会把你拉回直道，
#:   要设 `CAMPUS_ALLOW_OTHER_MAP=1` 显式放行。
EXPECTED_MAP = CAMPUS_MAP

#: 同步模式必须固定步长：两次跑要能跑出同一条轨迹，否则评估没有意义
FIXED_DELTA_S = 0.05        # 20 Hz

#: 要切换地图时传什么。
#:
#: ★ 必须传 None，让服务端自己带着地图启动。**不要**写 "LG600"：
#:   CARLA 的 load_world() 只会在 /Game/Carla/Maps/ 下找短名，
#:   自定义地图不在那儿，找不到就会一直等到超时（实测踩过）。
#:
#: 启动命令：
#:   UE4Editor.exe <uproject> /Game/map_package/Maps/LG600/LG600 ^
#:       -game -carla-server -windowed -ResX=960 -ResY=540 -quality-level=Low
TOWN = None

# ---------- 相机 ----------
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 360

#: 水平视场角。额头位置高（3.56 m），90° 的话地面最近可见 4.66 m，
#: 而停车线在相机前约 6 m，余量太小。110° 能压到 3.59 m，
#: 焦距还有 224 px（90° 是 320 px），30 m 外仍可检测。
CAMERA_FOV = 110

#: 安装位置。
#:   "roof"       —— 车顶前缘「额头」，挡风玻璃上端上方，AD 激光雷达的常见位置（默认）
#:   "windshield" —— 挡风玻璃中部，参数差、会拍到雨刷
#:   "bumper"     —— 车头外侧，贴地视角
CAMERA_MOUNT = "roof"

#: 俯仰角（度）。CARLA 约定：负 = 向下看。
#: 额头位置高，不低头的话近处路面会掉出画面下缘——而那正好是停车线。
#: -19° 时天空占 28.6%（目标 25–30%），地面最近可见 2.24 m。
CAMERA_PITCH_DEG = -19.0

#: roof 模式下，相机高出车顶多少米
CAMERA_ROOF_ABOVE_M = 0.10

#: roof / windshield 模式下，相机距车头往后的距离（米）。
#: roof 模式必须贴近车头边缘——退后 1 m 的话车顶会横在镜头下方，
#: 画面底部出现一条自己的车身（实测占了 1/4 画面）。
CAMERA_BACK_FROM_FRONT_M = 0.1

#: windshield 模式下，相机高度占车身高度的比例（挡风玻璃上沿约 0.78）
CAMERA_HEIGHT_FRACTION = 0.78

#: bumper 模式下的固定位置（米，相对车体原点）
CAMERA_X = None             # None = 按车辆包围盒自动放到车头外侧
CAMERA_Z = 1.6

# ---------- 控制 ----------
CRUISE_SPEED_MPS = 5.0
SLOW_SPEED_MPS = 2.0
BRAKE_DISTANCE_M = 15.0     # 距障碍物该距离内减速
#: 停车线。真值口径（保险杠→目标表面）下大约停在这个值减 0.8~1 m 处，
#: 因为相机在保险杠后方。
STOP_DISTANCE_M = 2.5

#: 目标框底边被画面下缘裁掉时，认为它比能测到的还近，按这个距离处理。
#: 不加这条的话，测距公式会沿地面外推出一个偏大的值（实测 3.1 m），
#: 车会以为还有距离，停不住。
CLIPPED_TARGET_DISTANCE_M = 1.2
#: 判定「底边被裁」时，框高至少要占画面高度的这个比例。
#: 画面最下缘的误检小框底边也贴边，不加这个门槛的话，
#: 开局一个假框就能让车在几十米外无故急停（实测踩过）。
CLIPPED_MIN_BOX_HEIGHT_FRAC = 0.20
#: 底边距画面下缘多少像素以内算「已经贴到画面外」。
#: 实测 Town10 blocked：贴着障碍物时框底边是 357/360，离下缘 3 px，
#: 原写死的 2 px 门限差 1 像素没触发裁切，测距停在 3.14 m > 2.5 m 停车阈值，
#: 于是车顶着障碍物继续给油（真值间距 0.00 m 持续 8 s）。
CLIPPED_BOTTOM_MARGIN_PX = 8.0

#: 距离小于它才算「近距离丢失」（目标落进画面下缘盲区）。
#: 只有近距离丢失才把距离拉到最近并锁死制动；远距离丢帧只是检测抖动。
NEAR_FIELD_LOSS_M = 6.0

#: 「危险目标短暂消失」的容忍帧数（20 Hz 下 200 帧 = 10 秒）。
#: 目标贴到 2–3 m 时 YOLO 往往整个检测不到（车身占满画面 / 落进画面下缘盲区），
#: 如果没有记忆，规则会立刻恢复巡航、直接撞上去。
#: 拉长到 10 秒是因为：真正「走了」的目标（比如横穿过去的行人）
#: 会重新出现在十几米外被再次检测到，不需要靠超时放行。
LOST_HAZARD_HOLD_FRAMES = 200

#: 前方多远的目标才纳入「最近障碍物」统计
OBSTACLE_HORIZON_M = 60.0

#: 行驶走廊半宽（米）。目标中心横向偏移超过它就算「不在车道内」。
#: 1.75 m ≈ 一条 3.5 m 宽车道的一半。
CORRIDOR_HALF_WIDTH_M = 1.75

#: 关联位移上限的基准速度（m/s）。前后两次观测相隔 Δt 时，同一目标最多
#: 被认为移动了 ``max_gate_m + ASSOCIATION_SPEED_CAP_MPS * Δt``。
#: 15 m/s ≈ 54 km/h，覆盖校园限速与常见的相对接近速度；它只是防止
#: 「IoU 高就忽略位置」把十几米外的大框并进同一 Track，不是速度估计。
ASSOCIATION_SPEED_CAP_MPS = 15.0

#: 近场丢失保持多久后允许「低速复查」。目标贴到 2–3 m 时 YOLO 常态失效，
#: 长时间满刹会僵死；超过此时长且车已停稳，则放开 1.2 m 钳制，
#: 改由 ≤1 m/s 的低速巡行尝试重新观测。复观没有保证；若 Track 到期仍无
#: 有效复观，TemporalRule 会锁存 STOP，不能因 Track 删除而恢复巡航。
NEAR_LOSS_RECHECK_S = 4.0

#: 低速复查阶段允许的目标速度（m/s）。
NEAR_RECHECK_SPEED_MPS = 1.0

# ---------- 任务 Agent ----------
# 以下是第一版任务层的暂定工程值，不是 D／仿真侧已经冻结的验收标准。
# 真实 CARLA 联调后必须按车辆动力学和场景重新标定，并保留原始值。
MISSION_MIN_DISTANCE_M = 1.0
MISSION_MAX_DISTANCE_M = 200.0
MISSION_CRUISE_SPEED_MPS = 5.0
#: 接近目标时的爬行下限：和底层规则一样，避免目标速度掉到 0 后重卡推不动。
MISSION_CREEP_SPEED_MPS = 1.0
MISSION_DECEL_MPS2 = 1.5
#: 判定「停稳」的速度阈值与需要保持的仿真时长。
MISSION_STANDSTILL_MPS = 0.1
MISSION_STANDSTILL_HOLD_S = 1.0
#: 退出 BLOCKED 前要求障碍持续「不挡路」的仿真时长。
#: 单帧丢失（检测晃动、Track 短暂删除）不应解除停车；实测 Town10 blocked 场景
#: 在 0.1 s 内就 obstacle_cleared 并重新给油，导致真值间距被压到 0 m。
MISSION_OBSTACLE_CLEAR_HOLD_S = 0.5
MISSION_RULE_GAIN = 0.25
MISSION_MAX_THROTTLE = 0.7
MISSION_MAX_BRAKE = 0.6
#: 单次任务规划（模型或文件）的墙钟超时。和底层推理超时是两回事。
MISSION_PLAN_MAX_S = 30.0
#: 超时后仅为迟到留痕提供的有界收尾窗口；不执行迟到计划，也不保证线程退出。
MISSION_PLAN_LATE_GRACE_S = 1.0
#: 计划所依据的观测，在计划被接受时允许的最大仿真年龄。
MISSION_MAX_PLAN_OBSERVATION_AGE_S = 5.0
#: 规划失败后仍保持 STOP 并记录的时间，用于留下「没有移动」的证据。
MISSION_POST_FAILURE_HOLD_S = 1.5

# ---------- 记录 ----------
IMAGE_EVERY_N = 5           # 每 N 帧存一张 JPEG（1 = 全存）
IMAGE_QUALITY = 85

#: 真值样本的最大有效期（毫秒）。proposal §4.2 要求真值字段带采集时刻和
#: 有效期；超过这个年龄的真值不应参与指标计算（同步模式每帧都刷新，
#: 实际年龄恒为 0，这个字段是为将来异步/跨进程场景留的）。
TRUTH_MAX_AGE_MS = 100.0
