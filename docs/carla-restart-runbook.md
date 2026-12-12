# CARLA 重启 runbook（Windows / 无桌面会话）

> 适用：`desktop-rfsd70j`（`100.73.96.42`，用户 `robin`）上的 CARLA 0.9.16 起不来或中途掉线，需要从 SSH 侧把它重新拉起来。
>
> 所有命令都在 SSH 进去后的 Windows 环境下执行（默认 shell 是 PowerShell，涉及 `schtasks` 的用 `cmd.exe /c` 包一层更稳）。以下均为已实测验证的路径，未经验证的推测不写在本文。

---

## 一、症状

| 表现 | 观测方式 |
|---|---|
| 进程不在，端口不监听 | `tasklist \| findstr /i carla` 空；`netstat -ano \| findstr :2000` 无 LISTENING |
| 计划任务"执行了"但没进程 | `schtasks /query /tn CarlaSrv /v /fo list` 显示上次运行时间"已禁用" |
| 客户端连不上 | `RuntimeError: time-out of 180000ms while waiting for the simulator`，退出码 `0xC0000409` |
| 批量验收莫名全 `invalid` | `acceptance.csv` 的 `reason` 列是 `no_summary_rc3221226505` |

---

## 二、根因

**不是 CARLA 损坏，是拿不到渲染上下文。**

判据：

```cmd
qwinsta
```

实测输出（问题发生时）：

```
 会话名              用户名                 ID  状态
>services                                            0  断开
 console                                             1  连接        （无用户名 —— 控制台无人登录）
                           robin                     2  断开
 rdp-tcp                                         65536  侦听
```

也就是说：

- `robin` 的会话（ID 2）处于**「断开」**状态（RDP 断开或锁屏），不是 Active；
- `console`（ID 1）没有任何用户登录。

在这个状态下：

1. UE 的普通**窗口模式**（`-windowed`）拿不到可用的 D3D 渲染上下文，渲染线程会在启动后 **2–3 分钟内自行退出** —— 进程消失、端口关闭、stdout/stderr 可能都是空的，看不出报错。
2. `schtasks /it`（仅交互式登录时运行）**起不来** —— 因为它要求的"用户已登录"在断开会话下不成立。

所以本文的解法核心是：**绕开对渲染会话的依赖**，不是去修会话。

---

## 三、解法：`-RenderOffScreen` 无头离屏渲染

CARLA 自带的无头模式，不依赖可见窗口。两条命令：

```bat
schtasks /create /tn CarlaHeadless /tr "\"C:\carla\CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe\" -carla-rpc-port=2000 -quality-level=Low -nosound -RenderOffScreen -ResX=800 -ResY=450" /sc once /st 23:59 /f
schtasks /run /tn CarlaHeadless
```

参数说明：

| 参数 | 作用 |
|---|---|
| `-carla-rpc-port=2000` | RPC 端口，客户端连 2000 |
| `-quality-level=Low` | 低画质，省显存 |
| `-nosound` | 无声卡环境必需 |
| **`-RenderOffScreen`** | **关键**：离屏渲染，不依赖可见窗口 |
| `-ResX / -ResY` | 离屏帧缓冲尺寸 |

> 注意用**带 `CarlaUE4\Binaries\Win64\` 的那个 exe**。顶层的 `C:\carla\CarlaUE4.exe` 在无头模式下会静默秒死（之前踩过，stdout/stderr 都是空的）。

---

## 四、验活

**等 60–90 秒**再验（地图加载需要时间，尤其首次）。

```bat
C:\vla\env310\Scripts\python.exe C:\vla\carla_ping.py
```

`carla_ping.py` 的内容（放在 `C:\vla\`，已存在）：

```python
import sys
import carla

client = carla.Client("127.0.0.1", 2000)
client.set_timeout(20.0)
try:
    print("server version:", client.get_server_version())
    world = client.get_world()
    print("world ok, actors:", len(world.get_actors()))
except Exception as exc:
    print("FAILED:", type(exc).__name__, exc)
    sys.exit(1)
```

**期望输出**：

```
server version: 0.9.16
world ok, actors: N
```

实测正常时 `N = 1`（刚起来的空世界）。只要能打印出版本号，就说明 RPC 通了。

失败会打印 `FAILED: RuntimeError time-out of 20000ms while waiting for the simulator...`，那就再等 60 秒重试一次；两次都失败说明 Launcher 没起来，去看 §五。

---

## 五、坑一：双实例（最容易被忽略）

**重复 `schtasks /run` 不会替换旧进程。**

会变成两个 `CarlaUE4-Win64-Shipping.exe` 同时 LISTENING 在 `0.0.0.0:2000`（Windows 允许端口复用），客户端连到哪一个**不可控**。表现是：一批 case 有的能跑、有的莫名 `invalid`，而且同一份代码两次跑结果不一致。

**所以每次重启前先数一遍：**

```bat
tasklist /fi "imagename eq CarlaUE4-Win64-Shipping.exe"
```

- 0 个 → 直接起；
- 1 个 → 先 `taskkill /f /im CarlaUE4-Win64-Shipping.exe`，再起；
- 多于 1 个 → **全杀再起一个**，不要只杀一个。

完整的安全重启序列（2026-12-13 实测通过）：

```bat
taskkill /F /IM CarlaUE4-Win64-Shipping.exe
schtasks /end /tn CarlaHeadless
schtasks /run /tn CarlaHeadless
```

三步都要有：`taskkill` 杀进程，`schtasks /end` 让任务计划程序那边也把状态收回去（否则它认为任务还在跑，`/run` 可能被静默忽略），最后 `/run` 才起得来唯一一个实例。验活后 `Get-Process` 应该只剩 1 个 `CarlaUE4-Win64-Shipping.exe`，`StartTime` 是刚才 `/run` 的时刻。

### 5.1 双实例不是死因（已验证排除）

清理双实例是必要的，但**它不是崩溃的根因**，这一点已经用控制变量验掉了：

| 变量 | 结果 |
|---|---|
| 双实例 → 单实例，其余不变 | 同一条 case 仍然超时（`cross_v3_d20`，`bumper_location`） |
| 单实例 + 会话 detached（显存 361 MiB） | 超时 |
| **再用 `tscon` 把会话挂回控制台**，显存 361 → **5444 MiB** | **仍然超时** |

第三行是关键：GPU 上下文确实恢复了（显存从几百 MiB 涨到 5.4 GB 说明渲染真的在跑），服务端却照样静默。所以「RDP 断开导致渲染器丢 D3D 设备」这个假设被排除，`tscon` 不是解法。

顺带排除的还有资源耗尽：两个实例同时存在时显存也只有 361 MiB，系统日志里**没有** TDR（`nvlddmkm` 4101），只有 12-11 的 Kernel-Power 睡眠/唤醒记录。进程活着、端口在听、几乎不占显存 —— 那不是被挤爆，是当时渲染本来就没在出力。

### 5.2 两个候选：子步配置越界、`-RenderOffScreen` 本身

崩溃前 stderr 的第一行就是答案：

```
WARNING: synchronous mode and substepping are enabled but the values for the
simulation are not valid. The values should fulfil
fixed_delta_seconds <= max_substep_delta_time * max_substeps.
Be very careful about that, the time deltas are not guaranteed.
```

对账很容易：验收用 `--fps 5` → `fixed_delta_seconds = 0.2 s`；服务端默认 `max_substep_delta_time(0.01) * max_substeps(10) = 0.1 s`。**0.2 > 0.1，越界两倍。** CARLA 只警告一句就继续跑，物理时间步长不再保证 —— 表现就是「跑几个 tick 之后某一次 tick 卡死」，而且卡在读 `bounding_box` 这种最基础的属性上，因为出问题的是仿真时钟，不是模型也不是相机。

这也解释了为什么它是概率性的：v3 那批八条里 2 条同样崩在同一处，成功率 6/8。

**修复**（`campus_vla/sim/world.py` 的 `fit_substepping()`）：把 `max_substeps` 抬到 `ceil(delta_s / max_substep_delta_time)`（fps 5 时 10 → 20）。只改子步**数量**、不动子步**时长**，不用降低物理精度去换合规。

**判据**：修好之后那条 WARNING 应该消失 —— 这是比「跑完没崩」更快的验证信号。

### 5.3 另一条候选：`-RenderOffScreen` 本身（尚未定论）

上一条的子步越界确实存在，但它**未必是崩溃的全部原因**。两个关键对照：

| 对照 | 结果 | 说明 |
|---|---|---|
| `--adapter mock`（无权重、不吃显存） | 同样在第 5–6 帧冻结 | 我们自己的任何代码都无法解释，排除新改动 |
| 裸 CARLA tick 探针（空世界，只 tick，不 spawn） | 40 次全过，一次没卡 | 服务端本身能 tick |
| v3 那批（窗口模式 CARLA） | 6/8 valid | 同一份 fps 5 配置 |

两个对照的交集是「**有物理体 + 有渲染**」；而 v3 与现在的唯一差别是 CARLA 从窗口模式换成了 `-RenderOffScreen`。所以 `-RenderOffScreen` 是同等量级、甚至更可能的候选。

**待办**：`tscon` 之后会话已恢复 Active，窗口模式具备启动条件。用窗口模式（去掉 `-RenderOffScreen`）+ `--adapter mock` 复验一次即可定性 —— mock 不加载权重，是最便宜的判据。

> 状态标注：本节结论**未定**。定论出来后请删掉这段标注并把结论写实。

---

## 六、坑二：日志看不出进度

`run_acceptance.py` 把子进程输出重定向到文件时，**Python 是块缓冲的**：日志可能长时间只停在 `RUN <命令>` 那一行，后面的输出要等缓冲区满或进程结束才落盘。

**这不代表卡住。** 判断进度看这两个，不要看日志内容：

```powershell
# 1) 输出目录的 mtime —— 有新 case 完成就会更新
Get-Item C:\vla\campus_repo\runs\acceptance\<run-id> | Select LastWriteTime

# 2) 进程的启动时间与累计 CPU —— CPU 在涨就还活着
Get-Process python* | Select-Object Id,StartTime,CPU
```

正常一条 case 耗时约 3–5 分钟（35 s 仿真时长 + 模型冷启）。

---

## 七、兜底路径：pi agent

当连 `-RenderOffScreen` 都失败时（例如需要真正的交互式桌面），有一个兜底：让 pi agent 在桌面会话里代起 CARLA。

```
C:\Users\robin\.pi\agent\bin\pi.cmd
```

支持非交互调用：

| 用法 | 说明 |
|---|---|
| `pi -p "<prompt>"` | `--print`，处理完即退出 |
| `--mode text\|json\|rpc` | 输出格式，默认 `text` |

> **状态：目前未启用。** 无头模式（§三）已经够用，这条只是写下来备用，不要一上来就用。

---

## 八、硬约束（别踩）

1. **不要反复 `schtasks /create` 同一个任务名** —— 每次 `/create` 会重建实例，叠加 §五 的双实例问题。`/create` 一次，之后只用 `/run`。
2. **不要改 `DefaultEngine.ini`。** 渲染参数一律走命令行，改 ini 会影响这台机器上所有 UE 项目。
3. **不要用顶层 `C:\carla\CarlaUE4.exe`** 起服务端，用 `Binaries\Win64\CarlaUE4-Win64-Shipping.exe`。
4. **重启后一定要验活再跑验收**（§四），不要在端口还没起来的时候起批量任务 —— 那会产出一批 `no_summary_rc3221226505` 的假 `invalid`。

---

## 附：本文相关的一次实际故障

2026-12-12 夜间，v4 批量验收八条全 `invalid`，`reason` 全为 `no_summary_rc3221226505`，日志里是 `time-out of 180000ms while waiting for the simulator`，崩溃点在 `campus_vla/sim/world.py` 的 `bumper_location()` 读包围盒处 —— 最基础的 RPC 调用。

排查结论：**CARLA 在跑批中途掉线，属仿真器问题，不是模型或适配器代码问题。** 同一现象在 12-07 的 `diag_noop.py` 里也出现过。

> 注意：当时那台机器上还留着**用 `-windowed` 模式起的旧进程**，与本文的 `-RenderOffScreen` 方案是两个不同的启动方式。切换到无头模式后仍需按 §五 先清理旧实例。
