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

## 四·五、**跑验收前必须补的一步**：切到 LG600 测试直道（缺了整批白跑）

这是本项目代价最大的一次事故，单独列一节。

**先说清两张图**：`LG600` 是 80 m 测试直道，八条验收用例（横穿、跟驰）按它校准；**真实校园地图是整片下院** `undergarden_real`。下面这条自动切图是为验收用例服务的，跑真实路线时要显式放行，否则会被拉回直道。

**症状**：重启后 `ping` 一切正常、跑批也不报错，但所有数都是假的 —— 自车被路网别住、速度掉到 0.01 m/s、`truth_collision` 连几百帧为真、场景里的行人永远触发不了（全部 `no_encounter`）。

**根因**：这个 build **忽略命令行里的地图参数**。无论 `schtasks` 的 `/tr` 里写没写 `/Game/map_package/Maps/LG600/LG600`，起来的都是默认图 `undergarden/Maps/undergarden_real/undergarden_real`——那是真实校园地图，不是错图（`/change` 和 `delete`+`create` 两种改法都试过，都被忽略）。

**唯一有效的办法是客户端主动切图**：

```bat
C:\vla\env310\Scripts\python.exe C:\vla\load_lg600.py
```

对应一行 `client.load_world("LG600")`，约 2.6 s 完成；切完之后世界留在服务端，后续所有 run 继承（`world.py` 传 `town=None` 即「用服务端当前地图」）。

**怎么确认切成功了**：`show_settings.py` 的首字段必须是

```
map=map_package/Maps/LG600/LG600
```

`configs/` 里的常量是 `CAMPUS_MAP = "map_package/Maps/LG600/LG600"`。

**代码侧已经改成不再依赖人的记性**：`world.py` 的 `_check_map()` 现在发现地图不对会自己 `load_world(短名)`，切不过去直接抛错，不再只打印一句 ⚠️ 就继续跑。真想在别的图上跑算法，设 `CAMPUS_ALLOW_OTHER_MAP=1` 退回旧的只告警行为。

> **教训**：`⚠️ 当前地图是 undergarden_real，不是预期的 LG600` 这行字从第一个 run 就在屏幕上。它被当成排版噪声读过去了，代价是整批验收作废、外加一整夜的错误归因。**告警被当噪声，比没有告警更危险。**

---

## 四·六、SSH 下的小坑

在 SSH 非交互会话里跑 `.bat` 时，`timeout /t N` 会报「不支持输入重新定向」，延时要用：

```bat
ping -n 4 127.0.0.1 >nul
```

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

### 5.2 真正的根因：`fixed_delta_seconds = 0.2 s`（fps 5）

崩溃前 stderr 里的子步 WARNING 一度把我们带偏，但它只是同一条 config 里的伴生噪声。**决定性的对照实验**是下面这四组，只动 `--fps`：

| 配置 | `delta_s` | 子步约束 | 结果 |
|---|---|---|---|
| mock @ fps 5，子步 (10, 0.01) | 0.2 | 乘积 0.1 ✗ | 冻在第 5–6 帧 |
| mock @ fps 5，子步 (20, 0.01) | 0.2 | 乘积 ✓，范围 [1,16] ✗ | 冻在第 6 帧 |
| mock @ fps 5，子步 (16, 0.0125) | 0.2 | **两条全 ✓** | **还是冻在第 6 帧** |
| mock @ fps 10，子步 (20, 0.01) | 0.1 | 范围 ✗ | **350 tick 全过** |

后两行说明子步约束**既非充分也非必要**。真正的分界是 `delta_s` 是 0.2 s 还是 0.1 s：fps 5 下每 tick 墙钟 ≈0.67 s，fps 10 下 ≈0.016 s —— **慢 40 倍然后卡死**。

判定门槛要「有物理体」：裸 tick 探针（空世界、不 spawn）40 次全过，而 mock（没有任何相机需求）照样冻 —— 进退化分支的是**物理推进**，不是渲染。

**结论与对策**

- 验收默认改成 `fps 10` + `plan-every 40`（规划间隔仍是 4 仿真秒，与旧口径等价）；
- `-RenderOffScreen` 无头渲染**清白**：上面 fps 10 那组就是在无头模式下跑通的；
- `fit_substepping()` 保留，但定位是**消警告**、顺带把服务端默认的越界值 `max_substeps=20` 压回合法区间 —— 它不是根因，别写错；
- 撞过这个坑的人记住一条：**看到「跑几个 tick 就卡死、ping 却正常」，先查 `fixed_delta_seconds`。**

### 5.3 另一个独立的坑：spawn 落点被判碰撞

```
RuntimeError: Spawn failed because of collision at spawn position
```

概率性出现（同一条 case 有时能跑、有时不能），即使世界里只有 spectator。原因是 `_settle()` 之后自车位姿仍会轻微抖动，`offset_m` 那个落点偶尔压到路缘或建筑。现在的做法是沿前向/垂直小步试探（纵向 ≤3 m、垂直 ≤1.5 m）后再报错，成功时会打印：

```
⚠️  spawn 落点碰撞，偏移 (+1.5, +0.5) m 后成功
```

看到这行就说明场景落点被占了 —— 归类时和「CARLA 掉线」分开，它不是仿真器问题。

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
