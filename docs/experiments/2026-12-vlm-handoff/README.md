# VLM 校园任务与停让复核 · DL4

组内打包时请保留 [PR #32 的稳定源码 c502538](https://github.com/AIE1903/campus-bus-carla/tree/c5025386f3c1702474a8d8425e2f3b3a6db04b5f) 和 [CampusVLM_c502538.zip](CampusVLM_c502538.zip)。源码已单独收录时，复核包只需一份。[SHA256SUMS](SHA256SUMS) 用于校验下载文件。实验补丁仅在 ZIP 内，默认驾驶代码不变。

## 普通电脑离线复核

完整解压，在 `CampusVLM` 目录使用 Python 3.11 标准库运行

```text
python -B -X utf8 verify.py
```

程序核对文件摘要和四份补丁清单，再读取去重后的空路批次记录，按自车位姿投影复算六趟诊断的恢复时间。打开 `results/recovery.png` 查看二次停车，`results/diagnostics.csv` 可直接用于合稿。复核无需 CARLA、GPU 或模型，不能替代新一轮驾驶。

## 版本与运行

- 稳定源码使用 `c5025386f3c1702474a8d8425e2f3b3a6db04b5f`。如需独立源码包，可从含该提交的 Git 仓库运行 `git archive --format=zip --output=CampusVLM_source_c502538.zip c5025386f3c1702474a8d8425e2f3b3a6db04b5f`。
- [校园环境与运行方式](../../campus-acceptance.md)使用 CARLA 0.9.16、下园地图和校巴。Qwen2.5-VL-7B-Instruct 在开始时生成一次 JSON 技能计划，路线跟随与视觉规则负责执行。属于混合系统。以这个版本的 [requirements.txt](../../../requirements.txt) 和 [requirements-qwen.txt](../../../requirements-qwen.txt) 为准。
- 四份 `source/*-overlay.zip` 各自基于 c502538。若需复现实验，每次在新解压目录上仅覆盖对应的一份。复核包内的英文 README 提供标定目录及 P1d 命令预览。禁止把后续候选成绩记在稳定源码名下。

在已有模型和仿真环境的源码根目录运行空路验收

```text
python scripts/run_validation_matrix.py --suite campus-integrated --routes missions/undergarden_routes.json --stations missions/undergarden_stations.json --require-verified-stations --model Qwen/Qwen2.5-VL-7B-Instruct --max-plan-s 240
```

## 实验边界

| 数据 | 可核对的结论 |
| --- | --- |
| 校园空路 | 同帧修复后的五份清单中，c01 两站 2/2、c02 四站 5/5，均计划匹配、零碰撞。 |
| 直段部分遮挡横穿 | P1 复行 2.70 s 后越过终点。P1b 单次 79.63/80 m，恢复 2.80 s，零碰撞，车人三维交叠为 0 帧。 |
| 跟车 | P1、P1b、P1d 分别为 5.60、7.75、7.20 s，均超过 5 s。P1c 仅行驶 0.15 m，未形成可评价交互。 |
| 观测时序 | P1c → P1d 的过期动作帧由 422/801 降到 2/801。P1d 停稳峰值 0.196 m/s，释放后发生二次制动，仍未达标。 |

恢复按交互清空后沿路线前进至少 3 m 且速度达到 1 m/s 计算。P1d 的局部复检记录为 `crop_ambiguous`，缺少对应原图和被拒候选框，具体子原因未定。未扩跑正式 24 趟。

[组内历史实验包](https://github.com/AIE1903/campus-bus-carla/tree/fb30203ed68883eb117e16ff0a4218112d1f37a8/docs/experiments/2026-12-handoff)的学校 108 趟中，Qwen v6 按共享主任务重评为 5/27，其中空路巡航 2/3、横穿 0/12、跟车 0/9、含公共站控的混行 3/3。该批次独立列示，不与本页空路或停让诊断合计。
