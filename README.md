# 双臂按键流程：悬停点和任务点均使用 MoveJ

**2026-11-11 当前测试副本已暂停刺手动作。** 新入口 `auto_dwell_flow.py` 在两个右臂任务位各保持 5 秒，再按原路径返回；不连接 ID2/ID3。`auto_needle_flow.py` 命令行也已转至此模式，不再接受旧装针接续参数。新语音中的力阈值描述与“开始扎针”均为固定演示台词，实际仍保持5秒；开始/结束播报为“扎针开始/扎针结束”。监测UI仅保留数据连接和三轴力变化。

本轮操作、备份和传感器界面说明见 [不扎针保持5秒与触觉监测](不扎针保持5秒与触觉监测_20261111.md)。以下内容保留为原按键流程参考，旧刺手测试入口不用于本轮运行。

每个任务点按如下顺序运动：

1. 两臂处于初始位、电机接近 0 rad；押手闭合到 9 rad。
2. 左臂 MoveJ 到悬停点，再慢速 MoveJ 到任务点；押手展开到 1.0 rad 并保持。
3. 右臂 MoveJ 到悬停点，再慢速 MoveJ 到任务点；用现有刺手 UI 操作，完全退针后按 Enter。
4. 右臂 MoveJ 到悬停点，再 MoveJ 回初始位；左臂按同样顺序回位，押手回 0 rad。
5. 重复其余点位；全部完成后电机失能，失能会释放力矩。

悬停点是人工采集的实际目标，参考位置为各臂自己的 World 坐标中任务点上方约 80 mm。程序检查悬停点 World Z 高于任务点，并显示与参考位置的偏差，不强制 1 mm 精度。每段都用关节目标 MoveJ，因此中间 TCP 轨迹**不保证竖直，也不保证不低于任务点**。手动填写或采集的悬停关节角、工具、两臂及线缆的完整运动轨迹需要现场确认。

运动过程中持续检查关节及 TCP 到位、控制器错误、电机反馈和扭矩，冻结保持总时限为 300 秒；异常时尝试停止，不自动退针或回位。软件停止不是独立急停。当前配置不检查笛卡尔工作空间，也不计算完整路径碰撞、最小间隙或人体安全。

## 悬停位只读采集

现有 `points.py` 包含初始及任务点；悬停点的**关节角需要另行获得**，不能把 TCP 的 Z 数字直接加到关节角上。查看各端点：

```bash
/home/lzx/venvs/dualarm_offline/bin/python app.py hover-info
```

由熟悉设备的人员在空载条件下，将单臂移动至显示的 World 悬停位，停稳后只读采集（示例：第一点左臂）：

```bash
/home/lzx/venvs/dualarm_offline/bin/python app.py capture-hover --live --slot 1 --side left
```

依次采集第一、二点的左右臂，共四个悬停点。采集命令只读，不发送运动命令；采集记录写入 `points.py` 的 `LEFT_HOVER_1` 等关节数组及配套 `LEFT_HOVER_1_POSE` 等位姿，同时同步 `recipe.json`。`points.py` 是后续运行时的点位来源。程序显示采集点相对于任务点的偏差，须人工核对；已有悬停位默认不覆盖，需明确加 `--replace-hover`。采集日志包含两个文件的修改前副本。

## 检查与测试

```bash
/home/lzx/venvs/dualarm_offline/bin/python app.py check
/home/lzx/venvs/dualarm_offline/bin/python app.py demo --auto --count 2
/home/lzx/venvs/dualarm_offline/bin/python -m unittest test_keyflow test_joint_sequence_test test_motor_range test_motor_step test_compare_state
```

未采全悬停点时 `check` 和实机流程将拒绝运行。`check` 仅检查配置、端点和坐标关系，生成计划和待填写的验证记录模板，不验证机械碰撞或实机响应；`demo` 使用模拟设备。实机入口要求 `app.py run --live --review 已完成的验证记录.json`，记录必须反映当前点位、配置和代码的真实验证，不能用模拟结果代替。计划与代码和配置哈希绑定，更改后需要重新生成。

`staged_bench.py` 是独立的空载完整流程测试，默认只预览；加 `--live` 后，每段机械臂及电机运动前均等待操作者确认。加 `--speak --tts-backend windows` 可在每段确认前及到位后播报；支持可选语音启动，逐段 Enter 保留。针必须始终完全退出，仿体移开，不进行刺手 UI 进针。每次冻结后的 300 秒总保持计时包括逐段确认等待，超时会停止并尝试失能电机。该测试完成本身不等于全自动流程已完成实机验证，也不自动填写验证记录。两轮执行命令见 [空载实机两轮操作](空载实机两轮操作_逐段确认与语音自动.md)。

`app.py state --live` 只读双臂，不改点位；`joint_sequence_test.py` 是独立的双臂直接 MoveJ 测试，不包含悬停和电机控制。旧版本说明保存于 `archive/README_hover_previous.md`，不适用于当前实现。

## 语音启动与步骤播报（2026-11-10）

当前固定问答模式：`--fixed-dialogue` 听到“膝骨关节炎”后播放固定台词，确认播放完成才启动现有两点流程，逐点手动针刺和退针 Enter 保留，并自动启用中文女声阶段播报。可加 `--command-grammar` 使用已测试的定向词表。先运行 `python app.py demo --count 2 --fixed-dialogue --command-grammar --mic-device pulse` 做两点离线交互演练。WSL 使用 Windows 默认麦克风与 WSLg 音频，无需先将大疆 USB 转接给 WSL。安装和逐步检查见 [固定问答与 WSL 大疆麦克风说明](固定问答语音启动_WSL大疆麦克风_操作说明.md)。

可选 `--voice-start --speak`：只用“确认扎针”替代整轮启动 Enter，逐点手动针刺与退针 Enter 确认保留，执行现有固定过程点。安装状态、音频检查、离线演练、实机重新验证及服务器 7863 网页接口识别方法见 [语音启动与步骤播报操作说明](语音启动与步骤播报_操作说明.md)。本次代码更新会改变计划哈希，旧逐段/审核记录不能直接用于新版本。

