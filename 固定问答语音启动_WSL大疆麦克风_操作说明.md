# 固定问答启动两点流程：WSL + 大疆 USB 麦克风

更新日期：2026-11-10。本说明对应本次新策略；不需要服务器或大模型。

## 实现的交互

1. 先在控制终端运行带 `--fixed-dialogue` 的程序，使其进入语音等待。
2. 对麦克风单独说：**膝骨关节炎**。
3. 程序识别到完整句子后关闭麦克风，通过笔记本扬声器播放固定展示台词：**可通过鹤顶、血海、梁丘等穴位来治疗，识别到鹤顶、血海穴**。其中“识别到”也是预设台词，当前没有新增穴位视觉识别或名称到坐标的映射。
4. 音频播放器成功完成并返回后，自动启动当前两点流程，不再说“确认扎针”，也不按启动 Enter。
5. 左押手到位、开始展开、右刺手到位、左右臂回初始位等阶段继续播报。
6. 每个点的针刺手法仍通过原刺手 UI 手动操作；你确认完全退针后在控制终端按 Enter，再执行回程及下一点。

两个过程点仍来自现有 `points.py`，与台词中的穴位名称没有映射关系。

```text
大疆麦克风 → Windows 默认输入 → WSLg → Vosk 最终识别
                                                  ↓
                                           匹配“膝骨关节炎”
                                                  ↓
                         关闭录音 → 播放固定回答 → 等待播放完成
                                                  ↓
                 两点自动运动 + 阶段播报 + 每点手动针刺/退针 Enter
```

## USB 需要挂载到 WSL 吗？

**本方案不需要。先让大疆麦克风由 Windows 正常使用，再通过 WSLg 转发音频。**

当前实测环境：

- WSL2，发行版 `Ubuntu-22.04`。
- 已存在 `/mnt/wslg/PulseServer` 音频服务套接字。
- `PULSE_SERVER` 已指向 `unix:/mnt/wslg/PulseServer`。
- 没有 `/dev/snd`；在 WSLg 音频方案中，这不等于没有可用录音或播报能力。
- Python 包和中文模型已就绪；后续检查确认 PortAudio、eSpeak 和 PulseAudio 客户端工具也已安装，WSL 能列出 `pulse` 输入设备。
- 你说明麦克风曾在 Windows 插上即用，目前还未插入，因此没有做 DJI 的现场收音验证。

微软 WSLg 本身通过 PulseAudio/RDP 提供麦克风输入和扬声器输出：[WSLg 官方说明](https://github.com/microsoft/wslg)。

`usbipd attach` 是另一条把 USB 设备直接交给 Linux 的路线，设备交给 WSL 时 Windows 无法继续使用它，不适合与本方案同时使用：[微软 USB 连接文档](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)。麦克风也不需要像 U 盘那样挂载文件系统。

如果以前把这只麦克风交给了 WSL，应先在 Windows PowerShell 用 `usbipd list` 核对，再仅对该麦克风执行 `usbipd detach --busid 实际编号`。不要解绑机器人、电机或其他已在用的 USB 设备。

## 你需要完成的第一步：Windows 收音与输出设置

1. 把你之前验证能录音的大疆 USB 设备插到笔记本，保持发射器与接收器按原有方式连接。
2. Windows“设置 → 系统 → 声音 → 输入”选择这只麦克风，确认说话时输入音量条会动；必要时在“更多声音设置 → 录制”中将其设为默认设备和默认通信设备。
3. 用 Windows 录音工具录下“膝骨关节炎”并回放，确认收的是大疆的声音。
4. Windows“声音 → 输出”选择笔记本扬声器或实际使用的音箱。插入 USB 音频设备可能改变默认输出，注意别把播报送到没有接耳机的大疆输出端。
5. 如果收不到声音，检查 Windows 麦克风隐私权限，允许应用及桌面应用访问麦克风。

**麦克风收音，扬声器播放回答。**WSL 不需要再驱动笔记本内置麦克风来“说话”。

## 第二步：WSL 补齐系统音频组件

在你平时控制机器人的 WSL Ubuntu 终端执行：

```bash
sudo apt-get install -y libportaudio2 libasound2-plugins espeak-ng libespeak1 pulseaudio-utils alsa-utils
```

之前系统安装曾遇到 `sudo: a password is required`；后续检查已确认相关组件存在，因此现有环境通常无需重复安装。上面的命令可供缺少组件或重建环境时使用。密码只在你的终端输入。若软件源索引过期，先运行 `sudo apt-get update` 再重试。

组件作用：PortAudio 给 sounddevice 使用；ALSA Pulse 插件把录音接到 WSLg；eSpeak 给 pyttsx3 合成中文；PulseAudio 工具负责查看、录音和播放。

Python 依赖已安装在 `/home/lzx/venvs/dualarm_offline`，本次无需增加新的 Python 包。

## 第三步：在当前 WSL 终端启用项目音频路由

```bash
cd /home/lzx/rm_XT_projects/dual_arm_keyflow
source /home/lzx/venvs/dualarm_offline/bin/activate
source ./wslg_audio_env.sh

python voice_tools.py doctor
python voice_tools.py devices
pactl list short sources
pactl list short sinks
```

`wslg_audio_env.sh` 设置当前终端的 `PULSE_SERVER`、`ALSA_CONFIG_PATH`，使用项目内的 `wslg_asound.conf`。不修改系统或你的全局 ALSA 配置，不重启 WSL、不改变 USB 归属。

`devices` 中应能找到项目声明的 `wslg` 输入设备；PulseAudio 中常显示 `RDPSource`、`RDPSink` 等虚拟设备名称。大疆具体由 Windows 默认输入选择，WSL 中不一定能直接看到 DJI 名字。

如果默认录音源是扬声器回环 `RDPSink.monitor`，且列表确实存在 `RDPSource`，可以纠正为：

```bash
pactl set-default-source RDPSource
```

每个新开的控制终端都需要重新 `source ./wslg_audio_env.sh`。不要另起一个本地 PulseAudio 服务覆盖 WSLg 的 `PULSE_SERVER`。

## 第四步：只测声音和固定问答，不连接机器人

先测试播报：

WSL 当前默认使用 Windows 已安装的中文女声 `Microsoft Huihui Desktop`，固定回答和阶段提示共用该音色。系统语音进程常驻，减少逐句重新启动带来的间隔，不需要联网下载音频。已在本机完成一次短句实际播放及完成反馈检查，具体听感仍需现场试听。

可用 `python voice_tools.py speak` 试听，用 `python voice_tools.py voices` 查看 Windows 已安装音色。加 `--tts-backend espeak` 可切回原 `sit/cmn+f3` 合成女声。普通 Linux 默认仍使用 eSpeak；Windows 模式通过系统默认输出设备播报。

```bash
python voice_tools.py speak --text '可通过鹤顶、血海、梁丘等穴位来治疗，识别到鹤顶、血海穴'
```

再测试识别：

```bash
python voice_tools.py listen --phrase 膝骨关节炎 --mic-device wslg
```

单独说“膝骨关节炎”，说完稍停顿。程序只匹配完整识别结果，自动忽略 Vosk 插入的空格、标点；“不是膝骨关节炎”“膝骨关节炎不要开始”等长句不会匹配。现场仍需检查识别文本，不能把匹配规则理解为已验证的识别准确率。

然后测试“听到问题 → 播放固定回答 → 等回答结束”的完整音频交互：

```bash
python voice_tools.py dialogue --mic-device wslg
```

**这三个检查命令都不连接机器人，也不会启动实机。**

如果 `--mic-device wslg` 没有对应设备，先看 `devices` 输出和系统组件是否装齐；也可以按实际设备编号指定，例如 `--mic-device 2`。不要把示例编号当成你的真实编号。

### 如果“膝”被识别成“新、诶”

当前小模型词表包含“膝”和“骨关节炎”，不需要存在整个不分词的“膝骨关节炎”词条才能组合识别。通用听写模型的声学判断、词语概率以及录音质量都可能影响结果，不能只根据误识别文本归因于发音。

先回放录音确认收的是耳机/大疆麦克风而非远处的笔记本麦克风，听声音是否清楚、是否有削波或杂音。随后可用定向词表进行音频对比：

```bash
python voice_tools.py listen --phrase 膝骨关节炎 --mic-device pulse --command-grammar
```

按你的实际设备将 `pulse` 换成 `wslg` 或设备编号。该选项使用模型里已有的“膝 骨关节炎”等分词，并保留否定句及 `[unk]` 未知词出口，仍不接受“新骨关节炎”“诶骨关节炎”作为启动别名。支持动态词表的模型可用此方式限制识别范围，参考 [Vosk 官方适配说明](https://alphacephei.com/vosk/adaptation)。

定向词表会改变识别偏好，仍可能把其他声音解成候选词。请同时测试目标句、普通聊天、“不是膝骨关节炎”“不要开始”等，比较正确识别与误匹配。**`voice_tools.py` 的 `listen/dialogue` 不连接机器人。流程入口现已支持相同的 `--command-grammar` 可选参数；先完成下面的离线交互验证，再按原有要求开展当前版本的实机验证。**

需要区分 Windows 收音问题和 Vosk 识别问题时，可独立录音回放：

```bash
parecord --file-format=wav --rate=16000 --channels=1 /tmp/dji_voice_check.wav
```

说话几秒后 Ctrl+C 结束，再运行：

```bash
paplay /tmp/dji_voice_check.wav
```

## 第五步：两点离线演练

```bash
python app.py demo --count 2 --fixed-dialogue --command-grammar --mic-device pulse
```

`--fixed-dialogue` 自动启用阶段播报，无需另加 `--speak`。`--command-grammar` 使用与独立音频测试相同的词表。这里使用已识别成功的 `pulse` 设备，也可按实际设备列表改成 `wslg`。运行后按以下顺序体验：

1. 终端提示等待“膝骨关节炎”，你说出这句话。
2. 听到固定回答，回答播放结束后模拟流程自动开始。
3. 听到左右臂到点播报后，在两个模拟点分别按 Enter，观察模拟回程。

该入口使用模拟设备和演练坐标，不连接真实机械臂、电机。不要操作真实刺手 UI。终端应保持可交互，`--fixed-dialogue` 不能与 `--auto` 或 `--voice-start` 同用。

## 实机入口及原有验证要求

本次修改了代码，计划哈希再次变化，需要按当前版本重新生成计划并完成相应验证，历史记录保留为历史证据。

```bash
python app.py check
python staged_bench.py
```

受控现场完成新版本逐段空载测试后，自动空载入口可使用：

```bash
python auto_empty_bench.py --stage-log logs/新的逐段记录目录 --live --fixed-dialogue --command-grammar --mic-device pulse
```

空载入口保持针完全退出，不操作针刺，播报也会说明空载演练。逐段实机测试现可用 `python staged_bench.py --live --speak --tts-backend windows`，每段运动前播报并等待人工确认；完整两轮命令见 [空载实机两轮操作](空载实机两轮操作_逐段确认与语音自动.md)。

完整实机流程只有在当前代码、点位、配置的完整审核记录有效后才能使用：

```bash
python app.py run --live --review 当前已完成的审核记录.json --fixed-dialogue --command-grammar --mic-device pulse
```

它保留原有到位、反馈、冻结时限及审核检查。本次接入没有完成旧交接中尚缺的接触、负载和故障停止验证，也没有执行任何真实运动。

## “回答完再开始”如何保证

- 麦克风在匹配问题后关闭，回答和阶段播报不会被当成下一次启动口令。
- WSL 默认通过独立语音进程调用 Windows `SpeechSynthesizer.Speak`，返回后再发送本条播放完成反馈。语音名称和文本通过 JSON 传输，不作为终端代码执行。
- 选择 eSpeak 后端时，pyttsx3 在独立进程合成 WAV，并通过 `paplay` 播放；程序检查播放器退出状态后才发送本条完成反馈。
- 启动等待期间仍读取机械臂状态；此时尚未初始化或使能押手电机。
- 播放失败、进程退出、超时或 Ctrl+C 都不会当成回答成功，不会进入自动运动。
- 播放完成表示音频软件链路成功结束，无法检测 Windows 音量为零、扬声器被静音或实际是否听到，所以仍须先做音频检查。
- 流程阶段提示继续异步播放，不阻塞机械臂、电机监控；可能因播放排队有短暂延迟。
- 每轮只监听一次，整轮结束后不自动重新待命。需要再次展示时重新运行命令。

`FIXED_QUESTION`、`FIXED_ANSWER` 位于 `speech_io.py`，以后修改展示台词可在该文件调整；修改会影响代码哈希。

## 当前实机短句

| 阶段 | 播报 |
| --- | --- |
| 左臂到鹤顶穴点位 | 左手到鹤顶穴，开始撑皮。 |
| 展开稳定 | 撑皮完成。 |
| 右臂到鹤顶穴点位 | 右手到鹤顶穴，请开始扎针。 |
| 右臂回初始位 | 右手已归位。 |
| 左臂回初始位 | 左手已归位。 |
| 第二点 | 同样提示，将“鹤顶穴”换为“血海穴”。 |
| 整轮完成 | 流程完成。 |

退针后按 Enter 的要求继续显示在终端。离线和空载演练中，右手到位播报“等待确认”，终端仍明确显示空载和针完全退出的要求，不提示实际针刺。语音不再播报“空载”。

“鹤顶穴”和“血海穴”是人为指定给两个固定过程点的名称，不代表系统已经识别或验证真实穴位，原有坐标不因此改变。

## 软件验证结果

当前 **82 项测试通过**。定向词表由 `speech_io.py` 统一配置，音频工具与流程入口共用；它仍需通过显式 `--command-grammar` 启用，不能单独使用该参数。日志中的 `voice_start_waiting` 记录实际短语及使用的词表。验证覆盖固定问答只匹配目标句、回答完成先于运动、播放错误/超时不启动、等待播报时持续状态检查、两次退针 Enter 保留、与原两点流程的运动命令一致，以及词表保留未知词/否定句、不接受误识别别名。新增验证覆盖 Windows 播放完成消息匹配、错误不作为成功，以及精简播报仍在到位检查之后发出。

另已通过 Python 编译检查和 WSLg 环境脚本语法检查；真实中文模型可加载定向词表并处理静音输入。当前已收到现场语音识别结果，但仍需核对实际收音设备、目标词识别率和非目标句误匹配，尚未完成这套交互与机械臂的实机联调。
