# 第 3 章 动作

> 神经网络看得再准、盘算得再周全，归根结底都得化成几十个数字打到电机上。动作输出层向来是端到端这条路线上容易被低估的地方，也是 2024 到 2025 年这轮 VLA 分歧最集中的地方。

---

设想一台双臂机器人在折 T 恤。刚开头一切顺利，机械臂抓住领口，抖了一下展平，开始往中间折叠。折到一半动作却变了样：手臂不再平滑地往内收，而是一顿一停地抖动，每隔一小会儿才挪上一小步。T 恤最终被它折成了一团揉皱的东西。

假设机械本体挑不出毛病，1kHz 力控（按力的目标值闭环）测试也早已通过，那么问题就出在网络这一头。

再假设这一版 VLA 输出的是 7-DoF（七个关节自由度）动作的离散 token，每个关节各划出 256 个 bin。模型以 5Hz 的频率逐步吐出动作，下游只靠一个简陋的 zero-order hold（保持上一帧值不变）撑到电机的控制频率。5Hz 的离散指令接上 1kHz 的伺服回路，肉眼看去自然像在抽搐：电机把这一步拉过去，停住，等 200 毫秒后下一个 token 到了再拉一次。指令又只能落在格点上，要是按 360 度满量程均分，相邻 bin 就差了 1.4 度。

这类毛病并非个例。从 RT-1 这一脉下来，凡是逐维、逐时间步把动作切成 256 格的做法，走到高频的精细操作面前普遍表现不佳。问题不在于网络聪不聪明，动作输出层的频率与表示方式，很大程度上决定了这台机器能接下哪类任务。2023 年的 ACT 与 Diffusion Policy 已经在琢磨这个关口，到 2024 年下半年 π0 问世，它才成了 VLA 绕不开的话题。

---

先把动作空间的几种选法摊在台面上。

**关节角（joint position）**。直接输出每个关节的目标角度。优点是同底层控制器的接口最干净，算出来直接送进 PD 控制器（按位置误差比例-微分反馈）便算交差。缺点在于网络得自己吃透整台机器人的运动学，单是一句“我要把手伸到杯子前”，就得在肚子里折算成 7 个关节各自要转动的度数。这种映射绕得厉害，吃起数据来效率不高。

**末端位姿（end-effector pose，机械臂最末端工具的位置加朝向）**。输出 6-DoF（三个平移加三个旋转）末端的位置与姿态，全交由下游的 IK 求解器解算为关节角。优点是天生同视觉空间对齐，“杯子在那里”与“末端移到那里”处在同一套坐标系里。缺点则全堆在下游：IK 求解常会遇上奇异点与多解问题，机械臂自身的物理构型也会反过来限制动作。

**Delta（增量）**。只输出当前末端位姿到下一帧的微小增量。优点在于网络只需学着做局部修正，数据分布收得更窄，RT-1、RT-2 与 OpenVLA 等模型走的都是这条路。缺点则是误差可能层层累积。一段 30 秒的动作按 20Hz 算有 600 帧 delta，要是开环执行，每帧又都朝同一方向偏差 1mm，叠下来就是 60cm；闭环执行时策略不断重看相机，这种误差大半会被纠正。

**关节速度 / 力矩**。直接输出 dq/dt 或 tau。关节速度有人在用，DROID 上训练的 π0-FAST 就是如此。直接输出力矩的则少见，一个原因是 teleop 采集到的大多是位置数据，换算成力矩，算不准也稳不住。Diffusion Policy 那篇 paper 比过位置与速度两种控制，结论是前者更好。

真到了实际部署，动作空间多半随遥操作的方式而定。OpenVLA、Octo 默认输出 6 + 1 维的末端 delta 搭配夹爪开合度，同 SpaceMouse、VR 手柄这类 teleop 设备的输出最合得来。ALOHA 那样的主从双臂平台记录的是关节角，π0 的动作也以关节角加夹爪开度为主。这些默认配置大多由现成的工具链定下来，未必是经受过充分实验检验的最优解。

---

不妨再把目光拉回到 RT-1 与 π0 之间那场最具体的分歧上。

RT-1（Brohan 等，Google，2022 年底）选了离散 token 这条路：把每一维动作切成 256 个 bin，整条 action 凑成 11 个 token（手臂 7 维、底盘 3 维、模式切换 1 维），交给 transformer 去预测。这套设计的吸引力在于，动作和语言可以共用同一种表示。RT-1 还没有让预训练语言模型来生成动作，到了 RT-2 才直接拿 PaLI-X 与 PaLM-E 做 fine-tune，借用或覆写词表里已有的 token 来表示动作，由此吃上了预训练的红利。

这么做的代价，是原本平滑的连续控制被切成了碎片。256 个 bin 放在低频的粗放移动里尚能应付，一碰上高频的精细活计就捉襟见肘。主要的原因不是格子太粗，而是高频数据里相邻时间步的动作高度相关，模型只要照抄上一个 token 就能把 loss 压得很低，学不到多少东西。工程上往往要在下游靠 chunk（一次推理出一段连续动作）配合 interpolation 兜底。

π0（Physical Intelligence，2024 年 10 月）挑了一条相反的路：守住连续动作，靠 flow matching（学一条把噪声“流”成动作的连续路径）来输出。模型每走一步推理，吐出来的不再是零散 token，而是一整段连续的 action chunk（50 步动作，在 50Hz 的机器上对应 1 秒），直接在连续空间里完成采样。比起 diffusion（这里指用扩散模型生成动作轨迹），flow matching 的训练和采样都可以更快；比起直接回归，它又能表示多模态分布。那篇 paper 里，移动双臂机器人从烘干机里取出衣物，送到桌边再一件件折好。

到了 2025 年初，π0-FAST（PI）又转过头来给离散 token 打补丁：借助频域离散化（离散余弦变换 DCT 之后再做 BPE 压缩，即类似语言里子词合并的方式），把同样长度的动作 chunk 压缩进更少的 token 里，成绩与 π0 相当，训练所需的 GPU 时间却只要五分之一左右。代价落在推理这一头：它要逐个 token 自回归解码，在 RTX 4090 上预测 1 秒的动作约需 750 毫秒，π0 只要 100 毫秒以内。

站在 2026 年初打量这场争论，局面已经不是二选一：连续一侧有 flow / diffusion（π0、Diffusion Policy 系），离散一侧有频域压缩（π0-FAST 系），两边还在合流，π0.5 就先用 FAST token 做预训练，再由 flow matching 输出连续动作。至于 RT-2 当年那种最原始的 256-bin token 路线，在高频的精细操作上已经不占优势。

---

控制频率这一栏，得单独拎出来谈谈。先要分清模型多久重算一次、动作指令每秒发几步、底层伺服跑多快，下面按动作指令的频率分档。

**1 到 5Hz**。RT-1 是 3Hz，RT-2 的 55B 版是 1 到 3Hz，5B 版约 5Hz。能做的事：抓取刚性物体、按按钮、拉开抽屉、打开微波炉门。这些动作与物体的接触发生在一瞬间，大半时间都在跑大幅度的空载位移，这样的指令配上下游平滑滤波尽够应付。难做的事：带有持续接触、物体形变或对力反馈敏感的操作。

**10 到 30Hz**。Diffusion Policy 在真机上以 10Hz 出指令，再插值到更高频率执行；OpenVLA 与 Octo 的实验在 5 到 15Hz 之间，π0 在 UR5e 单臂上是 20Hz。能做的事：叠衣服、收拾餐桌、双臂协同作业。模型自身的推理速度要另算：7B 的 OpenVLA 在 RTX 4090 上约 6Hz，放到机载的 Jetson AGX Orin 上只剩约 1.2Hz。

**50-100Hz**。ALOHA 与 π0 的双臂平台都以 50Hz 执行动作，其中 π0 每 0.5 秒才重算一次。到了这个频率，机械臂开始能够应付轻度接触的装配作业。ALOHA 那篇 paper 里，人遥操作机器人穿一根扎带，5Hz 下平均要 33 秒，50Hz 下只要 20 秒。

**200Hz**。磕破生鸡蛋、剥开香蕉皮、撕下一截胶带，手指与物体之间的受力变化很快，5Hz 甚至 30Hz 都抓不住这样细碎的时间尺度。能到这一档的 VLA 还不多，Helix 的 system 1 以 200Hz 输出动作，GR00T N1 的 system 1 是 120Hz。更通常的解法，是由上层的 VLA 以几十赫兹输出 setpoint，下层再套上一层 200Hz 以上的 impedance / admittance 控制器（让机械臂像弹簧一样按力顺应环境）。

**1kHz**。传统力控、阻抗控制与抑振的领地。数十亿参数的 VLA 现阶段不直接输出这一层，只能在上层借由 setpoint 施加间接影响。小网络则是另一回事：Figure 在 2026 年 1 月公布的 Helix 02 里，system 0 就是一个 10M 参数、以 1kHz 运行的神经网络，负责平衡与接触。

在这些档位之间做取舍，主要看一条：你的任务里“从接触发生到做出反应”究竟需要多快的时间尺度。拉开抽屉是秒级，叠整毛巾是百毫秒级，磕破鸡蛋则是十毫秒级。任务本身的接触特征划定了控制频率的下限，控制频率又反过来限定了动作输出层的设计。这条推理链在 demo video 里看不出来，选型时却应当先走一遍。

---

把 VLA 这条线从 2022 到 2026 年的发展谱系，按着时间与技术分支顺下来排一排。

**RT-1（Google，Brohan 等，2022 年底）**：130k 条 teleop 演示，离散 token，3Hz。为后来的 VLA 立起了基本范式。

**RT-2（Google，2023 年中）**：分 PaLI-X（5B、55B）与 PaLM-E（12B）两支做 fine-tune，把互联网海量图文沉淀下来的常识引进了 action prediction。面对演示里没出现过的物体，它也能借着这些常识做出合理的动作。

**Octo（Berkeley、Stanford、CMU 与 Google DeepMind，2024 年 5 月）**：transformer 主干加上 diffusion action head，分 93M 与 27M 两版。代码开源且易于 fine-tune，后来常被拿来做对照。

**OpenVLA（Stanford、Berkeley 等，2024 年中）**：7B 参数，基于 Llama-2 + DINOv2 + SigLIP，在 Open X-Embodiment 数据集上完成训练。权重、代码与数据一并开放，后来不少工作拿它做 fine-tune 的起步底座。

**π0（Physical Intelligence，2024 年 10 月）**：主打连续动作与 flow matching，参数量 3.3B，其中约 300M 是动作专家。叠衣服、收拾餐桌是它的代表任务。

**π0-FAST（PI，2025 年初）**：采用频域离散，训练快了，推理慢了。

**RDT-1B（清华，2024 年 10 月）**：1.2B 参数的双臂 diffusion 策略，先用多种机器人的数据预训练，再用自采的 6000 多条双臂轨迹做 fine-tune。在双手协同任务上表现可圈可点。

**GR00T N1（NVIDIA，2025 年）**：走 humanoid 通用基础模型路线，提供一份开放的预训练权重，换到具体的机器人上再做 fine-tune。系统设计上是 system 1 + system 2 双层结构。

**Helix（Figure，2025 年 2 月）**：宣称是第一个能以高频连续控制整个人形上半身的 VLA。这篇技术博客的行文带着宣传色彩，但结构讲得清楚：system 1 与 system 2 各按各的频率运行，却是端到端联合训练，梯度从 system 1 一路传回 system 2。

**Diffusion Policy（Cheng Chi 等，哥伦比亚大学、Toyota Research Institute 与 MIT 等，2023）**：严格说来，它其实算不上 VLA，里头没有 language。但它立在动作输出层最要紧的位置上：用扩散模型生成 action chunk。动作分布多模态、回归均值容易出错，本是模仿学习的老问题，此前的 IBC 与 BeT 都处理过，它把这件事做得更稳。这条思路后来在 π0 那里延续成了 flow matching 的动作头。

```mermaid
flowchart LR
  RT1["2022 末<br/>RT-1<br/>Google<br/>130k 演示<br/>3Hz 离散 token"] --> RT2["2023 中<br/>RT-2<br/>PaLI-X / PaLM-E<br/>互联网常识迁移"]
  RT2 --> OCT["2024 上<br/>Octo (Berkeley)<br/>OpenVLA 7B (Stanford)"]
  OCT --> P0["2024 末<br/>π0 (PI)<br/>flow matching<br/>RDT-1B (清华)"]
  P0 --> NEW["2025+<br/>π0-FAST (PI)<br/>GR00T N1 (NVIDIA)<br/>Helix (Figure)"]
  DP["Diffusion Policy<br/>(Cheng Chi 等, 哥大 / TRI 2023)"] -.->|多模态动作分布| P0
```

---

扩散和 flow matching 为什么在动作上走得通，又为什么同语言模型分了岔，道理全在数据本身的性质上。

语言模型用 cross-entropy loss 预测下一个 token，底子里是在离散分布上做 MLE。这套做法在语言上行得通，因为语言 token 天生就是离散的，词表也是有限的。

动作就完全是另一回事。同一个状态摆在眼前，对的动作通常不止一个。要绕过桌上的水瓶去拿后面的杯子，你可以从左边绕，也可以从右边绕，两条轨迹全是对的。要是用 MSE 去回归一个动作均值，模型输出的就会是两条轨迹的平均值，正好朝着水瓶撞过去。这是 behavior cloning 里的老毛病，不是 VLA 冒出来之后才有的。

扩散和 flow matching 天生就能建模多模态分布。给它一个状态，它输出的是一整个分布，由着你从里头采样一条具体的轨迹。究竟抽中哪一条并不要紧，要紧的是采出来的每一条自身都是合理的动作，而不是几条合理动作混在一起算出来的平均值。

这就是 Diffusion Policy 那篇 paper 的贡献所在：它证明了扩散模型能把这个老问题处理好，15 个任务平均比此前的方法提升 46.9%。不过回归也没有就此出局，OpenVLA-OFT 用简单的 L1 回归配合动作分块，成绩与扩散版相当。

---

这里顺手提两个工程上的把戏，后面几章还会反复同它们打交道。

**动作 chunking**。一次推理直接输出多步动作，不再只给单步。RT-1 一次走 1 步，π0 一次给 50 步。这个做法经由 ALOHA / ACT 那篇 paper（Stanford / Tony Zhao，2023）推广开来。chunking 的主要价值不在于省推理算力，而是减轻 behavior cloning 的复合误差。一次规划 50 步，模型只需要在 chunk 起点做一次“我要往哪走”的决断，后面的步子沿着 chunk 走下去，不至于因为每一步都要重新做决策而一路漂走。

**Receding horizon control（滚动时域控制，预测一段、只走一段、再重预测）**。这是给 chunking 配套的执行策略：每次预测一整段，但真正执行时只走前面的 K 步，随后重新预测。Diffusion Policy 多数任务执行 8 步最合适，π0 在 50Hz 的平台上执行 25 步。这样一来，chunk 带来的稳定性保住了，模型也能根据新拿到的观测修正后续动作。这个名字是从 MPC 借来的，思路也是 MPC 那一脉。

这两个把戏现在已是许多 VLA 的标配。也有例外，OpenVLA 的原版就是单步输出。

---

“动作之上加层”是 2023 年底到 2024 年另一条值得拿出来说的小分支。

**RT-Trajectory（Google，2023 年 11 月）**：这项工作想让策略做出训练任务之外的新动作。办法是拿一张粗略的 2D 轨迹草图当条件，让策略沿着草图去执行。草图可以手画，也可以取自人的视频或由模型生成。这在底子上是把“动作生成”拆成了“轨迹草图 + 沿草图执行”两层，与经典控制栈里的轨迹规划加轨迹跟踪相通。

**RT-H（Google，2024）**：在动作之上加了一层“语言 hierarchy”。具体动作之上多出了一个用语言描述的“运动概要”层（move arm forward, close gripper）。多了这一层，人能看明白模型究竟在干什么，也能在执行途中用一句话纠正它，这些纠正还能拿来做 fine-tune。

把这两个工作放在一起看，能看出一种倾向：端到端模型要应付更复杂的任务，往往会重新引入中间表示，只是它长成什么模样还没形成定论。RT-Trajectory 走的是几何中间层，RT-H 走的是语言中间层，π0 那一线用的则是隐式的 chunk 中间层。三条路眼下都还在往前跑。

---

把这一章同第 1 章接上。

第 1 章那张端到端 vs 分层判断表里，最要紧的两行是持续时间和失败代价。到了这一章，我们其实是在更细的尺度上重复同一个判断：动作输出层选什么方案，本质上也是分层粒度的选择。

纯离散 token + 5Hz 以下：相当于在动作输出层完全不分层，把所有控制责任全压给一个网络。这种选择更适合大幅度、低接触、容错高的任务。

flow matching + chunking + 几十赫兹的动作指令：动作内部已经有了隐式分层，chunk 起点负责高层决策，chunk 内 50 步负责底层展开。π0 走的就是这条路。

VLA 出几十赫兹的 setpoint + 底层 200Hz/1kHz 经典控制器：这是显式分层，VLA 完全不碰力控。这是真机系统里常见的做法。

VLA 出语言级动作描述 + 下层小策略执行（RT-H 路数）：在动作语义上做分层。目前还在实验阶段。

没有一种动作输出方案是能够包打一切的。大幅度的粗放搬运，第一种也许就够；柔性物体与双臂协同，第二种更合适；要控制接触力的装配，就得靠第三种。这件事跟“端到端 vs 分层”的判断一样：先看任务，再选层数，再定每一层具体的做法。

回过头看本章开头设想的那个折 T 恤场景，改法也就清楚了：把动作头从 RT-1 风格的离散 token 换成 Diffusion Policy 那样的 chunk 输出，动作指令从 5Hz 提到 30Hz 以上，演示数据也按同样的频率采集，下游再接上 200Hz 以上的 admittance 控制器去吃掉接触力。机器人还是同一台，那种一顿一停的抖动，主要的来源已经去掉了。

这不是网络聪不聪明的问题，而是动作输出层上一道工程问题。

---

## 练习

找一段你看过的 VLA demo 视频，盯着机械臂运动的速度曲线看 30 秒。留意哪一段动作出现了明显的不连续：究竟是在夹爪闭合的瞬间，还是在运动轨迹的某个中间点？再去对照这个不连续点究竟对应着动作头的 chunk 边界，还是某个具体的 token 跳变。

找 RT-1 和 π0 各一篇 paper，单读 action representation 这一节。RT-1 用的是 256-bin tokenization，π0 用的是 flow matching。把两者在折毛巾这类任务上的优劣写下来，列出三条以内。要是写不出三条，说明你对这类任务里的接触特征理解得还不够深。

把 Diffusion Policy 那篇 paper 翻出来，只看 figure 3 那张 multimodal behavior 的图。接着找一篇 2018 年之前的 behavior cloning 老 paper，看它当年怎么处理多模态。最后用一句话总结两种处理方式最核心的差距。

**在你自己的项目里**（如果你正在做 VLA 或者打算做），列出你的动作空间、频率、chunk 长度、下游控制器频率这四个数字，看看彼此能不能对得上。一种典型的失配，是让 VLA 以 30Hz 输出长度 1 秒的 chunk，下游却只接了一个 5Hz 的 IK 求解器。在这样的组合下，chunk 里约 83% 的动作步都会被白白丢掉。

## 参考文献

1. Anthony Brohan, Noah Brown, Justice Carbajal 等. RT-1: Robotics Transformer for Real-World Control at Scale. arXiv:2212.06817, 2022. https://arxiv.org/abs/2212.06817
2. Anthony Brohan, Noah Brown, Justice Carbajal 等. RT-2: Vision-Language-Action Models Transfer Web Knowledge to Robotic Control. arXiv:2307.15818, 2023. https://arxiv.org/abs/2307.15818
3. Cheng Chi, Zhenjia Xu, Siyuan Feng 等. Diffusion Policy: Visuomotor Policy Learning via Action Diffusion. arXiv:2303.04137, 2023. https://arxiv.org/abs/2303.04137
4. Tony Z. Zhao, Vikash Kumar, Sergey Levine 等. Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware. arXiv:2304.13705, 2023. https://arxiv.org/abs/2304.13705
5. Moo Jin Kim, Karl Pertsch, Siddharth Karamcheti 等. OpenVLA: An Open-Source Vision-Language-Action Model. arXiv:2406.09246, 2024. https://arxiv.org/abs/2406.09246
6. Kevin Black, Noah Brown, Danny Driess 等. π0: A Vision-Language-Action Flow Model for General Robot Control. arXiv:2410.24164, 2024. https://arxiv.org/abs/2410.24164
7. Karl Pertsch, Kyle Stachowicz, Brian Ichter 等. FAST: Efficient Action Tokenization for Vision-Language-Action Models. arXiv:2501.09747, 2025. https://arxiv.org/abs/2501.09747
8. Moo Jin Kim, Chelsea Finn, Percy Liang. Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success. arXiv:2502.19645, 2025. https://arxiv.org/abs/2502.19645
9. Jiayuan Gu, Sean Kirmani, Paul Wohlhart 等. RT-Trajectory: Robotic Task Generalization via Hindsight Trajectory Sketches. arXiv:2311.01977, 2023. https://arxiv.org/abs/2311.01977
10. Suneel Belkhale, Tianli Ding, Ted Xiao 等. RT-H: Action Hierarchies Using Language. arXiv:2403.01823, 2024. https://arxiv.org/abs/2403.01823

下一章：[第 4 章 抓取](04-manipulation.md)
