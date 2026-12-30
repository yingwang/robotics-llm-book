# 第 4 章 抓取

> 在 manipulation 的各条路线里，抓取大概是最被低估的难题。看一段 demo 你会以为它解了，真在工厂里数上一周良率，才发现差得还很远。bin picking（从一堆零件里抓单个）只是抓取里较窄的一类，这一章关心的是把它推到分布外之后，还能不能稳定地接触和拿起物体。

---

设想一家具身公司放出这样一段 demo：单镜头一分钟，机械臂从乱堆的工具箱里抓螺丝刀、抓六角扳手、抓一卷电工胶带，每一次都干净利落。

由旁人来测一个公开的模型，数字是另一副样子。宾夕法尼亚大学的一个实验室评测过 Physical Intelligence 开源的 π0-FAST-DROID，三百多次试验，平均进度（任务完成了几成）是 42.3%，抓放类任务的成功率是 24%。倒东西的任务里，对付玩具一类的物件，平均进度有 73.3%；换成真实的容器和液体，只剩 **20%**。

demo 不必作假，也能给人错觉。镜头里的物体可以挑，光照可以挑，工具箱摆放的姿态也可以挑。只要把其中任何一条变量松开，成功率就可能明显下滑。

这一章想说清一件事：bin picking 到 2025 年已经大体可用，"抓取"还没有解决。把这两件事混为一谈，很容易高估一家具身公司离产品有多近。

---

得先把经典 grasp planning 这条线看清楚。

2010 年代末，把抓取这件事推得最远的，是 Berkeley Ken Goldberg 组的 Dex-Net 系列。Mahler 等人在 2017 到 2019 年陆续放出 Dex-Net 2.0/3.0/4.0，做的始终是同一件事：给定一个深度图，输出一个最稳的抓取。2.0 针对两指夹爪，找的是 antipodal grasp（从对侧夹住物体），3.0 换成真空吸盘，4.0 让两者配合。所谓 antipodal，是指两个接触点的连线落在两边的摩擦锥（接触点不打滑的力方向集合）之内，夹紧时不会滑开。Dex-Net 2.0 用 670 万个 sim 渲染的点云加解析力学算出的 grasp quality 训练了一个 CNN，部署在真机上去抓没见过的物体，成功率是 80%。

同一时期的 GG-CNN（Morrison 等，QUT，2018）身段更轻。它把抓取直接参数化到一张 pixel-wise 的 grasp map 上，50ms 之内就能出结果，挂在 ROS 上做闭环抓取（边看边调，区别于一次算好执行到底的开环），直到现在都还有人在用。

到了 2020 年前后，这条路线又往前走了一步。6-DoF GraspNet（NVIDIA Mousavian 等，2019；输出位置加朝向共六维的抓取参数）放弃了“必须从上往下抓”的假设，输出完整的六自由度抓取位姿（物体或夹爪在空间中的位置加朝向）；Contact-GraspNet（Sundermeyer 等，2021）在杂乱场景里直接从点云吐 grasp。整条路线最大的工程价值，在于推动了 **bin picking** 这类任务的飞跃。如今的工业现场里，CAD 模型与点云匹配、学习式抓取和吸盘几种方案并存，通常再加一层经典 motion planner。

**为什么 bin picking 这条路接近"够用"**：任务空间窄（一个 bin 之内），视角固定（顶部一颗 RGBD），姿态自由（你可以从任意角度抓，反正下一步是把它丢进盒子），失败可重试（抓不起来再来），物体已知或半已知（仓库 SKU 数量有限）。把这五条拼在一起，它其实是一个比“通用抓取”窄得多的子问题。

机器人厂商陆续把这类能力做成了现成可买的产品：Fanuc 2015 年在展会上演示 3D 料箱分拣，KUKA 2022 年推出 SmartBinPicking，ABB 2023 年推出 Robotic Item Picker。Covariant（Pieter Abbeel 等创立，2024 年 8 月 Amazon 雇走三位创始人，并拿到其模型的非独家许可）走的是另一条路：用一个很大的神经网络处理各种商品和工位。Abbeel 在 2020 年算过一笔账：按每小时拣三百次算，成功率到 99%，一个人才照看得过来十个工位。

---

把 bin picking 视作“抓取已解”，是一个相当昂贵的误读。

bin picking 跟家庭/厨房抓取的差距，至少隔着四层。

**第一层是物体的开放性**。仓库里的 SKU（库存里每种独立商品）是有限的，哪怕“前所未见”也是同分布的工业品。家里的物体才是真正开放的：一个外卖打包盒、一个用过的口罩、一只装了两口酒的红酒杯、一袋拆开一半的薯片。这些东西每一件的几何、表面摩擦、变形性、内部状态，都跟训练集里的东西相差很远。

**第二层是接触动力学**。bin picking 的物体大多是刚体，抓起来的力学行为可以用刚体接触建模。家里很多物体不是刚体。一个装水的杯子你抓的位置不对，水会晃出来；一袋薯片你抓在中间，包装会被捏破、里面的气体猛冲出来；一颗草莓你抓得太用力，它会烂在你手里。

**第三层是姿态约束**。bin picking 你想怎么抓都行。家里很多物体有“必须这样抓”的方向限制：刀必须握刀柄、马克杯如果有热咖啡必须握把手、一块刚出锅的鸡腿绝不能抓断骨那一头。这些约束根本写不进 grasp quality function。

**第四层是任务后续**。bin picking 抓起来的下一步永远是丢进盒子。家里抓起来下一步千差万别：抓杯子是为了喝、是为了倒、是为了刷、是为了递给人。抓的 grasp 必须配合下一步的 task。这件事在经典 grasp planner 里没有任何接口去考虑。

把这四层叠在一起，就能理解为什么家庭抓取的论文成绩相差很大：TidyBot 的真机成功率是 85%，OK-Robot 在陌生家庭里的取放成功率是 58.5%，任务和条件一变，数字就跟着变。难处不在 grasp planner 不够好，而在问题的形状跟 bin picking 完全两样。

---

软物体、薄物体、形变物体，是经典 grasp planning 的短处。

**毛巾**。毛巾是布，没有固定 6-DoF 位姿。你拿起一条毛巾的位置不同，它垂下来的形状就不同，下一步要做的折叠动作完全不同。Berkeley 在 2010 年就让一台 PR2 可靠地叠好没见过的毛巾，靠的是先找出布上的 keypoint 再去抓；同校的 SpeedFolding（Avigal 等，2022）用网络直接预测双臂的一对抓取位姿，先甩开、抹平，再折叠衣物。它们走的都不是 grasp planner（解析式抓取规划器），问的是抓哪里才能把布展开。

**塑料袋**。一个外卖塑料袋你从哪里下手抓，决定了它会不会塌。袋口、袋底、袋身的力学行为完全不同。grasp quality function 不知道这是个“袋子”，更不知道里面有汤会洒。

**纸盒**。空纸盒和装了书的纸盒外观一样，重量差十倍。抓空纸盒可以一只手，抓装满书的得双手抱。这件事单看视觉解不了，必须有一次试探性的提起加力反馈（夹爪上 F/T sensor 即力矩传感器读出的力）。

**装水的杯子**。这是 manipulation 论文里近乎刻板印象的失败案例。从上往下抓杯口，水溢出来；侧抓握住杯身，碰到把手就被绊；从下往上托，绝大多数夹爪做不到。人抓这种杯子是握把手加调姿态（位置加朝向）保持杯口水平的两阶段动作，这件事经典 grasp planner 完全没有这种概念。

**食物**。一块豆腐、一坨米饭、一片烤鸡。豆腐你稍微用力它就碎，你不用力它就滑下来；米饭你抓不起一坨米饭，你只能用勺子；烤鸡你得抓肉不抓骨头。这些都不是 grasp planning 的子问题，这是接触工程加上常识推理。

经典 grasp planner 在所有这些场景下不是“准确率低”，而是要找的解不在它的搜索空间里。它的问题表述（找到两个 antipodal contact point 让摩擦锥闭合）没有覆盖软物体所需的整个建模。在这类物体上，单靠这一线很难再有大的进展。

---

补这个缺口最有希望的两条路，一是触觉，二是端到端学接触。这两条在这两年都在动。

**触觉这一波**主要是 MIT 的 Edward Adelson 团队推动的。GelSight（2009 年起持续迭代）把一块表面覆着反光膜的透明弹性体贴在手指上，里面从多个角度打光，用摄像头从背面拍反光膜的形变，由明暗反推形状，手指大小的型号能分辨 0.03 到 0.1mm 的细节。Facebook 在 2020 年开源了 DIGIT（Lambeta 等），把这条路线做得小而便宜，论文估算批量做一千只时每只成本约 15 美元。随后的 ReSkin（Bhirangi 等，2021）改用磁性微粒加磁感应，可以做成多种形状和厚度的弹性皮肤。

触觉真正的价值不在抓之前，在**抓之中和之后**。一旦闭合了夹爪你要回答三个问题：物体在不在我手里、它有没有在滑、我有没有捏太紧捏变形了。这三个问题视觉答不了，本体感觉答不全，触觉给的信号最直接。

NYU 的 Lerrel Pinto 和 TU Dresden / Meta 的 Roberto Calandra 这几年是 tactile-augmented manipulation 的两大推力。Pinto 组把触觉用到 contact-rich 任务里：T-Dex 先用两个半小时随意摆弄的数据预训练触觉表征，再去学拧瓶盖；ViSk 把触觉读数当作额外的 token 接进 transformer 策略，去插 USB。Calandra 早年的工作更基础，让网络从视觉和触觉预测一次抓取能不能成功。

握力调节和滑动检测是触觉最直接的两个用处。抓鸡蛋这类易碎物时，能感知滑动，就不必靠多用力来保险。

下图是一次抓取从看到图像到夹爪合拢、提起的过程，虚线标出容易失手的地方和重试的去路。

![一次抓取的流程与失手的地方](figures/04-manipulation-1.svg)

图 4-1　一次抓取的流程与失手的地方

**触觉的代价**也得说明白。GelSight 这类传感器的反光膜不耐磨，DIGIT 论文里做过对比，早先的两种胶面磨过几轮就撕裂报废，DIGIT 自己的胶面则几乎没变。ReSkin 走磁感应路线，外部磁场和金属物体会带来多大影响，论文留给了后续研究。带宽同样是个坎：靠摄像头采触觉信号，帧率多在 30-60Hz，遇上高频滑动，反应会慢半拍。

还有一件事容易忽略：**触觉数据的标注代价**。视觉数据可以雇人画框，触觉却行不通。机械臂每碰一下物体，系统就得同步记下画面、受力与关节状态，怎么标注本身就是个没解决的研究课题。Calandra 等人 2017 年公开的触觉抓取数据集有 9269 次抓取，而 OXE 这样的视觉-动作数据集有一百多万条真机轨迹，差了两个数量级。

---

多指手则是另一个常被提起的“未来”。

市面上的四指与五指灵巧手，研究里常见的有这么几款：Allegro Hand（Wonik Robotics，4 指 16-DoF，约 1.6 万美元）、Inspire Hand（北京因时机器人，5 指，6 个主动自由度、12 个关节，RH56DFX 型 2026 年底海外标价约 6500 到 10500 美元）、PSYONIC Ability Hand（原本是义肢方向，5 指 6-DoF），还有 Shadow Dexterous Hand（伦敦 Shadow Robot，5 指 24-DoF，10 万美元以上）。

灵巧手的卖点全在“接近人手”这四个字上。背后的代价也很重。

**贵**。搭一台双臂研究平台，光是配两只 Shadow，开销就已经压过了整套 ALOHA 的造价。

**易坏**。手指上的精细小关节要长期承受接触负载，损耗很快。Shadow Hand 靠腱驱动，腱会断：OpenAI 在解魔方的论文里专门讲过怎样改滑轮和张紧器，好让腱的寿命延长几倍。Allegro Hand 没有腱，电机直接装在指关节里，毛病换了一种：LEAP Hand 的论文提到它用久了要停下来散热，零件不开源，坏了难修难换。

**控制难**。面对 16-24 个自由度的手，full-state policy 要探索的搜索空间非常大。OpenAI 在 2019 年用 Shadow Hand 解 Rubik's cube，动用 64 张 V100 和 920 台 32 核的机器，在 sim 里持续训练了几个月，外加 domain randomization，搬到真机上，需要转 15 次的打乱有 60% 的成功率，最难的 26 次只有 20%。那是资源充足的实验室在一项很窄的任务上做出来的特例，工业界很难照搬。

工业现场之所以还守着两指或三指，原因很实在：许多工件用两指或三指就能抓起来，结构简单，价格便宜，坏了也好修。人形机器人则大多直接上五指：Tesla Optimus 2022 年亮相时每只手有 11 个自由度，2024 年底展示的新手加到 22 个；Figure 02 是 16 个；1X 的 NEO 也有 22 个。Boston Dynamics 的电动版 Atlas 更谨慎，2025 年用三指夹爪，2026 年 10 月换成四指十三自由度的手，仍省掉小指，以减少成本和故障点。

灵巧手终究会是最终形态吗？长远看大概逃不掉。可退回到真实世界里，至少未来五年它在工业部署里都还是少数派；工业部署里的两指夹爪配上触觉，偶尔按需换上三指，依然会持续是主流。

---

软夹爪这条技术线，得单独拿出来讲。

波士顿的初创公司 Soft Robotics Inc. 专攻硅胶气动夹爪，能稳稳捏起鸡蛋、草莓、水果蛋糕这类刚体夹爪一碰就碎的东西。它的核心卖点在于靠材料本身的柔顺度化解接触不确定性，省去了算 grasp pose 的麻烦。2024 年 8 月，它的软夹爪业务卖给了德国的施迈茨（Schmalz），余下的 AI 业务改以 Oxipital AI 为名，转做视觉。

这是经典夹爪处理软物体抓取的另一条分流：不让“夹爪本身”充当刚体，转而依靠自适应的接触表面。它在食品加工这类场景里，产品化做得相当扎实。换来的代价同样分明：输出力度不易精确控制（你很难知道自己施了多少牛的力），位置控制也不够准（硅胶一捏就会形变）。

Sanctuary AI 的液压多指手算不上软夹爪，但它也加了触觉传感器，想让刚性的手更会应付接触。在我看来，灵巧操作的关键不只在自由度的多少，更在于怎样处理接触。

---

那么，眼下这批 manipulation foundation models 在抓取这一段做得怎么样？

**RVT / RVT-2**（NVIDIA Goyal 等，2023-2024）挑了一条取巧的路径：把 3D 场景重新渲染成若干虚拟视角的 2D 图像，交由 transformer 在每个视角上输出热力图，进而算出夹爪的位姿。这种做法在 RLBench 这类 sim benchmark 上分数亮眼。RVT 也上过真机，5 类任务、51 条示范，总成功率 56%，去掉全部失败的放笔任务是 82.5%。

**SuSIE**（Berkeley Black 等，2023）则用 image editing 来生成 subgoal：先让 diffusion model 画出一张“接下来应该是什么样”的目标图，再由低层 policy 设法贴合。目标图确实提高了动作的精度，实验里有一个又轻又滑的塑料甜椒，只有它能稳定抓起来。作者承认的瓶颈在下一层：低层 policy 自己能力有限，画图的模型又不知道它做得到什么。

**ManiFoundation**（新加坡国立大学邵林组等，2024）把各种操作统一成 contact synthesis：给定物体、目标运动和机械手，由网络预测接触点和该施加的力。在 sim 里，没见过的刚体、软体和布料，成功率都在八成以上。只是论文的定量结果基本来自仿真，真机部分限于少数演示任务。

**Octo**（Berkeley，2024）与 **OpenVLA**（Stanford，2024）代表了通才型的 generalist 模型路线。抓取本就是它们擅长的强项之一，毕竟 OXE 数据集里大半篇幅都是 pick-and-place 任务。翻看 paper 里给出的 success rate 会发现，成绩要看是哪一种泛化。Octo 在熟悉的任务上有 85%，换新物体还有 80%，换新环境降到 40%，换新技能只剩 5%。OpenVLA 在 Bridge 平台上总平均 70.6%，落到要应付陌生物体或陌生指令的语义泛化任务，只有 36% 左右。

**π0**（Physical Intelligence，2024.10）与 π0-FAST（2025.01）是操作方向的代表工作。π0 在折衣服这类 contact-rich 任务里展现了实在的能力，它的动作由 flow matching 生成，输出的是一段连续的关节动作。然而 π0 依然没能绕开分布外这个核心难题。本章开头那组宾夕法尼亚大学的评测，就记录过 π0-FAST-DROID 判断高度不准、撞上容器之类的失败。

**Helix**（Figure，2025）没有单独的 grasp 模块，抓取和其他动作一样由 system 1 输出。Figure 2025 年 6 月的博客说，它在物流线上翻转包裹、让条码朝向扫描器，正确率从约 70% 提到约 95%。这是传送带旁的一道工序，数的也是条码朝向，不是抓取成功率。它属于工程打磨，不是抓取本身的底层突破。

**GR00T N1**（NVIDIA，2025.03）是另一条值得挑明讲的路线。它主打 humanoid-first 的 generalist policy，用真机轨迹、人类视频和合成数据混合训练。论文在三套仿真评测上，每项任务给 100 条示范，平均成功率是 45%，比对照方法好，离家庭部署还很远。

把眼前这波热潮合在一起看：foundation models 确实把抓取的“风格”与“语义匹配”做得比经典控制栈更出彩，但“在分布外物体上稳定形成可靠接触”，还缺少令人信服的公开结果。在我看来，这更多是物理问题，不是表征问题。模型再大，互联网视频里也很难找到“装了一半水的玻璃杯被这只手以这个力度握住”时的力和触觉。这类数据要么在真机上花时间收，要么等仿真的接触建模再往前走一大步。

---

我的立场。

“抓取在 2025 年解决了”更像营销话术。它只有在以下很窄的条件下才站得住脚：单一 bin、已知 SKU、刚体、夹爪从上方接近、姿态自由、失败可重试。在这条边界之外，它还没有解。

工业场景里的 bin picking，你可以认为接近完成了，剩下的是 long tail。

家庭环境下的抓取还没有一个公认的数字，各家公司也很少公开真实的部署数据。公开论文里，Dobb-E 在纽约一带的十个家庭里做了 109 项任务，成功率 81%，但每项任务都要先在现场录几分钟示范；OK-Robot 不需要示范，成功率是前面说过的 58.5%。装水的杯子、毛巾、塑料袋、装满食物的盘子，仍是其中最难的几类。

当中的差距来自两件事。

**一是分布外物体**。大千世界里的物体形态，远多于任何 teleop 数据集能覆盖的范围。这件事大概只能靠数据规模和互联网视频来缓解，但缓解不是解决。

**二是接触动力学的 sim2real**。变形物体、流体、粒状物（米饭、沙、面粉）的仿真到现在仍是难点。NVIDIA 的 Isaac Sim、Google DeepMind 的 MuJoCo、起于 MIT 而由 Toyota Research Institute 主导开发的 Drake，这几款主流平台在刚体接触上已经相当成熟，软体和流体还落在后面。这件事不靠物理引擎本身的进展，单靠 VLA 端到端是不够的。Drake 里的 hydroelastic contact 是一次认真的尝试，但它用压力场改善的是近似刚体之间的接触，毛巾这类布料要另用可变形体模型。

第三点常被大家随手忽略，但同样重要：**评估**。一段 demo 录像里抓 10 次成功 8 次叫 80% 成功率，但每一次的物体姿态、光照、接近角度如果都被人精挑过，这个数字毫无外推价值。第 9 章会专门讲怎么读 demo，这里只点一句：抓取这件事的成功率，必须是用同一份测试 protocol 在三家以上独立实验室里复现出来的数字才算作数。在那之前，它只能算演示。

---

这件事怎么跟第 1 章那个判断尺接？

第 1 章给出的判断尺上，标着持续时间、接触敏感度、形变、子任务顺序和失败代价。真要把抓取放上去量，它本身是个**矛盾的混合体**。

抓取动作本身通常只有 1-3 秒，对接触极为敏感，碰上会形变的物体，接触模式更是高度连续。单看这两条，天平明显倾向**端到端**。

可抓取很少孤立存在，它总要嵌在更大的任务里：抓 → 移动 → 放，或者抓 → 倒 → 放回。外层包裹着的是一套**有顺序的子任务序列**。到了这个尺度，架构又强烈倾向分层。

所以合理的架构清楚明了：抓取本身交给 VLA 或专用的 grasp policy 端到端解决，而底层的 grasping primitive 则由上层 LLM planner 统一调度。LLM 负责想明白“现在要抓什么、为了什么目的、抓完之后下一步”，VLA 只在那几秒的窗口里执行抓取段。

Physical Intelligence 的 Hi Robot 就是这个路数：上层的视觉语言模型推想下一步该做什么，下层的策略去执行。但分了层不等于分解了任务。Figure 的 Helix 也有快慢两层，system 2 传给 system 1 的只是一个隐向量，不是拆好的步骤。1X 给 NEO 做的 Redwood 则由一个模型同时预测手臂、手和行走，语言模型只负责听懂人的指令。

别指望让 VLA 独自想明白“为什么要抓这个杯子”，也别拿经典 grasp planner 去处理装水的杯子。前者是越权，后者是越能力。

再补一条工程信号，对正在做家庭或服务机器人的团队尤其管用：如果你的抓取成功率长期卡在一半上下，继续补同一类 teleop 数据，往往收效有限。真正能让你跨过去的，更可能是三件事里的一件：上触觉、把任务拆出 LLM-planner 这一层，或者干脆收窄目标物体清单，接受这就是这一代产品的边界。这三条听着都像退让，但在 2026 年，退一步离上线更近。

---

## 案例：柏林近郊的电工材料仓库

Obeta 是德国的电工材料批发商，仓库在柏林近郊的 Ludwigsfelde，自动化系统由奥地利的 KNAPP 提供。仓库每周要进几百种新货，有灯泡、插座、烟雾报警器。装着 Covariant 软件的拣货机器人 2019 年 9 月在这里投入生产，任务是从周转箱里取出商品，放进订单箱，旁边仍保留人工工位。

系统的硬件很普通：一支现成的工业机械臂，一只吸盘，一套 2D 相机，从图像到吸盘之间由一个很大的神经网络连接。一次没抓起来就再试，反复几次仍抓不起来，系统才发出通知，这件商品随后拿去训练。Abbeel 对 IEEE Spectrum 说，多试一次只影响速度，要人来插手才算真正的失败。本章前面那笔 99% 的账，算的就是这种失败。

成绩来自厂商自己的说法和行业报道，没有见到第三方测试。KNAPP 的副总裁 Puchwein 2020 年 1 月对《麻省理工科技评论》说，换用 Covariant 之后，机器人能拣的商品从 Obeta 品类的 10% 到 15% 升到约 95%，剩下的是玻璃制品一类易碎品，留给人拣。2021 年 2 月一家英国物流媒体介绍这套产品时，数字是另一组：运行一年多，每天最多工作 14 小时，峰值每小时 600 件，与人工工位相当，准确率 99%，处理的是可拣品类中的 70%。两处的比例为什么不同，99% 是怎样数出来的，报道都没有交代。

放到这一章的问题里看，这台机器人能跟上每周几百种新货，靠的不只是网络，还有任务本身的宽松：放进箱子就算完成，失败可以重试，易碎的可以留给人。

---

## 练习

**重新看那段你最熟悉的抓取 demo**。把里面出现的物体一个个数出来。这些物体里有几个是刚体、几个是软的、几个会形变、几个存在姿态约束（握把手、握刀柄）？这段 demo 实际覆盖了“抓取问题”的多大一块？

**找一段公司发的高成功率抓取数据**（比如 Covariant 在德国仓库里的 99% 识别准确率、Figure 的 95% 条码朝向正确率）。这个数字描述的究竟是哪一类物体、什么样的 setup？把它背后的边界条件写下三条。要是出了这三条边界，数据还成立吗？

**把厨房抓取拆一遍**。在你家厨房挑出 20 个物体（盘子、勺、生鸡蛋、剥了一半的洋葱、一袋面粉、一个装着汤的碗、剪刀、保鲜膜……）。针对每一个物体，写一句“它的抓取难点是什么”。看一看哪些是现有 grasp planner 就能处理的、哪些必须靠触觉、哪些离不开任务上下文、又有哪几样连人类动手前都得想一下？

**对比触觉传感器**。读一读 GelSight、DIGIT、ReSkin 三篇主要 paper 的 limitations 节。看看它们各自承认的失败模式是什么？这三种传感器，又分别更适合解决前面 20 个物体里的哪几个？

## 参考文献

1. Jeffrey Mahler, Jacky Liang, Sherdil Niyaz 等. Dex-Net 2.0: Deep Learning to Plan Robust Grasps with Synthetic Point Clouds and Analytic Grasp Metrics. arXiv:1703.09312, 2017. https://arxiv.org/abs/1703.09312
2. Kevin M. Lynch, Frank C. Park. Modern Robotics: Mechanics, Planning, and Control. Cambridge University Press, 2017. https://hades.mech.northwestern.edu/index.php/Modern_Robotics
3. Russ Tedrake. Robotic Manipulation: Perception, Planning, and Control. MIT 课程讲义, 2020-2026. https://manipulation.csail.mit.edu/
4. Wenzhen Yuan, Siyuan Dong, Edward H. Adelson. GelSight: High-Resolution Robot Tactile Sensors for Estimating Geometry and Force. Sensors 17(12), 2762, 2017. https://www.mdpi.com/1424-8220/17/12/2762
5. Mike Lambeta, Po-Wei Chou, Stephen Tian 等. DIGIT: A Novel Design for a Low-Cost Compact High-Resolution Tactile Sensor with Application to In-Hand Manipulation. arXiv:2005.14679, 2020. https://arxiv.org/abs/2005.14679
6. OpenAI, Ilge Akkaya, Marcin Andrychowicz 等. Solving Rubik's Cube with a Robot Hand. arXiv:1910.07113, 2019. https://arxiv.org/abs/1910.07113
7. Kenneth Shaw, Ananye Agarwal, Deepak Pathak. LEAP Hand: Low-Cost, Efficient, and Anthropomorphic Hand for Robot Learning. arXiv:2309.06440, 2023. https://arxiv.org/abs/2309.06440
8. Octo Model Team, Dibya Ghosh, Homer Walke 等. Octo: An Open-Source Generalist Robot Policy. arXiv:2405.12213, 2024. https://arxiv.org/abs/2405.12213
9. Moo Jin Kim, Karl Pertsch, Siddharth Karamcheti 等. OpenVLA: An Open-Source Vision-Language-Action Model. arXiv:2406.09246, 2024. https://arxiv.org/abs/2406.09246
10. Jie Wang, Matthew Leonard, Kostas Daniilidis 等. Evaluating π0 in the Wild: Strengths, Problems, and the Future of Generalist Robot Policies. GRASP Lab, University of Pennsylvania, 2025. https://penn-pal-lab.github.io/Pi0-Experiment-in-the-Wild/
11. Evan Ackerman. Covariant Uses Simple Robot and Gigantic Neural Net to Automate Warehouse Picking. IEEE Spectrum, 2020. https://spectrum.ieee.org/covariant-ai-gigantic-neural-network-to-automate-warehouse-picking
12. Karen Hao. AI-powered robot warehouse pickers are now ready to go to work. MIT Technology Review, 2020. https://www.technologyreview.com/2020/01/29/276026/ai-powered-robot-warehouse-pickers-are-now-ready-to-go-to-work/
13. KNAPP's Pick-it-Easy Robot proves a powerhouse for electrical wholesaler Obeta. Warehouse & Logistics News, 2021. https://warehousenews.co.uk/2021/02/knapps-pick-it-easy-robot-proves-a-powerhouse-for-electrical-wholesaler-obeta-2/

下一章：[第 5 章 导航](05-navigation.md)
