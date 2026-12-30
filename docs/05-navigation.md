# 第 5 章 导航（地图死了吗？）

> 基础模型在导航中的作用，常被理解为替代了 SLAM（同时定位与建图）。在本章讨论的系统里，基础模型主要用来**给地图加上语义信息**。占据栅格图只记录每个格子是否被占用，有了语义信息，系统才能把“去厨房”这样的指令对应到地图上的位置。底层仍要做几何定位。常用的方法包括对齐点云的 ICP、重访同一地点时校正地图的回环闭合（loop closure），以及校正累积误差的图优化（graph optimization）。

---

先设想一个典型的仓储盘点 setup。一台轮式底盘上的软硬件配置相当标准：车身前后各挂一颗 RealSense D455，顶上一颗竖直方向带 16 条扫描线的 Velodyne 16 线激光雷达，IMU（六轴：加速度 + 陀螺仪）选了 Bosch BMI088；算法上走 Cartographer 跑 2D LIDAR SLAM，再由 ROS2 时代的导航栈 Nav2 来做局部规划。

它在主货架区里走得稳稳当当。可一拐到货架尽头，停在那片用作打包区缓冲的金属反光支架前面，姿态估计就抖了起来。LIDAR 在那面金属上遭遇了回波多重反射，激光打出去再收回来，像平白走了一段不存在的距离。Cartographer 内部的 scan match score（当前帧能不能跟地图对齐的得分）开始报黄。视觉那边 ORB 特征点（一种角点检测 + 描述子）在反光金属上漂得更厉害，每帧抓到的角点跟上一帧根本不在一处。靠 IMU 推算的位置也在漂移。大概十秒后，系统估计的机器人位置已经落在墙里。

机器人当时接到的任务是去某个货位扫描箱子。在它错乱的内部坐标里，那个货位如今落在了墙体后面。全局路径朝着墙规划过去，局部的 costmap（代价地图：每格标走过去的代价）却照样看得见近处的墙。于是它走到墙前停住，重新规划，再停住，来回反复，直到全局重定位触发，才把姿态拉了回来。

到了 2026 年，这样的场景在工厂、仓库和医院里仍然常见。原因不在没人懂 SLAM，现实环境里总有一些角落会让 SLAM 的假设不再成立。这一章讨论基础模型提取的视觉特征和 **VLN**（视觉语言导航，即按自然语言指令导航）能缓解哪些问题，哪些问题仍需经典导航栈来处理。

再设想另一个对照。一台跑着纯视觉栈的家庭服务机器人，被部署在一栋老式公寓楼里。它在客厅里表现得近乎完美，问题偏偏出在连通客厅与卧室的那条走廊上：整条走廊长 4 米，两侧全无修饰的白墙，脚下的地板纹理整齐划一。导航栈跑的是基于 DINOv2 patch feature（每个图像小块的视觉向量）的检索定位（retrieval），用图库中与当前帧最相似的图像所对应的位置来估计当前位置。走到走廊正中间，它的 retrieval top-1 命中了自己图像库里另一条相似的走廊，于是把当前位置认成了公寓的另一头，照着错误的位置继续规划，越走越偏。

这件事在领域里被称作 **perceptual aliasing**（感知混淆）：两个不同的地方看上去几乎一样，光凭画面分不开。它在视觉 SLAM 里是个老问题，换上 foundation 视觉特征也没有消失，低纹理又重复的结构依旧容易认错，公寓楼里的走廊正是典型。

---

先把经典导航栈交代清楚，不为讲历史，只因后文处处得拿它作对照。这套系统自底向上环环相扣：视觉或激光先做几何定位，融合模块稳住位姿，位姿落成地图表示，顶上的规划栈再按图寻路并控制底盘。

底层的几何定位分视觉和激光两路演进。在**视觉 SLAM** 这一线，萨拉戈萨大学的 ORB-SLAM 系列（ORB-SLAM、ORB-SLAM2、ORB-SLAM3）在 2015 到 2020 年间，把 monocular（单目）、stereo（双目）、RGB-D（带深度的 RGB）与 inertial（带 IMU）全部打通。它的骨架很清晰：提取 ORB 特征，用 bag-of-words（以视觉词的出现频次表示图像）识别重访地点，完成回环闭合，再挂上 g2o（一个图优化求解库）做 graph optimization。这套体系至今仍是学术界常用的 baseline，也有 AR 头显厂商拿它改出自己的跟踪方案。同一时期，LSD-SLAM 和 DSO 走了 direct method（不挑特征点，直接用像素亮度对齐）的路子，前者给出半稠密深度，后者只用稀疏的点，好处是角点很少的地方也能用上像素梯度。

面对光照与纹理变化，**LIDAR SLAM** 比纯视觉稳健得多，在工业部署场景中几乎是默认选择。Google 的 Cartographer（Hess 等，2016）让 2D LIDAR 能以 5 cm 的分辨率实时建图并做回环。3D 领域则沿着 LOAM 那一支演进，LIO-SAM（Shan 等，2020）把 LIDAR 与 IMU 紧耦合进因子图；再往后又有 FAST-LIO2、Point-LIO 这类更看重速度的版本，2021 年 Hilti 挑战赛成绩最好的一队，用的就是 FAST-LIO2 的变体。再进一步把各路传感器所长拼起来，就到了多源融合：IMU 提供短时间内的高频姿态估计，轮式里程计（wheel odometry）估计底盘在地面上的位移，GPS / RTK 提供户外全局位置参考，LIDAR 与视觉则用于回环检测。底下的 EKF、UKF 或 factor graph 负责把这些信号融合到一起。Maybeck 那本 *Stochastic Models, Estimation, and Control* 是这一行的经典教材，不过在工程现场，ROS 里那个现成的 robot_localization 软件包往往就够用了。

位姿稳住后，观测才能落成地图表示。诞生于 1985 年的 **occupancy grid**（Moravec & Elfes，1985）至今仍是最常见的栅格地图，ROS 里的 costmap_2d 把静态层、障碍层和膨胀层一层层叠起来，让规划器拿到一张可以直接跑 A*/Dijkstra 寻路的地图；在 3D 空间里，OctoMap 多年来一直是常用的选择，近几年 NeRF 与 Gaussian Splatting 这条技术线才开始进来充当 dense 表示。地图之上便是规划栈：ROS1 时代的事实标准是 MoveBase，到了 ROS2 则被全面重写为 Nav2（Macenski 等，2020 年起），新架构把 behavior tree 放在顶层做调度，底层灵活接入各色 planner（NavFn、SmacPlanner）与 controller（DWB、TEB、MPPI）。走到 2026 年，用 ROS2 的轮式平台大多还是选 Nav2，也还看不到哪个 foundation model 成了它的通行替代品。下文介绍新方法时，可以对照这套导航栈，看哪些模块被替换了，哪些功能是后来加上的。

---

对照这套经典栈，近几年的新进展主要落在三处：前端升级图像特征，地图上方叠起语义查询层，稠密层引入三维高斯渲染。前端的变化来自 Foundation 视觉特征。Meta 开源的 **DINOv2**（Oquab 等，Meta，2023）与后续演进，在大规模无标注图像上用 self-supervised 方式训练 ViT，模型公开，可以直接取它的 patch feature 来用。这类 feature 对光照、视角与风格的变化比较稳健，语义信息也比 ResNet 那一代丰富。最直接的影响体现在视觉 place recognition 上：原先习惯用 NetVLAD 那一套，AnyLoc（Keetha 等，2023）发现，拿 DINOv2 的 patch feature 配上 GeM 或 VLAD 聚合，不必再为这个任务训练，平均成绩就能超过 NetVLAD。不过大片白墙本身没有多少可辨的特征，换用 DINOv2 也容易认错。另一边，做局部匹配的 SuperPoint + SuperGlue（Sarlin 等，2020）那一派同样在进化，LightGlue（2023）比 SuperGlue 更快也更准。

图文对齐模型成熟后，催生了过去三年的 **Open-vocabulary semantic mapping**，主要研究如何用自然语言查询地图上的物体和位置。早期做法把特征直接写进空间：CLIP-Fields（Shafiullah 等，2022）把 CLIP feature 存进一个隐式神经场，让系统能用自然语言查询场景里的位置，输入“sink”这个词，出来的就是场景里水池所在的 3D 位置；OpenScene（Peng 等，CVPR 2023）则把每个 3D 点的 feature 跟 CLIP 文本 embedding 逐一对齐，在 ScanNet 上做 zero-shot 3D 分割。ConceptGraphs（Gu 等，2024）迈得更远，把场景拆成 object node，每个 node 带上视觉语言 feature 和文本描述，再让 LLM 在这张 graph 上回答 query，像“找一个能装下我这只杯子的容器”这种问题，它能在 graph 上推算出来。

往真机执行上走，OK-Robot（Liu 等，Meta + NYU，2024）把开放词汇检测、体素语义地图和 AnyGrasp 组合到 Stretch 机器人上，在陌生家庭里做取放，成功率 58.5%，说明“open-vocab 语义地图”在真实家庭里已经能用，但离可靠还有距离。扩展到大空间时，HOV-SG（Werby 等，2024）把分层场景图带了进来，自上而下分出楼层、房间与物体三层，规划器可以在不同层做粗细不一的 query。若想直接对接二维规划器，还有 **VLMaps**（Huang 等，2023），用 LSeg 给每个像素算出落在 CLIP 空间里的 feature，再 project 到 2D top-down 地图上，让人在与 occupancy grid 同样的栅格里就能直接查“沙发在哪”，结构直接，容易接到现成的规划器上。需要看清的是，这些工作没有哪一个真正替换了 SLAM。它们都要先从别处拿到相机位姿和深度，再往上叠一层语义，位姿的来源可以是 RTAB-Map，可以是手机，也可以是激光 SLAM。几何定位仍是构建语义地图的前提。

语义层之外，近两三年 **Gaussian Splatting** 进入导航圈子，改写了稠密地图层。3D Gaussian Splatting（Kerbl 等，SIGGRAPH 2023）原本是 graphics 里做新视角合成的工作，但它的副产品是一个稠密、可微、能实时渲染的 3D 表示。SplaTAM（Keetha 等，CVPR 2024）、Gaussian-SLAM 和 MonoGS 把 3DGS 跟 SLAM 结合起来，让人边跑 SLAM 边建一张 photorealistic 的稠密地图。这样的地图适合用在仿真闭环（拿真实 splat 当 sim 环境）与远程巡检（远端工程师戴 VR 头盔走进机器人扫出来的 splat 里看现场）上。只是拿它充当定位 backbone 还不够 robust，跑长了容易漂，更稳妥的用法是作为 dense layer，叠在传统 SLAM 之上。

---

前面都是先建图再查询，VLN 这一支则是另一回事，让策略直接看画面按指令走。**Vision-Language Navigation** 的 setup 是：人给一句自然语言指令（“走出这个房间，往左拐，进第二个有钢琴的房间”），机器人要按这句话从 A 走到 B。这个 task 在学术上对应着 R2R（Anderson 等，2018）、REVERIE（Qi 等，2020）、RxR（Ku 等，2020）、VLN-CE（Krantz 等，连续动作版，2020）这几个 benchmark。跑 VLN 主要靠三个环境与数据集：Habitat（Savva 等，Facebook AI，2019 起到现在 Habitat 3.0）让 agent 在 photorealistic 的 3D 重建场景里运行；底层场景大多取自扫了 90 个真实建筑的 Matterport3D（Chang 等，2017），绝大多数 VLN benchmark 都建在它上面；再就是包含 1500+ 室内场景 RGB-D 扫描、重心更偏向 3D understanding 的 ScanNet（Dai 等，2017）。学术界从 2018 年起就在做 VLN，真机实验 2020 年起才零星出现，2024 年以后多了起来，离商用部署还有距离。症结之一在于仿真器里的图像跟真实 RGB 有差距，对只在仿真里训练的策略影响尤其大。

真机部署这一路的转折点绕开了仿真，来自 Sergey Levine 团队在伯克利用真机数据做出的 GNM、ViNT 与 **NoMaD** 系列。GNM（General Navigation Model，Shah 等，2022）在 6 种机器人、约 60 小时的数据上训练 goal-conditioned policy，输入当前图像与目标图像，输出 action；ViNT（Visual Navigation Transformer，2023）把 backbone 换成 transformer，做到了基于 image-goal 的 zero-shot 跨平台泛化；NoMaD（Goal Masked Diffusion Policies，2023）又用 diffusion policy 把 exploration 与 goal-reaching 两个过程收进同一个网络里。这类方案不需要度量地图（metric map，即用实际距离和坐标表示空间的地图）。给它一张目标图像，它就对着当前画面一步步走过去。要走长距离时，再配一张由图像节点组成的拓扑图：不用的是度量地图，并非地图本身。

这里需要辨清界限：GNM、ViNT 和 NoMaD 算不上 VLN，它们接收的是图像目标而非语言目标。用图像作目标有个好处：画面省去了语言里的歧义，机器人不必去猜“那个红色的椅子”到底指哪一把。真想把语言指令接进来，就得在外面再叠一层 VLM，把句子拆成一串路标或子目标。这条路线 2022 年就有了真机工作，比如 **LM-Nav** 用语言模型抽取地标，再用 CLIP 在拓扑图里找到对应的图像。

说到 VLN 的 sim2real 迁移，还有笔账需要算清楚。R2R 原版跑在离散的导航图上，看的是真实全景照片；VLN-CE 才把任务搬进 Habitat 仿真器里连续行走。真机上，用仿真导航数据加网络图文与视频训练的 NaVid（2024），在四种室内场景的 200 条指令上成功率（SR，success rate）约 66%；训练路子相近的 NaVILA（2024）在 25 条指令上做到 88%，其中复杂指令为 75%。两家的场景和指令都不同，不能直接比。但仿真到真机的落差依然存在：Gervet 等 2022 年在六个陌生家庭里比较找物体的导航方法，端到端策略在仿真里有 77%，到真机只剩 23%，作者归因于仿真与真实图像差得太远；先建语义地图、再做规划的模块化方案则做到 90%。图像这一头的差距怎样缩小，第 7 章会讲。

---

顺着前面两条线看下来，可以给出第一个明确态度：在传统机器人学界争论了三十年的度量地图（metric map）与**拓扑地图**（topological map），分工正在重排。度量地图给出精确坐标，拓扑地图只提供节点和边。Kuipers 从 90 年代起就用 Spatial Semantic Hierarchy 讲清了分层架构，但在工业落地上，大家长期坚持跑度量地图，只因连续坐标更利于做精确规划。

进入 LLM 时代，拓扑地图回潮有三层原因。对规划而言，LLM 天然擅长在由节点与边构成的图上做符号推理，直接塞给它一套精确坐标系，模型反而无从下手；对建图而言，基础模型的视觉 feature 让“两张图是否属于同一地点”的判断不再依赖精确几何匹配（geometric match），单靠特征距离就能判定，拓扑地图里的节点合并难题有了更稳健的解法；而在长距离任务里，坐标误差会不断累积，拓扑边只关注“能不能从 A 到 B”，对累积误差没有那么敏感。

像 ConceptGraphs 与 HOV-SG 这一路工作，都在构建**场景图**（scene graph），也就是在图的节点上挂载语义属性，前者的节点只有物体，后者还分出了楼层和房间。走到 2026 年，技术走向愈发明确：底层的 metric SLAM 照旧在跑，但上层的规划越来越多地交由拓扑与语义图来接管。在我看来，LLM 加快了这种分工的形成。

---

明确了上下层分工，工程选型接着要回答两件事：不同场景配什么传感器，以及能不能省掉 SLAM。传感器在户外与室内截然不同：户外和工业场景里，**LIDAR** 依然是默认选项，VLM 与基础视觉在户外多半还是辅助。

这条判断也有反例：特斯拉靠相机的 Robotaxi，截至 2026 年 6 月在奥斯汀约有 20 辆车无人监督地运营；John Deere 2022 年推出的自主拖拉机靠六对双目相机感知障碍；Boston Dynamics 的 Spot 出厂时也靠相机定位，要适应更暗的环境才加装激光雷达。但激光仍是主流，Waymo 和 Nuro 的 robotaxi 都带着 LIDAR。原因并不复杂：室外光照剧烈多变、测距跨度大、动态物体杂乱，视觉的度量精度很难一直稳住；而 LIDAR 直接测距，误差通常在几厘米以内，也不依赖环境光。如果你接手的任务处于户外或半户外环境（园区、停车场、码头），第一选择依然是 LIDAR。为了压低成本，可以挑选便宜的新型号：2026 年 9 月 Livox Mid-360 标价 979 美元，Hesai 面向量产车的 ATX 在 2025 年已降到 200 美元左右。不要指望靠 4 颗 RGB 摄像头搭上 DINOv2 就能替代它，跑通 demo 不等于能长期部署。

到了家用场景，情况刚好同户外反了过来：纯视觉能应付大部分情况，剩下的麻烦集中在低光、重复走廊和玻璃墙上。家庭环境的大部分区域属于强纹理、近距离、光照可控且动态干扰少，纯视觉技术栈能够跑得相当平稳。做家用人形机器人的 1X 和 Figure，公开的传感器配置都以相机为主：Figure 03 的公告没有提到 LIDAR；1X NEO 用一对立体鱼眼相机跑 SLAM，生成三维占据栅格。

但纯视觉方案在三个特定的家庭子场景里始终绕不过去。晚上灯关掉之后，RGB 摄像头在只有几 lux 的环境里噪声很重，DINOv2 那套特征也帮不上多少忙，面对这种环境，要么加上红外补光，要么加装一颗低成本 LIDAR，要么干脆提醒用户夜间不要让机器人巡逻。遇上公寓楼里两条近乎相同的过道这类重复走廊和重复墙面，纯视觉的**地点识别**（place recognition）又容易陷入混淆，这时要么用 WiFi RSSI（接收信号强度）或 UWB anchor（超宽带定位基站）辅助定位，要么加一颗 LIDAR 靠空间几何结构来打破歧义。更棘手的是大块玻璃墙，摄像头直接穿透玻璃拍到后方的物体，算法便误以为道路通畅；这类场景 LIDAR 同样会失效，因为 905 nm 激光会直接穿透许多家用玻璃，ToF 相机用的也是近红外光，补不上这个缺口，比较稳妥的工程解法是在底盘前端加装超声波传感器，再配一条碰撞条，在近距离划出物理禁区。

所以在家庭环境里，硬件上至少要保留一颗超声波传感器或低线数 LIDAR 作为**兜底**。一颗 RPLIDAR A1 再配上几颗超声波，零售价一百多美元，低光和玻璃这几处就不再全靠相机。软件上还有一个成本很低的补充办法：WiFi RSSI 指纹定位。Google 从 2011 年起就在手机的室内定位里用到 WiFi 信号。住户和邻居家里的路由器通常不常挪动，在某处扫到的 BSSID 列表连同信号强弱，就可以当作“在哪个房间”的粗略指纹。做家用机器人时，不妨把这层信息放在视觉栈底下充当先验（prior）。它给不出厘米级的精度，但在视觉特征认错地方时，可以提示“机器人当下更可能在客厅而非卧室”，全局重定位也就不必搜遍整套房子。

不管前端配什么传感器，语义地图仍要依靠 SLAM 等方法提供位姿。判断一个系统是否省去了 SLAM，关键要看它从哪里取得位姿。市面上有些公司的营销话术常常宣称：“我们直接用 foundation model 做 navigation，不需要 SLAM。”遇到这种说法，先要看它的演示条件：地面是否平整，光照是否恒定，有没有长期定位的需求。一旦把真机放到真实环境里长时间运行，跨过几个房间，碾过地毯与门槛，底座那套 SLAM 该怎么算依然得怎么算。

翻阅论文就能印证：OK-Robot 要先用 iPhone 上的 Record3D 把屋子扫一遍，得到带位姿的 RGB-D 图像，几何定位这一步交给了手机。ConceptGraphs 的真机实验里，位姿来自 RTAB-Map，Jackal 小车上的底图则由 VLP-16 激光雷达加 Open3D SLAM 建成。VLMaps 也是先用 RTAB-Map 估出相机位姿，再把特征投到地图上。新一波所谓的语义地图，是叠在传统 SLAM 之上的一层**表征**（representation）。LLM 与 VLM 进场之后，真正改变的只是给系统套上了一层交互 interface，让你得以用自然语言去 query 这张地图。但在地图底层，从 ICP、scan matching 到 loop closure、bundle adjustment 与 factor graph，经典的几何与优化算法一个都没少。下图是经典栈和叠在它上面的语义层，虚线是语义层向下取用的东西。

![经典导航栈与叠在上面的语义层](figures/05-navigation-1.svg)

图 5-1　经典导航栈与叠在上面的语义层

这件事情的影响，会落在技术选型与团队招聘上。假设一个团队听信了“SLAM 已经过时”的说法，招来的都是做 VLM 的算法工程师，却没有一个人懂得调试 g2o；等到真机部署在客户家中，运行一段时间后位姿漂了几十厘米，就很难有人说得清误差从哪里来。能够沉下心调试 SLAM 系统的工程师依然不可缺少，值得好好珍惜。

---

前面默认环境大体静态，真到现场，路上的行人和动态障碍物、到站后的操作衔接是另外两道难题。围绕 **Social navigation** 的探索，从 Trautman 与 Krause 在 2010 年提出 IGP（interacting Gaussian processes，把行人与机器人的互相避让一起预测）算起，已经做了十多年。近些年的 benchmark 有 CrowdNav（Chen 等，2019）与 SocNavBench（2021），数据集有 SCAND（2022），SACSoN（2023）除了数据，还给出了一套训练方法。NoMaD 的训练数据里也并入了 SACSoN 的数据，其中有行人密集的环境。

走到 2026 年，这依旧是一个未解的 open problem，症结出在三处。行人的行为意图是高度多模态的（要径直走过、要停下脚步、要主动让道，还是要走来搭话），机器人猜错意图的代价极不对称：碰擦到行人的代价，远比多绕两米远严重得多；文化背景还会带来差异，Joosse 等 2014 年在中国、美国和阿根廷做过一次在线问卷，中国的受访者比美国的受访者更能接受机器人靠近，单靠一地采来的社交数据集，很难保证跨地区、跨场景泛化；评估指标也始终难以达成共识，究竟何为“自然”几乎无法定量，规划轨迹究竟是否得体，往往只能凭 demo 视频的观感评判，难靠数字指标。因此在工业落地上，稳妥的策略是选择**保守**，比如检测到 5 米内有人就降速，距离缩短到 2 米内停下让路，僵持几秒依然受阻便播放语音提示。这些数字只是示例，真正的减速区和停止区，要按车速、制动距离和适用的安全标准来算。这套逻辑谈不上优雅，但行为可预测。这个难题短期内大概不会被 VLM 端到端一次性解决，更可能要靠足够大的真实社交数据集配合行为克隆，逐步落地。

穿过人群走到目标跟前，还会碰上常被忽略的**最后一米**。导航栈把机器人送到离目标点 30-50 cm 的地方后，通常由视觉伺服（visual servoing，按图像反馈调整运动）或操作策略接手。这一段要是出了差错，多半是物体识别和精确定位的事，跟前面讲的 SLAM 关系不大。基准测试的 navigation success rate 往往也不管这一米：R2R 规定停在目标 3 米以内就算成功，Habitat 的 ObjectNav 挑战赛规定的是 1 米以内，并且在原地转动视角就能看见目标物体。论文里算成功的一次导航，搬进实际产品，机械臂可能还够不到东西。看 demo 的时候，要专门留意这一段。

---

再看要求更严的户外与工业现场，成熟系统如何安置大模型与传统底座，正好拿来对照。Boston Dynamics Spot 的算法和源码不公开，但导航的接口与文档是公开的：机身四周五对双目相机负责近处避障，也供定位取特征，LIDAR 是可选的载荷，**GraphNav** 用路点和边组成地图，管地点之间的 topological route。这套 GraphNav 跟前面讲过的拓扑地图思路一致，它的技术文档里没有提到任何 LLM。至于语义那一块，则是叠在上层的产品：Orbit 里的 AIVI-Learning 负责看懂巡检画面，2026 年 4 月起接入了 Gemini 模型。

门槛更高的自动驾驶，展示了大模型进入主干后的形态。Waymo 那套系统不在本书的讨论范围之内，但拿来对照仍有启发：它至今仍事先测绘高精地图，行车时拿实时传感器数据与地图匹配来定位，感知靠激光、相机和毫米波雷达融合。变化发生在主干上：按 Waymo 2025 年 12 月的说明，车上的 Driver 以及训练用的 Simulator 和 Critic，都由同一个 **Waymo Foundation Model** 驱动，车端另有一层独立的校验，检查生成式模型给出的轨迹。摆出这两个例子，是要说明一件事：大模型可以进到上层，甚至进到主干，但在工业界要求最严的场合，底下依然保留着地图、几何定位和独立的安全校验。家用机器人有理由尝试得更激进一些，毕竟速度低，对硬件成本也更敏感；到了户外或是自动驾驶，这几样东西就很难轻易拿掉。

农业与野外巡检同样是一面镜子。这些跑在田里的农机，各家的传感器配法并不相同：Naio 的 Oz 靠 GNSS RTK 导航，John Deere 的自主拖拉机用 GPS 引导、靠双目相机发现障碍，Carbon Robotics 的自动驾驶套件则把相机、毫米波雷达和 LIDAR 融合起来。RTK 在开阔田野里能直接给出厘米级的绝对定位，而且误差不随行驶距离累积。可一旦进入树荫、温室或是楼宇夹缝，RTK 信号会变差甚至中断，系统要能平顺地切回 LIDAR 或视觉定位。多源融合下的 **health monitoring** 机制，也就是判断此刻哪一路信号还可信、该在什么时候切换，在工程上往往不比 SLAM 算法本身容易，只是刚入行时不容易看到这一点。

---

写到最后，不妨把整章所有判断背后的 meta 立场交代清楚：这一轮导航浪潮里真正的质变，在于**“什么是地图”**这件事情的边界被拓宽了，SLAM 本身并没有消亡。早期最常见的地图是一张 occupancy grid，视觉 SLAM 则留下一片稀疏点云。2013 年前后有了 OctoMap 这样的三维栅格，2020 年之后又加入了 NeRF 这类 dense 表示。2022 到 2023 年，CLIP-Fields 与 ConceptGraphs 相继出现。到了 2026 年，“地图”可以画成一套复合架构：最底层是 metric grid，往上叠着一层 dense 几何，比如用 Gaussian Splatting 来构建，几何之上架起包含场景拓扑的语义图（scene graph），最顶端则留出一个供大语言模型检索调用的 text interface。每一层架构各自应对一类 query：运动规划器向底层查 metric 坐标，VLM 按需调取 dense 几何，LLM planner 在 scene graph 上做关系推理，最终用户则用自然语言检索 text。这四层并行不悖，谁也取代不了谁。

既然地图成了四层结构，团队招人真正要找的就是能在这四层架构里都说得上话的人。只守着最底层的工程师在 2026 年依然有用武之地，但很难参与上层的设计；只懂最顶层的工程师能搭出漂亮的 demo，系统一旦实机部署，遇到定位出错就难以排查。夹在当中的那两层，最容易没有人负责。

顺着这个视角再看论文标题里的“**end-to-end navigation**”，就不要急着按字面理解。前面说过，Waymo 的主干换成了基础模型，外面仍有一层独立校验。NoMaD 这样的端到端策略，走长距离时也要配一张拓扑图；真要落地部署，外层还应当包上一层避障 safety controller、一层 recovery behavior 加上一层 mission supervisor。把第 1 章那张端到端 vs 分层的判断表挪到导航场景下，大部分 row 都会倒向分层。导航面对的物理现实跟抓取不同：耗时长、误差不断累积、失败代价高度不对称（撞人撞物远比单纯走错路严重），这几项特征都把选择推向分层体系。

---

## 案例：OK-Robot 进了十户人家

前面几次提到的 OK-Robot 出自纽约大学和 Meta，任务是在没去过的房间里，按一句“拿起甲，放到乙那里”完成取放。机器人是 Hello Robot 的 Stretch，用的模型都是现成的，没有为这个任务再训练。手机扫一遍房间不到一分钟，处理成地图不到五分钟：OWL-ViT 逐帧找出物体，对应的 CLIP 特征存进 5 厘米的体素。收到指令后，系统从体素里查出物体的位置，在 10 厘米见方的障碍栅格上规划路径。走到跟前，AnyGrasp 给出一批抓取位姿，LangSam 筛出落在目标物体上的。各步按固定顺序衔接，没有检错和补救。

论文报告，在十个家庭做了 171 次取放，全程做成的占 58.5%。导航这一步的失败率是 15%，抓取是 25%。去掉有歧义和明显不好抓的物体，清开周围的杂物后，又做了两轮实验。导航失败率降到 4%，抓取失败率降到 13%，全程成功率升到 82.4%。

作者又把三轮合起来细分，排在前三的原因是：没有从语义地图里查出要找的物体（9.3%），抓取模型给的姿态难以执行（8.0%），机器人硬件的限制（7.5%）。同一件东西换个说法，查询就可能失败；书和巧克力这类扁平的东西，两指夹爪很难从台面上夹起来；手臂完全伸出时只能承重 1 公斤。取放任务要求各步都成功。即使各模块的成功率都在八成以上，全程成功率仍可能不到六成。

回到本章讨论的地图分工，OK-Robot 靠几何栅格避障和规划路径，靠语义地图查找目标。最常见的失败就发生在查询这一步。

---

## 练习

**重看一遍 OK-Robot 的 paper（Liu 等，2024）**。这次只看它用了哪些现成的部件，跳过实验结果。找一找相机位姿从哪里来、路径用什么算法规划，数一数它底下到底有哪些“经典”组件，然后回到这一章问问自己：那些看似前沿的“新”工作，究竟有几个其实只是在老栈上面薄薄叠了一层？

**找一个你最熟悉的家庭/仓库机器人 demo video**。先按“户外 / 室内 / 半户外”给它打上场景标签，再去推测它选用了哪种定位栈（纯视觉 / LIDAR 主导 / 融合）。如果这家公司公开过技术博客，不妨找出来印证自己的判断。要是猜错了，回过头想想究竟是哪一步的直觉判断出了偏差？

**画一个你自己项目的“地图分层图”**。自底向上逐一梳理：底层 metric SLAM 选什么、要不要引入 dense 几何、scene graph 靠什么构建、最上层的 text query 又该如何接入 LLM。把每一层当前在团队里的负责人标出来。要是发现哪一层没有人接手，或者大家异口同声说“这个我不懂”，那正是你下一个必须招人的岗位。

**找一段你公司或竞品 demo 里机器人在走廊或者家里跑的视频**。把视线移向背景里的玻璃门、镜面与长走廊，仔细观察机器人在路过这几处时是否出现过停顿、抖动或是不自然的绕行。它卡顿的那几秒钟，往往就是一条线索，可以帮你推测它跑的是纯视觉，还是背后有 LIDAR 在兜底。

## 参考文献

1. Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez 等. ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM. arXiv:2007.11898, 2020. https://arxiv.org/abs/2007.11898
2. Wolfgang Hess, Damon Kohler, Holger Rapp 等. Real-Time Loop Closure in 2D LIDAR SLAM. ICRA, 2016. https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/
3. Steve Macenski, Francisco Martín, Ruffin White 等. The Marathon 2: A Navigation System. arXiv:2003.00368, 2020. https://arxiv.org/abs/2003.00368
4. Benjamin Kuipers. The Spatial Semantic Hierarchy. Artificial Intelligence 119, 191-233, 2000. https://web.eecs.umich.edu/~kuipers/research/pubs/Kuipers-aij-00.html
5. Nikhil Keetha, Avneesh Mishra, Jay Karhade 等. AnyLoc: Towards Universal Visual Place Recognition. arXiv:2308.00688, 2023. https://arxiv.org/abs/2308.00688
6. Qiao Gu, Alihusein Kuwajerwala, Sacha Morin 等. ConceptGraphs: Open-Vocabulary 3D Scene Graphs for Perception and Planning. arXiv:2309.16650, 2023. https://arxiv.org/abs/2309.16650
7. Peiqi Liu, Yaswanth Orru, Jay Vakil 等. OK-Robot: What Really Matters in Integrating Open-Knowledge Models for Robotics. arXiv:2401.12202, 2024. https://arxiv.org/abs/2401.12202
8. Ajay Sridhar, Dhruv Shah, Catherine Glossop 等. NoMaD: Goal Masked Diffusion Policies for Navigation and Exploration. arXiv:2310.07896, 2023. https://arxiv.org/abs/2310.07896
9. Jiazhao Zhang, Kunyu Wang, Rongtao Xu 等. NaVid: Video-based VLM Plans the Next Step for Vision-and-Language Navigation. arXiv:2402.15852, 2024. https://arxiv.org/abs/2402.15852
10. Theophile Gervet, Soumith Chintala, Dhruv Batra 等. Navigating to Objects in the Real World. arXiv:2212.00922, 2022. https://arxiv.org/abs/2212.00922

下一章：[第 6 章 长程任务](06-long-horizon.md)
