<!-- SPDX-License-Identifier: BSD-2-Clause-Patent -->
# 一加平板 USB-C 显示链路

Sm8750Dp 解析本板端口通知。C/E 只接受 mux 2，D/F 只接受 mux 3。两者都保留 USB2。ErhaiPump 独占 WCD939x 的 I²C，在工作线程切换 SBU 并回读。两个驱动必须一起构建和替换。SBUPlanValid 表示配置合法，SBUPending 表示排队中，SBUVerified 表示本次开关回读通过，SBUErrno 是正数错误码。所有属性仅供诊断。

HDMI 线断开使 SinkGeneration 失效，整坞或方向改变也使 RouteGeneration 失效。睡眠撤销路由，恢复依赖新的端口通知。未验证冷插及实机供电共存。切换过程中 USB2 开关会短暂断开，首次临时启动不要接存储。

运行 dp-d0、dp-wcd-port、pump-usbss、dp-handoff。真机通过 AUX 读取对端 DPCD 和 EDID。DpDiscovery 中 rev 表示 DPCD 版本，edid 和 check 表示显示器参数表版本和校验结果。支持首项为详细时序的 EDID 1.3 和 1.4。标准时序由 dp-edid-tables.py 从 pins/dp.lock.toml 指定的 drm_edid.c 提取，仅使用显示器声明的模式。接收端支持 DPCD 1.1 及以上时，先经 0x600 确认或恢复 D0，再读 EDID。两种路由在同一次 AUX 会话内尝试训练。DpTraining 记录本次热插拔状态、训练结果、锁存时序和硬件帧号。

DpDiscovery 的 block 从 1 开始计扩展块，tag 为十六进制，offset 为块内字节位置。section 指示失败阶段。未分配的视频代码不会清除相邻有效模式，校验和错误或数据越界仍拒绝整份 EDID。

离线 SST 模型按实际训练结果筛选 RGB 8 bpc 时序。优先选择可用的基础块首选时序，否则按像素面积、刷新率排序，平局沿用 EDID 顺序。视频流和测试桌面使用同一项。支持 720p、1080p、3840×2160 和 4096×2160 的常用 CTA 时序，1440p 等通过详细时序读取。HBR2 两通道可容纳 CTA 4K30，四通道可容纳 CTA 4K60，均须显示器明确声明。HBR3 仅供协议测试。物理时序与 macOS HiDPI 缩放分别验收。

dp-handoff 联测 MDSS 位 12 和内屏位 0。DPU 内核支持独占注册，端口服务在已验证的路由上启动 AUX 会话。持有服务引用直到 bound() 为假。注册后才允许初始化，关闭控制器后才释放注册。DpAuxSession 在供电后绑定代次再开启中断，退出时若时钟仍可用则先屏蔽再撤销，失去时钟时不碰控制器寄存器。中断仅应答、记录首个终态并通知，工作线程按状态取 FIFO。lockAux 必须是独立的中断安全锁，coreReady、寄存器读取与通知不能睡眠。硬件没有在此接口中提供逐命令标签，超时后仍需实机确认复位能隔离迟到的回复。

AUX 会话先独占 MDSS 中断槽，再向 Sm8750Dwc3 申请保留已开启的 AUX、COM_AUX 和参考时钟。USB 下电时保留组合 PHY 的三个分支及 USB3 参考时钟，照常设置保持位。关闭 AUX 后先交还时钟再撤销中断注册。bound() 为真时保留两个服务和会话。此保护只约束 USB 驱动的软件关钟，不能保证深睡时仍供电。实际端口服务须先停流、排空事务并关闭会话，再进入休眠。

AUX 控制器在接入中断前配置 QMP DP AUX 并回读 PD_CTL。holdDisplayAndPhy 必须锁定已验证的路由、供电与包括 PIPE 在内的时钟，独占 DP0 和 DP PHY。共享 COM 只读核对，只有 USB 已空闲并完成复位的独占路径可写配置。仅最后一个所有者离开时复位 COM。routeCurrent 不阻塞地检查路由和接收端两项代次。coreReady 和 phyReady 分别判断两个窗口，不能阻塞，操作期间状态必须稳定。会话代次只标识身份，传输需要两侧就绪。退出时只要控制器可访问就屏蔽中断，独立处理 PHY 关断。releaseDisplayAndPhy(false) 要求资源所有者恢复后才能复用。板级总线见 Sm8750DpAux.h。

SBU 回读成功且 HPD 有效时，Sm8750Dp 报告线程向 Sm8750Dwc3 请求 UsbPhySample。它记录当时的 route、sink、USB 交接状态和五个 GCC/TCSR 原始值。只比较同次启动中与 RouteGeneration、SinkGeneration 一致的样本。交接值 2 为设备模式，3 为已交出控制器。睡眠、交接过渡或查询失败时不生成新样本。记录不授予 PHY 访问权限，不能据此判定已出图。

板级 SST 路径使用同一个选中时序。宽总线时钟按 kHz 减半。硬件路径保持同步模式，用完整像素速率和实际链路分频计算 MVID/NVID，TU 也按完整速率计算。未压缩 RGB 输出前清零 P0 DSC DTO，退出时还原。beginPixels 在已训练、通道映射和 RGB8 已配置、P0 独占且自测和独立时序已停的条件下开启时钟并返回硬件版本。setPixelReg 保留原配置。联合路径由 startBoardStream 配置 DPU 扫描源和就绪通知，只有 sendVideo 写发送命令。waitVideoReady 在本次视频就绪中断后返回主链路状态，失败返回零。teardown 须先停流并确认空闲，再恢复配置和时钟，不回放命令。真机由 Sm8750DpVideo 驱动。链路在线和帧计数递增后，仍须单独核实屏幕可见画面。

### Erhai 外屏扫描

`dp-scanout` 从 EDID 和训练结果进入 `Sm8750ExternalDisplay.h`，按实际 DPU 时序约束过滤模式，再用 `Sm8750DpScanout.cpp` 提交第一帧和后续帧。只允许空闲的 DMA2/3，保留内屏 LM0–3、DMA0/1 和 DMA4/5。外屏 3840 宽时左右各扫描 1920 像素。两个带保护页的 IOVA 窗口在内屏光标窗口之后。禁止直接借用参考板的地址或 DMA4/5 对应的 VBIF 编号。Linux SM8750 catalog 的 DMA2、DMA3 分别使用 XIN 9、13。

拔线及失败时先撤销显示头，再停流、停时序、排空取数、解除路由、同步页表，最后归还资源。Held 表示仍有资源在用，所有者必须保留通道、时钟、映射及回调上下文，直到 disconnect 成功。不能在 Held 时关断 PHY 或释放帧。

内屏翻页服务在安装根页表前核对两条非安全 MDSS 路由。DpTablesReserved 只表示已预留外屏空页表。实际映射帧前还要在翻页锁内复核路由和活动根页表。Sm8750DpLive.h 读回 MM0，叠加带宽并在退出时核对和恢复投票。DpuDpFrames.inc 持有两块有线内存，确认 VBIF 排空和 TLB 同步后才释放。

### 板级视频时钟和停流

`Sm8750DpVideo.h` 通过 AUX 总线访问 DISPCC、P0、LINK 和 AHB。授权须覆盖 STATUS2 和全部寄存器窗口，保持到资源归还成功。外屏启动前拒绝占用中的视频分支。仅使用 RBR、HBR、HBR2，分频由 DpStream 计算。发送后同时检查本次 READY 和主链路状态。撤销时保持 PIXEL0 和 INTF0 运行直到收到本次 IDLE，再停时序，排空取数，恢复配置及分频，最后关闭主链路。失败保留资源，DpStopStage 标记卡点，等待显式退出。dp-scanout 使用寄存器模型，板级实现须单独验收。

### 独立桌面验收

D/F 使用两通道，C/E 使用四通道并保留 USB2。四通道优先尝试显示器声明的 3840×2160 60 Hz。若计划阶段资源或预算不足，在同一快照中选择可用模式，硬件提交失败后不重试。DpTraining 的 stage、result、timing 分别记录启动步骤、扫描结果与尝试的时序 ID。首次锁存前显示头不可用。内屏注册后，ErhaiDpPort 常驻并匹配独立 NativeGopDisplay。未接屏时默认表面使用 CTA VIC 16，仅用于离线初始化。接入后按实测 EDID 和已锁存时序重建显示属性，通知桌面。拔出时清理前一代图层和待刷新内容。DisplayPortCount 表示端口数。验证时还要检查 DpDesktopGeneration、系统活动屏幕列表和实际桌面。每次重训更新代次。合成器等待 GPU，写独立缓冲，整帧提交给空闲槽。USB 归还共享 PHY 前同步请求停流。若失败则保留资源。

依次检查 DpTablesReserved、DpDiscovery 的 latched、ErhaiDpPort 的 StreamGeneration、外屏 NativeGopDisplay 的 frames-shown 随内容增长。彩条只能确认首帧。还须看见独立移动窗口、内屏正常、拔插和唤醒恢复。双通道 HBR2 仅在 EDID 和预算允许时尝试 4K30。未验收 4K60、HiDPI 和帧率。外屏使用软件 VBL，独立硬件锁存确认。回退需整体恢复之前的内核集合。

UsbHostReady 表示 Apple xHCI 已运行、根端口供电与 DMA 范围检查通过。此前只更新端口状态。USB 停机前先向原显示服务请求停流，继承混合模式时也一样。主控巡检会接纳迟注册的显示服务。迟到的混合路由仅能加入已匹配的混合配置，纯 USB 硬件状态需要下一次停机交接。不要在运行中的 USB 总线上强制复位。

主控唤醒时，若 HPD 与已验证的混合路由仍有效，旧接收端代次失效。若 ErhaiPump 已撤销 SBU，须等新的端口通知。电源恢复后、开关恢复前可排队，禁止重放睡前引脚配置。恢复验收检查 SBUVerified 和新的 StreamGeneration。

外屏在锁存后复查主链路。显示器身份使用 EDID 厂商、产品和数字序列号，无序列号的同型号屏幕可能共用偏好。软件 VBL 和刷新属性保留小数刷新率，实际缩放模式须在 macOS 中另验。

ErhaiPower 按接收顺序确认端口通知，包括订阅期间的端口 0。PanAckDrops 记录上次 ErhaiPower 会话重置后的确认队列溢出次数。通道代次、充电服务 PD 或就绪状态改变都会重置会话。DroppedMessages 记录收件箱丢失。两者为零也不能证明固件发过新通知。没有新通知时，重新连接扩展坞后核查路由。

主控停稳期间，若已收到连接中的 C/D/E/F 通知，首次 WCD 读回尚未完成时可以先准备 QMP。出现错误或仍有旧路由待恢复时禁止提前准备。AUX 仍要求读回成功。分别核查 SBUPending 与 SBUVerified。迟到通知不会触发运行中 xHCI 的复位。

已交接的 USB 主控先唤醒时，开关驱动可以接收新的端口通知，只有自身电源恢复后才执行。若唤醒早于延迟休眠收尾，工作线程仍会处理这次唤醒。两种唤醒均不会凭空恢复缺失的引脚通知。

若启动在 acquire 失败，读取 Sm8750Dp 的 DpAcquireFailure。它保留同一连接第一次资源申请错误，后续 AUX 超时不覆盖。申请成功、断开、切换接收端或 USB 停用时清除。vbif 的 detail/observed 记录掩码和请求或状态，vbif-read 记录两次读数。mm0-range 记录平均与峰值，mm0-vote 记录目标与回读，rc 是底层返回值。DMA 错误记录槽号和字节数。只在字段可用时解读数值。 MM0 传输错误的 step 对应 Sm8750RpmhStep 枚举值，reg、expect、seen 分别为十六进制的 DRV 相对偏移、期望值和读回值。reg 为零表示没有寄存器证据。IRQ 清除只报告当前槽位。
