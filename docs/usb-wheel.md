# ESP32-S3 USB OTG 双指滚动与鼠标回退

从 `dma-v27-touchpad-scroll` 起，原生 USB（GPIO19 D− / GPIO20 D+）提供 CDC 调参串口和一个 HID 接口。Windows 10/11 选择 **Precision Touchpad** 模式时，旋钮模拟两根手指在同一触摸板上纵向平移，让窗口收到系统识别的手势。未选择触摸板模式的主机仍可使用 v25/v26 高分辨率鼠标滚轮。两条通道互斥，不需要常驻上位机、额外驱动或 `SendInput`。v28 沿用这套 USB 接口，电机换线后的校准结果见[实机驱动记录](drive-calibration-20261212.md)。

## 使用

1. 连接板上的原生 USB 口，打开配套 `D:\kk\rust\cf-gui\src-tauri\target\release\wl1-studio.exe`。
2. 进入“智能旋钮”，连接设备应用串口（本机为 COM8，编号由 Windows 分配）。查看“USB 滚动输出”的**输出通道**：`Windows 精确触控板（Precision Touchpad）· 原生双指滚动` 表示主机已选择触摸板，不是固件仅声明支持。若显示鼠标回退，调高倍率不会将它变成双指手势。
3. 先试 **1×**；要移动得更慢可试 0.5×，更快可试 2×。在“滚动速度倍率”输入 **0.1–10×**，点击“应用滚动速度”，以设备回报为准。倍率控制每圈的手指位移，不是 Windows 指针速度或每格行数。
4. 点击「开启滚动输出」，把光标放到能上下滚动的长页面上，慢转、反转再停手。不需要“一键连接并启动”、电机校准或力反馈。Windows「蓝牙和设备 → 触摸板 → 滚动和缩放」须启用双指滚动，方向遵循该处的设置；老应用仍可能按行滚动。若 `surface_enabled:false`，检查系统是否停用了触摸板（包括连接鼠标时停用的选项）。

倍率仅保存在设备 RAM，重启恢复 **1×**。应用倍率不启停电机、不切换滚轮、不修改手感配置、不写 NVS；上位机的电机参数保存也不会持久化滚轮倍率。旧固件仍可使用开关，但速度编辑不可用，需要升级固件。

开关只写运行时状态，不写 NVS，不修改或保存任何手感参数。重启默认关闭；开启后关闭上位机或关闭 CDC 端口，HID 滚轮继续独立工作。USB 暂停、未枚举、编码器失效，以及校准或故障状态会抑制滚轮并丢弃历史位移。恢复时从当前位置重新计量，不补发离线期间的转动。

**触摸板映射：每圈 4320 × gain 个逻辑 Y 单位**。纵向范围 0–4095，对应约 64 mm；1× 约为 67.5 mm 手指行程/圈，0.5× 和 2× 分别减半和加倍。它不是屏幕像素；窗口的滚动比例、惯性以及能否逐像素平移由 Windows 和目标软件决定。正编码器方向对应两指向触摸板下方移动。

**鼠标回退映射：每圈 36 × gain 个传统刻度**，独立于可编辑的手感档距。主机启用 120× 分辨率时，对应每圈 **4320 × gain 个 HID 单位**；例如 0.5×、1×、2× 分别对应 18、36、72 个传统刻度/圈。Windows 一个传统刻度通常为 Wheel delta 120，协商后一个 HID 单位对应 delta 1，不需要等待满 10°。转速与输出速率成正比，不额外添加速度加速曲线或长时间惯性。正编码器方向对应正 HID Wheel，负方向对应负值。

## 实现与时序

- C++20 / ESP-IDF 5.5，固定 `espressif/esp_tinyusb 2.2.0`，传递依赖由 `dependencies.lock` 锁定；使用 S3 USB OTG 内部 PHY 和 TinyUSB DMA。
- 编码器任务发布一个固定大小的角度快照。独立 CPU0 任务每 1 ms 处理跨圈、8 ms 时间常数的一阶平滑、0.0005 rad 角度迟滞和分数 HID 单位累积，最后使用 0.55 单位施密特阈值。停转后只有短暂滤波收尾，不会外推速度持续滑行；稳定空闲不发 HID 报告。发送路径没有逐帧堆分配。
- 重复样本不推进滤波；编码器失效、异常跳变、超过 20 ms 采样间隔、USB 停顿/恢复、启停和倍率改变均清除软件历史，重新以当前位置计量。同倍率重发不重置基准。已提交 USB 硬件的最后一个报告不能撤回，暂停/禁用后仍可能完成；不承诺在途报告取消。
- FOC 仍在 CPU1 以原频率运行，USB 线程优先级低于编码器任务。实时控制线程只发布一个原子许可位，不调用 USB、不等待 USB，也不执行滚轮计算。
- HID 有 Mouse、Digitizers/Touch Pad 和 Device Configuration 三个顶层集合。主机用 Input Mode Feature 选择鼠标（0，复位默认）或触摸板（3），也可关闭表面报告。触摸板能力为 3 个并行槽位；旋钮只生成两个固定且相隔约 25.4 mm 的触点，X 不变、Y 同步变化。使用微软文档的默认 256 字节认证状态数据，不代表产品获得签名或认证。
- 触摸板活动时按 8 ms 帧间隔（125 Hz）报告两指，时间戳单位 100 µs。每次新手势先积累 96 个 Y 单位（约 1.5 mm，1× 时约 8°）的净位移，防止微抖被识别为双指轻点；进入手势后不再按此门槛分段。停转约 120 ms 同帧抬起。达到虚拟表面边缘时先在最后成功提交的坐标抬起，再在新起点落下，不会按住手指跳回去。极高速或端点持续拥塞时限制积压，不追发长轨迹。禁用、故障、倍率/模式变化后只允许补发必要的抬起；挂起时保留抬起，重新枚举时丢弃旧主机的触点。
- 鼠标回退的有效载荷仍为五字节 `[buttons=0, x=0, y=0, wheel_lo, wheel_hi]`（Wheel 为有符号 16 位小端），v27 增加 Report ID 1，双指报告使用 ID 3。两种模式均不主动发送按键。
- Wheel 位于独立逻辑集合，带标准 Resolution Multiplier（Generic Desktop / Usage 0x48）一字节 Feature：逻辑 0/1 对应物理倍率 1/120。GET_REPORT/SET_REPORT 支持主机协商；无协商时默认 1，按传统刻度输出，保证距离不变。Feature 是主机控制的分辨率，不是 GUI 的速度倍率。运行时切换分辨率会丢弃软件待发量，但不能重新缩放已经在途的一份报告。
- USB 枚举始终包含 HID 接口，开关/速度调节不重新枚举设备。VID/PID 为 `303A:4005`，设备版本 `0x0103`（v25/v26 为 `0x0102`），序列号来自芯片 MAC；本机串口仍为 COM8。CDC 保留协议 v1 和通道名 `usb_otg_cdc`。
- CDC 发送按 FIFO 剩余容量推进，兼容 DTR/RTS 为低的旧调试客户端，完整回复仍有发送超时和换行重同步。USB 服务与电流控制分离。

官方接口说明：[Espressif USB Device Stack](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32s3/api-reference/peripherals/usb_device.html)、[esp_tinyusb 2.2.0](https://components.espressif.com/components/espressif/esp_tinyusb/versions/2.2.0/readme)、[Microsoft 触摸板集合与报告](https://learn.microsoft.com/en-us/windows-hardware/design/component-guidelines/touchpad-windows-precision-touchpad-collection)、[主机模式与选择性报告](https://learn.microsoft.com/en-us/windows-hardware/design/component-guidelines/touchpad-configuration-collection)。

## 协议

```json
{"id":1,"op":"wheel_enable"}
{"id":2,"op":"wheel_disable"}
{"id":3,"op":"wheel_configure","wheel":{"gain":1.5}}
```

`wheel_configure` 要求 `wheel` 为对象且 `gain` 是 0.1–10 的有限数字，缺失对象返回 `wheel_config_required`，非法倍率返回 `wheel_gain_range`。命令允许在 active 时执行，只更新 USB 通道的 RAM 映射；失败不改变配置。回复沿用完整状态结构：

```json
"usb_wheel": {
  "supported": true,
  "enabled": false,
  "mounted": true,
  "suspended": false,
  "ready": false,
  "output_mode": "touchpad",
  "surface_enabled": true,
  "touchpad_units_per_turn": 6480,
  "high_resolution_supported": true,
  "resolution_multiplier": 120,
  "gain": 1.5,
  "gain_min": 0.1,
  "gain_max": 10,
  "steps_per_turn": 54,
  "reports": 0,
  "steps": 0
}
```

`output_mode` 是当前由主机选择的 `touchpad` 或 `wheel`，不是人工设置项；旧版固件无此字段。`surface_enabled` 反映主机选择性报告开关，`touchpad_units_per_turn` 是当前增益对应的触摸板纵向位移。`resolution_multiplier` 和 `steps_per_turn` 只描述鼠标回退映射，不参与计算触摸板速度。

`enabled` 是设备确认的开关状态，`ready` 表示当前满足输出条件；开关确认后的下一次 USB 任务更新才刷新 `ready`。`high_resolution_supported` 表示固件能力，`resolution_multiplier` 才是主机当前实际选择的 1 或 120。`steps_per_turn` 是可含小数的传统刻度/圈，不是 HID 单位/圈。浮点值有 float32 回读误差，例如 `gain_min` 可能为 0.10000000149。

`reports` 是成功提交给 HID 端点的累计报告数；`steps` 在鼠标模式累计 Wheel 增量绝对值，在 v27 触摸板模式累计已提交的 Y 移动绝对值（一次平移只计一次；落下、重定位、抬起和静止帧不计距离）。跨模式/分辨率后可能混合不同单位，不能用当前倍率换算总距离。两者为 uint32，不能替代主机实际接收验证。

## 构建、再次烧录与诊断

在 ESP-IDF 环境执行 `idf.py reconfigure build`。已有 sdkconfig 从 Serial/JTAG 版本升级时，要同步 `sdkconfig.defaults` 的 `CONFIG_TINYUSB_*` 设置，或在独立构建目录中生成新 sdkconfig。保留原电机配置，禁止为了获得 HID 而烧写 USB PHY 相关 eFuse。

本轮验证的正式镜像是 `build/touchpad-v27/idf/smartknob_s3.bin`。下方通用命令的 `build/smartknob_s3.bin` 指刚在默认目录构建的产品；使用独立构建目录时应替换为实际产物，不要误刷旧镜像。

应用运行在 USB OTG 模式时，原 Serial/JTAG 下载口不再同时可用。使用本工程的 1200-baud touch 入口进入 ROM 下载模式：

```powershell
python tools/usb_bootloader.py --port COM8
# 确认工具报告的 ROM 端口，例如 COM7，然后仅烧录应用分区：
python -m esptool --chip esp32s3 --port COM7 write_flash 0x10000 build/smartknob_s3.bin
```

固件先向电机线程请求停机并等待确认，再切换 PHY 和重启到 ROM。普通 115200 波特率的连接、关闭和 DTR/RTS 变化不会重启设备。若应用无法运行，仍可按住 BOOT、点按 RESET、松开 BOOT 进入 ROM。仅写应用分区保留现有 NVS。

正式镜像不启用 `CONFIG_KNOB_DIAGNOSTICS`。调试镜像新增 `CONFIG_KNOB_DIAGNOSTIC_CAPACITY`，默认 1024，减少轨迹缓冲占用，为 USB 与完整 JSON 回复保留堆空间；采集周期仍按总时长和容量计算。它不改变手感、电流参数或控制频率。

v27 可运行 `python tools/windows_touchpad_check.py`，从 Windows 指针 API 独立核对 `303A:4005` 与 `POINTER_DEVICE_TYPE_TOUCH_PAD` 是否为**同一个设备**。运行 `python tools/wheel_check.py --port COM8 --require-touchpad --output build/touchpad-check.json` 检查协议、主机模式、倍率边界/回读、CDC 重连和电机配置隔离；该命令会停用电机与滚动，结束恢复原倍率。以上都不能替代手拨旋钮在目标窗口验收。

鼠标回退时，`tools/windows_wheel_capture.py` 使用 Windows Raw Input 监听真实硬件事件，按 VID/PID 过滤，记录滚轮增量、按钮标志和 X/Y。它不生成鼠标事件，也不向电机发送命令。

v24 历史备份、构建、逐次失败及验证记录保存在 `build/usb-wheel-20261113/`；当时的桌面验证在配套仓库 `.local/usb-wheel-20261113/`。不要将这些历史运动结果视为本次重新接线后的验收。

## 2026-12-11 v27 实机检查

- 正式 ESP-IDF 5.5.6 镜像仅写入应用分区 `0x10000`。运行镜像与构建 ELF 的 SHA-256 一致；升级前后的 24576 字节 NVS 逐字节一致，原模式 8、配置与校准记录保留。全程未启动力反馈或重新校准。
- COM8 回报 `output_mode:touchpad`、`surface_enabled:true`。独立从 Windows Raw Input 取得 `303A:4005 / 0D:05` 的设备句柄，对同一句柄调用 `GetPointerDevice` 返回类型 4（`TOUCH_PAD`）、最大触点数 3；不是把笔记本已有的触摸板算进本设备。系统的双指平移选项已开启。
- 35 项 CTest、53 项 Python 离线回归通过。实机协议检查覆盖 0.1–10× 边界、非法参数拒绝、重连与恢复。cf-gui 的 Rust 串口路径验证 0.5× / 2× 分别为 2160 / 8640 Y 单位/圈，再恢复 1×。新上位机的发布程序位于 `D:\kk\rust\cf-gui\src-tauri\target\release\wl1-studio.exe`。
- 临时开启滚动的观察期间（16.56 秒），16 次读回均 ready、占空比全零，编码器角度未变、HID 报告增量为零。**这是静置检查，不是手拨、目标窗口像素效果或休眠恢复验收。** 结束时 `idle / fault:none`、滚动关闭、1×。原始检查和备份见本地 `build/touchpad-v27/`。

## 2026-12-09 v26 更新

SSI/PWM 接线经用户纠正后，v26 的编码器错误与失败增量均为 0。ADC 精度修复只烧录应用分区，Windows 仍协商 120×，模式 8 和全部用户配置保留。当时一次受限校准通过三相检查及 29+29 点拟合，但第四个独立位置误差 0.216414 rad 超过 0.20 rad。该次没有保存，故障锁存、零输出且滚轮关闭。换线前的零点不适用于新接线。详细证据见 [v26 校准记录](calibration-adc-20261209.md)。

## 2026-12-09 v25 初次验证（接线更正前的历史记录）

- 正式、非诊断固件已仅写入应用分区。运行 ELF SHA-256 与 `build/smooth-wheel-20261209/idf/smartknob_s3.elf` 一致；升级前后 **24576 字节 NVS 逐字节一致**，重启后原配置、校准及质量数据保持。
- CTest **31/31**、Python 离线回归 **53/53**、ESP-IDF 正式构建通过。新增轨迹测试覆盖细分输出、慢转、小角度噪声、停转、双向跨圈、不同采样周期、低分辨率回退、倍率更改、失效样本及拥塞；新增 HID 描述符/Feature/报文布局检查。
- COM8 实机确认 Windows 选择 `resolution_multiplier:120`。`tools/wheel_check.py` 在零电机输出下验证倍率边界、重复应用、12 类非法输入与 CDC 重连；最终倍率 1×、滚轮关闭，原电机配置和已保存校准读回未改变。
- 配套上位机 270 项前端测试、13 项 Rust 核心测试和 16 项旋钮测试通过，生产构建、类型检查及相关 lint 通过。另显式运行默认忽略的 COM8 实机用例，经正式 Rust 串口/解析路径验证 0.1、0.125、2.5、10×，两次断连/重连与恢复 1×；13 份回报保持原故障、零输出和滚轮关闭。此测试没有启动 GUI 或驱动电机。
- **当时的阻塞**：升级前后 MT6701 均持续报 `encoder_crc`；初查母线约 11.54 V、采样有效、三相 duty 均为 0。该阶段没有清故障、重新校准、启动力反馈或自动驱动转子，也没有将旧校准视为适用于新接线；后续状态见上方 v26 更新。
- 未验证实际手拨的 Raw Input 增量、目标窗口观感、主机休眠恢复。120× Feature 协商通过不等于这些项目已经通过。后续接线更正后的 CRC 检查已通过，受限双向校准仍未通过，因此没有保存新零点。
- 原始状态、Flash/NVS 备份、协议检查与构建产物在 `build/smooth-wheel-20261209/`，汇总为 [`validation-summary.json`](../build/smooth-wheel-20261209/validation-summary.json)。上位机实机记录在其 `.local/smooth-wheel-20261209/`。首次默认波特率全 Flash 备份在 60 秒超时，未写 Flash；改用 460800 波特率在同一期限内成功后才烧录。

只做协议/协商检查，不驱动电机：

```powershell
python tools/wheel_check.py --port COM8 --require-high-resolution --output build/wheel-check.json
```

该工具不清故障、不写 NVS，恢复初始倍率并保持电机和滚轮关闭；输出文件须不存在。

## 2026-11-13 v24 验收结果（历史）

已烧录正式、无诊断入口的镜像，运行 ELF 散列与最终构建一致。C++ 30 项、Python 53 项、前端 384 项和 Rust 196 项测试通过；Rust 另有 18 项环境/硬件测试默认忽略。Biome、TypeScript、rustfmt、Clippy 与两个生产构建通过。

真实 Windows Raw Input：诊断镜像以 0.12 A 最大激励、500 ms 驱动做正反转，各收到 18 个 ±120 的滚轮事件；关闭滚轮后同样转动收到 0 个事件。X/Y 和按键均为零。关闭 CDC 后的独立转动另收到 19 个事件。两类动作均由编码器实际测量产生，未注入合成 HID 数据。

最终正式镜像在原配置下，滚轮关闭/开启分别运行 25.125 / 25.269 秒，控制频率为 4999.761 / 4999.763 Hz。两段分别有 6 / 5 组采样拒绝，没有 transport、pair_change、反馈恢复、编码器错误或故障；拒绝计数未隐藏，也不宣称全程零拒帧。

Release 上位机通过真实 COM8 的开关、断开和重连检查。最后恢复升级前未保存的 RAM 模式 1 / active，运行上限约 0.8 A，滚轮关闭；完整配置、已接受校准及质量数据与初始快照相同。NVS 的 24576 字节与备份逐字节一致，没有将 RAM 模式覆盖到原持久化配置。电脑休眠未在本轮实测，不将其列为实机通过项。
