# Tesla-P4CAN-Ultra (`v3.46.0-Ultra`)

> **Freedom404** · Developer: **lipanlp**
> 基于 ESP32-P4 + 3× SN65HVD230（原生三路 TWAI CAN）的特斯拉车控与辅助驾驶增强固件。

---

## 核心功能与本版强化（v3.46.0-Ultra）

1. **Ultra 专属强化套件（v3.46.0-Ultra · 多协议蓝牙氛围灯 & P 挡防重启强化版）**
   - **智能 CAN 联动蓝牙氛围灯（支持 LED BLE + LED DMX 全系）**（`ultra_ambient_ble.h`）：ESP32-P4/C5 作为 BLE 主机直连第三方 **LED BLE / XCP (`7E ... EF`)**、**LED DMX 00/01/03 (`7B FF ... BF`)** 及 **LED DMX 02/04 (`7B ... BF`)** 车载氛围灯（`0xFFE0/0xFFE1` 与 `0xFFF0/0xFFF3`），支持按设备名自动识别协议与手动切换；网页支持 1600 万色调色盘、7 大精选主题、亮度/流光模式/速度 NVS 断电记忆与一键 **「临时释放蓝牙」**；支持 **AP/NOA 冰蓝科技青、地板电赛道红/强回收翡翠绿、转向与眨眼闪绿、P 挡暖白迎宾/R 挡警戒橙、CAN 休眠自动熄灯** 五大独立实时联动。
   - **P 挡防重启与 BLE 栈稳定性加固**（`service_settings.h` / `eap_anti_restart.h` / `ultra_ambient_ble.h`）：`0x331` 即时回显改用 2 ms 有界等待避免丢帧、P 挡下强化 20 Hz 补发并将 NVS 持久化移出 CAN 接收热路径；氛围灯 BLE 任务栈扩容至 10 KB 并加严断连防竞态保护。
   - **CAN-First 极速冷启动快照**（`ultra_fast_boot.h`）：将车型、CAN GPIO、USB 被动模式与 `0x331` 免重启缓存打包为单条带 `FW_VERSION` 哈希 + IEEE CRC32 校验的 NVS 快照；冷启动跳过启动死等与 Wi-Fi/BLE 前置初始化，**约 3–8 ms 拉起三路原生 TWAI CAN 控制器并立即抢发 `0x331`**，同时保留完整 NVS 配置校验与安全模式回退。
   - **ESP32-P4 芯片热监控 & 重启黑匣子**（`ultra_board_diag.h`）：调用 ESP32-P4 片内硬件温度传感器并支持 `-10~80°C` / `20~100°C` 自动宽温换挡；顶栏常驻实时芯片温度徽章，点击直达 **「系统健康 & 重启黑匣子」** 面板；通过 `RTC_NOINIT_ATTR` 断电前快照持久化记录最近 12 次重启原因、上次运行时长、异常前芯片温度与堆内存以及冷启动 CAN 上线耗时。
   - **全屏 HUD 副屏仪表盘**（`ultra_hud_drag.h`）：手机横屏 OLED 纯黑防眩光液晶仪表，5 Hz 零延迟显示车速、P/R/N/D 挡位、当前驾驶模式（舒适/运动/狂暴）、左右转向灯、双向充放电能量条、AP/NOA 光环、SOC/电芯温度，内置常亮 WakeLock 与一键「左右眨眼」按钮。
   - **Dragy 平替：0–100 弹射加速计时器**（`ultra_hud_drag.h`）：基于 50 Hz 车速 `0x257` + 微秒级硬件定时器，自动测 `0–60` / `0–100` / `60–120 km/h` 与峰值功率（kW / 匹），实时绘制速度-时间加速曲线并 NVS 保存历史最佳。
   - **「左右眨眼」礼貌致谢（Wink Thank-You）**（`ultra_wink_wiper.h`）：基于已验证转向灯通道交替闪烁 `左→右→左→右` 并自动收尾关灯，支持 1–3 轮与 450/650/850 ms 节奏可调。
   - **AP 下强制关闭自动雨刮**（`ultra_wink_wiper.h`）：拦截 BODY `0x3E9 DAS_bodyControls` 中的 `DAS_wiperSpeed`，告别特斯拉晴天自动干刮；手按雨刮键自动让位 20 秒。
   - **智能 Kickdown 地板电（柔和 / 均衡 / 激进三档模式）**（`ultra_drive_modes.h`）：深度 + 急踩速率（`dP/dt`）双条件零迟滞触发、松油门平滑保持、刹车/AP/非 D 挡瞬退，直观显示当前「舒适 / 运动 / 狂暴」状态。
   - **特斯拉极简双环电池健康看板**（`ultra_battery_health.h`）：100% 纯只读 BMS 监听（`0x132 / 0x292 / 0x352 / 0x332`），自适应 2021+/2022+ BMS 复用格式，SVG 双弧环显示 SoH% & SOC%、双向充放电功率条、电芯温差与一致性 ΔmV 双诊断卡。
   - **远光灯频闪 Strobe 多模式触发**（`ultra_strobe.h`）：BODY `0x249` 跟随原厂滚码计数器 + 自动 CRC/DLC 适配；默认 **「短拉 + 长拉（松手即停）」**，可选「三连拉」或「仅网页手动」及 2–15 秒定时锁存。
   - **脱困打滑 / 越野 / 关闭 ESP 漂移 / 动力狂暴**（`ultra_drive_modes.h`）：BODY `0x293` 牵引力控制（支持可自由开关的脱困打滑 Slip Start、双电机越野、P 挡 Dyno 漂移）与 `0x2B6` 实读反馈。
   - **Wi-Fi 智能节能休眠**（`ultra_wifi_sleep.h`）：空闲 N 分钟安全休眠热点降温（不撕裂 ESP-Hosted 与蓝牙），下次上电自动恢复。
   - **可视化中文 CAN 抓包分析器**（`ultra_can_inspector.h`）：35+ 特斯拉常用报文中文名、变化字节蓝色高亮、多 ID 过滤与 CSV 导出。
2. **高优先级 `0x331` 上电免重启补发（深度强化）**
   - 修复原版 PR #15 中 `0x331`（6 字节 / 12 hex 字符）NVS 缓存重启读回失败的问题，完整支持 1–8 字节缓存持久化。
   - **开机最早抢发（`eapNrBootPrime()`）**：底盘 CAN 初始化就绪后、早于 Wi-Fi / 蓝牙 / Web 任务启动前立刻抢发首帧，抢在车机 MCU 锁存之前到位。
   - **服务循环置顶 + 两段式高频补发**：上电前 5 秒 20 Hz 高频抢发，5–60 秒 10 Hz 持续补发；收到车端自发 `0x331`（2 秒规则）后自动让位。
   - 网页端新增独立 **「0x331 补发」开关**（NVS 断电保存）与实时状态/计数/缓存载荷显示（位于 **`设置 → 服务模式`**）。
2. **无限距离召唤（`0x309` → `0x3DB`）**
   - 精确替换 `0x3DB` 手机坐标中的 `lat 0|28`、`lon 28|29`（共 57 bit）为车辆自身 GPS 坐标 `0x309`，完整保留 byte 7 精度位，不动 `0x3DC` 目标点。
   - 收到原厂 `0x3DB` 时立即回显并在 5 秒窗口内以 **10 Hz** 持续补发心跳；保留原厂松手即停安全机制。
   - 网页端独立开关（默认关闭，NVS `sruOn`）+ 实时目标距离 / 原厂距离 / 帧数诊断（位于 **`设置 → 功能 → 无限距离召唤`**）。
3. **完整保留上游 v3.35.3 核心能力**
   - **R79 解锁**（原生高优抢占槽 + Mode 1 时序 + 硬件诊断抓包）
   - **Nag-killer（方向盘手握提醒抑制）**、**连续 AP（变道后自动重连 AP）**、**自动转向灯（NOA 进阶 EAP）**
   - **TLSSC（红绿灯/停车标志控制）**、**恢复 TLSSC**、**一键电池预热**
   - **SmartShift 实验性自动换挡**（V12 `0x229` / V13-14 `0x678`）、**灯光功能**、**加速响应**、**S3XY 蓝牙按键**
   - **网页端 Wi-Fi 无损 OTA 升级**（`设置 → 固件更新`）
4. **中文仪表盘 + Freedom404 标识**
   - 默认中文界面，顶部状态栏与关于页集成 **Freedom404** 标识与版本信息。

---

## 硬件接线与推荐配置

### 1. CAN 引脚映射（默认，可在网页「CAN GPIO」修改）

| 物理总线 | 控制器 | TX | RX |
| :--- | :--- | :--- | :--- |
| CAN 1 · BODY（车身） | TWAI 0 | GPIO 20 | GPIO 21 |
| CAN 2 · CHASSIS（底盘） | TWAI 1 | GPIO 22 | GPIO 23 |
| CAN 3 · PARTY（动力） | TWAI 2 | GPIO 26 | GPIO 27 |

### 2. SN65HVD230 收发器硬件改造（必做）
1. **拆掉 `120 Ω`（丝印 `121`）终端电阻**，保持焊盘开路（万用表测 CANH–CANL 应为几十 kΩ，切勿短接）。
2. **拆掉第 8 脚 `Rs` 旁的 `10 kΩ`（丝印 `103` 或 `01C`）斜率电阻并短接焊盘到 GND**，开启 **1 Mbps 高速模式**。

---

## 成品固件与编译

### 直接刷入成品 OTA 固件
* `firmware/Tesla-P4CAN-Ultra-v3.46.0-zhCN-C5-ota.bin`：适用于 **ESP32-P4 (rev v3.x) + ESP32-C5**（32MB Flash）的中文版网页 OTA 升级包。
* 刷入方式：P 挡连接模块热点 `P4-CAN-XXXX` → 浏览器访问 `http://192.168.4.1` → **`设置 → 固件更新`** → 上传 `.bin` 即可自动重启完成升级。

### 从源码编译（Arduino-ESP32 `3.3.12`）
```bash
# 1. 生成内嵌中文界面的独立工程目录
python3 tools/prepare_chinese_build.py \
  --project . \
  --destination ./build_variants/work \
  --output-root ./build_variants

# 2. 使用 arduino-cli 编译（ESP32-P4 REV3.X / 32MB Flash）
arduino-cli compile \
  --fqbn esp32:esp32:esp32p4:ChipVariant=postv3,FlashSize=32M,PartitionScheme=app3M_fat9M_16MB,PSRAM=enabled,USBMode=hwcdc,CDCOnBoot=cdc,FlashMode=qio \
  --output-dir ./firmware \
  <上一步输出的工程路径>
```
> 注：若板载无线协处理器为 **ESP32-C5**（如部分 Waveshare ESP32-P4-WIFI6 批次），编译前需先安装 SparkFun 的 ESP32-C5 hosted 替换库；若板载 **ESP32-C6**（如 ESP32-P4-NANO），直接用官方默认 Arduino-ESP32 `3.3.12` 编译即可。

---

## 致谢与开源协议

本项目遵循 **GNU General Public License v3.0 (GPL-3.0)** 开源协议，详见 [LICENSE](LICENSE)。

* 上游基线项目：[06066060606060/P4can-universal-unlock](https://github.com/06066060606060/P4can-universal-unlock)
* `0x331` 免重启与 `0x309 → 0x3DB` 无限召唤方案参考：[baicyber/P4can-No-Reboot](https://github.com/baicyber/P4can-No-Reboot)
* SmartShift 自动换挡模块：[kl79613/P4can-automatic-shifting](https://github.com/kl79613/P4can-automatic-shifting)

> ⚠️ **免责声明**：本固件仅供封闭场地研究与测试使用。涉及辅助驾驶与召唤距离的相关功能请务必在安全环境下全程人工监控，使用即代表自行承担全部风险。
