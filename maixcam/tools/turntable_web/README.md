# 转台调速与定位测试台 (`turntable_web`)

独立于相机和 XY 天车的转台调速网页工具，用于在不改动主业务代码的前提下快速排查并提高转台转速、验证 60°/120°/180°/300° 实测耗时与定位回正精度。

## 为什么当前转台偏慢（源码实查结论）
- 当前板上 STM32 固件（`stm32_snapshot/f103_remote/f103_remote_main.c`）默认参数：
  - `TT_RPM = 8u`（仅 48°/s，60° 纯匀速就要 1.25s，300° 单向回绕要 6.25s）
  - `TT_ACCEL = 180u`（斜坡仅 31ms，并非瓶颈）
  - `TT_BRAKE_MARGIN_MS = 450u`（到位后 STM32 阻塞多等 450ms 再回 `DONE`）
  - 另加 MaixCAM `pick_place/main.py` 中的 `TURN_SETTLE_MS = 300` ms
- 合计默认耗时：60° 约 **1.73s**（含相机停稳 ~2.03s），180° 约 **4.23s**，300° 约 **6.73s**（含相机停稳 ~7.03s）。

## 是否需要重烧 STM32？
- **在线调速不需要烧录！** 板上固件已经原生支持 `TP,<rpm>,<accel>`（1~200 RPM，1~255 accel）、`TB,<0|1>,<ms>`（0~2000ms）与 `TMODE,2`（0xF2 绝对闭环 + `0xF8` 当前位清零原点）。
- **免烧录固化**：调出满意的 `(rpm, accel, settle_ms)` 后，在 `pick_place/main.py` 启动发出 `TMODE,2` 之后紧接着下发一条 `TP,<rpm>,<accel>` 和 `TB,0,<settle_ms>` 即可永久生效。
- **可选 STM32 补丁**：见 `../stm32_patches/turntable_tp_query_optional.patch`（新增 `TP?` 回读指令，并在你确定实机最优值后可用于更新默认宏，严格保留 `0xF2` 与 `TMODE,2` 原点清零）。

## 使用方式

### 1. PC 仿真预览（不连任何硬件）
```powershell
python turntable_web/main.py --sim --port 8092
```
浏览器打开 `http://127.0.0.1:8092/` 即可预览界面与模拟测速。

### 2. 部署到 MaixCAM 2 实机调速（用户确认后再部署）
将 `turntable_web/main.py` 和 `turntable_web/page.html` 复制到 MaixCAM 2（例如 `/root/sorting/turntable_web/`），先退出占用 `/dev/ttyS0` 的 `pick_place` / `calib_web`，然后运行：
```bash
python3 /root/sorting/turntable_web/main.py --port 8092
```
电脑浏览器访问 `http://10.4.231.1:8092/`：
1. 手动把 1 号盒对准投放口，点顶部 **「设 0 号原点 (TMODE,2)」**；
2. 从 **15 RPM / acc 180 / 等 300ms** 起测，点 **「一键阶梯测速 (60°→120°→180°→300°)」** 与 **「连转 2 圈复核回正」**，观察盒体是否晃动、0 号盒标记是否回正；
3. 逐步试探 **20 / 25 / 30 RPM**，找到既快又稳的档位后点 **「保存当前参数到本地 JSON」**，并复制底部导出框的参数用于固化。
4. 测完点右上角 **「退出释放串口」** 即可安全恢复 `AT` 模式并释放 `/dev/ttyS0`。

## 自动化测试
```powershell
python turntable_web/test_turntable_web.py
```
