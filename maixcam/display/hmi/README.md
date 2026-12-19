# 串口屏 2 列 × 3 行样式工程

屏幕：淘晶驰 TJC4827T150_011（5 寸 480×272，保持出厂 9600 波特率，不要写 bauds）。
软件：USART HMI 1.68.3。

文件：
- `sorting_screen_grid.HMI`：工程源文件（18 张图、字库 zk20、21 个控件，编译 0 错误）。
- `sorting_screen_grid.tft`：由工程导出的生产文件，1,077,384 字节。
- `zk20.zi`：字高 20、gb2312、微软雅黑字库，工程内 ID 0。
- 旧版单格样式 `sorting_screen.tft` 仍在 `maixcam/display/` 下保持不动。

图片 ID：0..15 为 16 种形状颜色（64×64，顺序见 `display_map.py`），16 为空白，17 为 480×272 表格底图（`../images_grid/17_bg_grid.png`）。

控件（与 `tjc_screen.py` 的 `TjcGridScreen` 对应）：
- 顶部：`n0`（第几件）、`t0`（最新一件名称，txt_maxl=24）、`n1`（总数）。页面前初始化写 `n0.val=0`、`n1.val=0`。
- 六格：`p1..p6`（64×64，初始 pic=16）、`t1..t6`（名称，154×28，txt_maxl=20）、`c1..c6`（件数，100×28，txt_maxl=12）。
- 坐标：p 在 (8,48)/(246,48)/(8,124)/(246,124)/(8,200)/(246,200)；t 在 p 右移 70、下移 2；c 在 p 右移 124、下移 34。
- 底色 bco 6406（顶栏）/8519（格子），高亮 bco=4710 由驱动运行时发送；文本框 sta 均为 solid color。

烧录（板上操作，烧录时由 `flash_tjc.py` 暂停并恢复 launcher）：
```
scp maixcam/display/hmi/sorting_screen_grid.tft maixcam:/tmp/sorting_screen_grid.tft
ssh maixcam "python3 /root/sorting/tools/flash_tjc.py /tmp/sorting_screen_grid.tft"
ssh maixcam "python3 /root/sorting/tools/screen_demo.py --delay 1.0"
```
状态：工程已编译导出；实际烧录和六格演示是否完成见任务记录，桌面编译不等于硬件验收。
