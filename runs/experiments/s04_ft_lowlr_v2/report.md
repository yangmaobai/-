# 实验报告：s04_ft_lowlr_v2

Round 2 clean fine-tune from simreal_ft_lowlr_v1 with cleaned train_s04_v2 (40 imgs x2) + draft_boot_v2 (67 imgs x1); compare vs baseline on s02_unseen30.

生成时间：2026-12-17T10:23:37.802876+00:00。实验身份 SHA-256：`8f85933f7dee832af9943eaedb0f1a4a49e5fa8aa0f830a026438b24805be9f6`。本报告不更换默认模型；封存测试只能使用一次。

## s02_unseen30（诊断，30 张）

| 候选 | 严格实例得分 | 漏检 | 重复 | 额外误报 | 每图误报 | 空图报警率 | 边界 IoU（未匹配记零） | 中位耗时 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| baseline_lowlr | 90.76% | 2 | 0 | 1 | 0.0333 | — | 0.7438 | 0.017 |
| s04_ft_v2_best | 86.62% | 2 | 0 | 1 | 0.0333 | — | 0.7571 | 0.016 |

## 配对比较（严格得分差，候选减基线）

| 候选 | 基线 | 数据 | 抽样单位 | 差值 | 区间 |
| --- | --- | --- | --- | ---: | --- |
| s04_ft_v2_best | baseline_lowlr | s02_unseen30 | image（30） | -4.14 点 | [-6.73, -1.60]（95%） |

