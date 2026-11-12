# ST 官方 PDF 资料

更新日期：2026-11-10

## 目录用途

本目录归档 ST 官方 STM32F4/STM32G0 安全手册、FMEA/FMEDA 和 X-CUBE-STL 应用笔记 PDF，来源包括用户提供资料和 ST 官网公开下载。

官方文件名保留英文和文档编号，便于和 ST 官网、认证资料清单、评审记录交叉核对。

## 文件索引

| 文件 | 重点用途 |
| --- | --- |
| `AN5698 Adapting the X-CUBE-STL functional safety package for STM32 IEC 61508 compliant to other safety standards.pdf` | X-CUBE-STL 与 IEC 61508 之外安全标准的适配参考 |
| `Customizing FMEDA for STM32 - AN5321 rev3.pdf` | STM32 FMEDA 定制、系统假设和项目化调整参考 |
| `FMEA for STM32F4 - AN5141.pdf` | STM32F4 FMEA 分析输入 |
| `FMEDA for STM32F4 - AN5140.pdf` | STM32F4 FMEDA、安全指标和诊断覆盖率分析输入 |
| `Safety self-test library Arm® Cortex®-M integration tips AN5659 rev1.pdf` | STL 在 Cortex-M 上的集成注意事项 |
| `Tool analysis for X-CUBE-STL functional safety support package AN5829 rev1.pdf` | X-CUBE-STL 工具分析和工具使用边界 |
| `um1840-stm32f4-series-safety-manual-stmicroelectronics.pdf` | STM32F4 系列 Safety Manual，关注使用假设、限制条件和硬件安全约束 |
| [um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf](um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf) | UM2455，STM32G0 系列安全手册；DM4 主控 STM32G071RBT6（LQFP64）的安全机制、使用条件和失效率资料获取入口 |
| `X-CUBE-STL advanced topics AN5936 rev2.pdf` | X-CUBE-STL 高级主题和集成补充说明 |

## UM2455 归档记录

| 项目 | 记录 |
| --- | --- |
| 原厂标题 | STM32G0 Series safety manual |
| 文档编号／版本 | UM2455 / Rev 4 |
| 原厂修订日期／页数 | 2023-06-23 / 96页 |
| 官方来源 | [ST 原厂PDF](https://www.st.com/resource/en/user_manual/dm00529038.pdf) |
| 入库日期 | 2026-11-10 |
| 适用对象 | STM32G0 系列；项目检索对象为 DM4 驱动板 U1：STM32G071RBT6，LQFP64 |
| 原件状态 | 保留原厂PDF内容，按官网文档编号命名；不改写、不重新生成 |
| SHA-256 | `d82402ea9d70138a6d3f98245d1387400557f5e3eb5f9b0849aad2fa5148d9ec` |

- 第2页：列出 AN5204（FMEA）和 AN5205（FMEDA）资料编号。
- 第9～79页：硬件/软件安全机制及使用条件，供项目逐项核对。
- 第80页第4.1节：具体型号、外设和安全机制配置的量化指标在 FMEDA 快照中，需向 ST 销售申请。
- AN5204/AN5205 尚未入库；本手册不提供已确认适用于 STM32G071RBT6 的单一 FIT 数值，不能将本次归档记作失效率数据已确认。

## 使用提醒

- 正式认证时需确认这些资料版本是否仍为 ST 当前推荐版本。
- FMEA/FMEDA 中的假设和指标不能直接替代项目级安全分析，必须结合 CPU2、DM4 各自实际 MCU、硬件电路、诊断策略和认证机构意见复核。
