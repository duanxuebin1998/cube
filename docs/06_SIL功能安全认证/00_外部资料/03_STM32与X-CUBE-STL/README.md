# STM32 与 X-CUBE-STL 资料

更新日期：2026-11-20

## 本地归档目录

| 目录 | 内容 |
| --- | --- |
| `ST_X-CUBE-STL资料使用说明.html` | ST 官方 SIL/X-CUBE-STL 资料是什么、做 SIL 认证时如何使用、当前 CUBE 工程如何落地 |
| `01_ST官方PDF/` | ST 官方 STM32F4/STM32G0 安全手册、FMEA/FMEDA 和 X-CUBE-STL 应用笔记 |
| `02_X-CUBE-STL-F4_V2.0.0包内文档/` | X-CUBE-STL-F4 V2.0.0 包内用户手册、安全手册、发布说明和许可证 |
| `99_ST官方原始包/` | X-CUBE-STL-F4 / G0 V2.0.0 原始 zip 和各自 Readme，本地保留；zip 受 `.gitignore` 的 `*.zip` 规则忽略 |

## 官方入口

| 资料 | 官方链接 | 本地状态 |
| --- | --- | --- |
| X-CUBE-STL 产品页 | [ST X-CUBE-STL](https://www.st.com/en/embedded-software/x-cube-stl.html) | 链接保留 |
| X-CUBE-STL data brief | [DB3595](https://www.st.com/resource/en/data_brief/x-cube-stl.pdf) | 本机直连 ST PDF 超时，未归档 |
| X-CUBE-STL 到其他安全标准映射 | [AN5698](https://www.st.com/resource/en/application_note/an5698-.pdf) | 已归档到 `01_ST官方PDF/` |
| STL 集成到时间关键应用 | [AN6179](https://www.st.com/resource/en/application_note/an6179-how-to-integrate-the-stl-firmware-into-a-time-critical-user-application-stmicroelectronics.pdf) | 2026-11-20已归档用户提供原件，25页；见下表 |
| STM32F4 Safety Manual | [UM1840](https://www.st.com/resource/en/user_manual/um1840-stm32f4-series-safety-manual-stmicroelectronics.pdf) | 已归档到 `01_ST官方PDF/`，X-CUBE-STL 包内 safety manual 已归档到 `02_X-CUBE-STL-F4_V2.0.0包内文档/` |
| STM32G0 Safety Manual | [UM2455](https://www.st.com/resource/en/user_manual/dm00529038.pdf) | 已归档 [Rev 4（2023-06-23），96页](01_ST官方PDF/um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf)；用于 DM4 的 STM32G071RBT6（LQFP64）安全分析参考 |
| STM32F4 参考手册 | [RM0090](https://www.st.com/resource/en/reference_manual/rm0090-stm32f4xx-reference-manual-stmicroelectronics.pdf) | 本机直连 ST PDF 超时，未归档 |
| Cortex-M4 编程手册 | [PM0214](https://www.st.com/resource/en/programming_manual/dm00046982-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf) | 本机直连 ST PDF 超时，未归档 |
| STM32 HAL/LL 驱动说明 | [UM1725](https://www.st.com/resource/en/user_manual/dm00105879-description-of-stm32-hal-drivers-stmicroelectronics.pdf) | 本机直连 ST PDF 超时，未归档 |
| STM32F427/437/429/439 勘误 | [ES0206](https://www.st.com/resource/en/errata_sheet/DM00068628-.pdf) | 本机直连 ST PDF 超时，未归档 |
| STM32F427/429 数据手册 | [STM32F427/429 datasheet](https://www.st.com/resource/en/datasheet/stm32f429be.pdf) | 本机直连 ST PDF 超时，未归档 |

## 已归档 ST 官方资料

| 文档 | 本地位置 | 用途 |
| --- | --- | --- |
| AN5698 | `01_ST官方PDF/AN5698 Adapting the X-CUBE-STL functional safety package for STM32 IEC 61508 compliant to other safety standards.pdf` | 参考 X-CUBE-STL 与其他安全标准的适配关系 |
| AN5321 | `01_ST官方PDF/Customizing FMEDA for STM32 - AN5321 rev3.pdf` | 参考 STM32 FMEDA 定制和系统级假设调整方法 |
| AN5141 | `01_ST官方PDF/FMEA for STM32F4 - AN5141.pdf` | 参考 STM32F4 FMEA 分析输入 |
| AN5140 | `01_ST官方PDF/FMEDA for STM32F4 - AN5140.pdf` | 参考 STM32F4 FMEDA 和安全指标分析输入 |
| AN5659 | `01_ST官方PDF/Safety self-test library Arm® Cortex®-M integration tips AN5659 rev1.pdf` | 参考 STL 在 Cortex-M 上的集成注意事项 |
| AN5829 | `01_ST官方PDF/Tool analysis for X-CUBE-STL functional safety support package AN5829 rev1.pdf` | 参考 X-CUBE-STL 工具分析和工具使用边界 |
| UM1840 | `01_ST官方PDF/um1840-stm32f4-series-safety-manual-stmicroelectronics.pdf` | 参考 STM32F4 Safety Manual 的使用假设和硬件安全约束 |
| UM2455 | [01_ST官方PDF/um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf](01_ST官方PDF/um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf) | STM32G0 安全机制、使用条件和分析边界；第2页列出 AN5204/AN5205，第80页说明目标型号 FMEDA 的获取方式 |
| AN5936 | `01_ST官方PDF/X-CUBE-STL advanced topics AN5936 rev2.pdf` | 参考 X-CUBE-STL 高级主题和集成补充说明 |
| X-CUBE-STL-F4 V2.0.0 包内资料 | `02_X-CUBE-STL-F4_V2.0.0包内文档/` | 参考 STL F4 用户手册、安全手册、勘误、发布说明和许可证 |

## 需向 ST 获取或申请的资料

| 资料 | 获取方式 | 用途 |
| --- | --- | --- |
| X-CUBE-STL Safety Manual 最新认证基线版本 | ST 产品页或 ST 支持渠道；本地已保留 F4 V2.0.0 包内文档 | 说明 STL 使用假设、集成约束、覆盖范围和限制 |
| FMEA/FMEDA 最新版和项目适用包 | ST 支持渠道，通常需要 NDA；本地已保留 STM32F4 参考资料 | 估算硬件失效率、诊断覆盖率、PFH/PFD 等安全指标 |
| DM4 主控G0快照适配 | AN5204 Rev2 / AN5205 Rev4已归档。RM0444中G071xx与G081xx共用DEV_ID 0x460及修订映射 | 采用G081RBT数据按AN5321作工程换算。工作温度及诊断验证输入见下方 FMEDA 工作簿 |
| Safety Analysis Report | ST 支持渠道，可能需要 NDA | 作为第三方安全库/芯片安全证据输入 |
| 认证证书及附件 | ST 产品页或认证机构页面 | 证明 X-CUBE-STL 的认证范围和限制条件 |

## 软件工程师重点关注

- 分别确认 CPU2 和 DM4 主控的型号、封装及系列，与 RM、datasheet、errata、Safety Manual 对应；DM4 的 STM32G071RBT6 查 UM2455 和 AN5204/AN5205，CPU2 的 STM32F4 资料按原入口查阅。
- 如果采用 X-CUBE-STL，必须把 STL 自检项、执行周期、运行时间、失败处理、错误上报和启动/运行阶段集成进软件需求和设计。
- ST Safety Manual 和 FMEDA 给出的假设不能自动成立，必须转成项目约束或验证项。
- 勘误表中的外设、时钟、Flash、复位、中断相关限制要进入设计评审和测试计划。
- 本次只归档文档和原始 zip，未把 334MB 的 `STM32CubeExpansion_STL_F4_V2.0.0` 解压源码树纳入仓库；如果后续要集成 STL，需要按工程构建范围单独评审和引入。

## 2026-11-20 ST来件入库与去重

本次11份PDF按SHA-256与现有库逐字节比对：新增5份，复用6份；新增G0 V2.0.0原始ZIP及包内Readme。原始来件不改写；同名不同版本/系列不按重复删除。

| 资料 | 唯一原件 | 页数 | 本次处理 / 用途 |
| --- | --- | ---: | --- |
| AN5204 | [FMEA for STM32G0 - AN5204.pdf](01_ST%E5%AE%98%E6%96%B9PDF/FMEA%20for%20STM32G0%20-%20AN5204.pdf) | 85 | 新增归档；G0失效模式及推荐措施；Rev2，2019-07 |
| AN5205 | [FMEDA for STM32G0 - AN5205 rev4.pdf](01_ST%E5%AE%98%E6%96%B9PDF/FMEDA%20for%20STM32G0%20-%20AN5205%20rev4.pdf) | 20 | 新增归档；G0量化快照；Rev4，2023-12 |
| AN5321 | [Customizing FMEDA for STM32 - AN5321 rev3.pdf](01_ST%E5%AE%98%E6%96%B9PDF/Customizing%20FMEDA%20for%20STM32%20-%20AN5321%20rev3.pdf) | 16 | 复用相同原件；跨STM32的FMEDA定制方法，F429/G071共用 |
| AN6179 | [AN6179 How to integrate the STL firmware into a time critical user application.pdf](01_ST%E5%AE%98%E6%96%B9PDF/AN6179%20How%20to%20integrate%20the%20STL%20firmware%20into%20a%20time%20critical%20user%20application.pdf) | 25 | 新增归档；中断屏蔽与时间关键集成，示例主要为CLASSB |
| AN5698 | [AN5698 Adapting the X-CUBE-STL functional safety package for STM32 IEC 61508 compliant to other safety standards.pdf](01_ST%E5%AE%98%E6%96%B9PDF/AN5698%20Adapting%20the%20X-CUBE-STL%20functional%20safety%20package%20for%20STM32%20IEC%2061508%20compliant%20to%20other%20safety%20standards.pdf) | 9 | 复用相同原件；跨标准适配方法，F429/G071共用 |
| AN5936 | [X-CUBE-STL advanced topics AN5936 rev2.pdf](01_ST%E5%AE%98%E6%96%B9PDF/X-CUBE-STL%20advanced%20topics%20AN5936%20rev2.pdf) | 23 | 复用相同原件；STL高级主题，F429/G071共用 |
| UM2455 | [um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf](01_ST%E5%AE%98%E6%96%B9PDF/um2455-stm32g0-series-safety-manual-stmicroelectronics.pdf) | 96 | 复用相同原件；G0安全手册；与本次(1)副本相同 |
| AN5829 | [Tool analysis for X-CUBE-STL functional safety support package AN5829 rev1.pdf](01_ST%E5%AE%98%E6%96%B9PDF/Tool%20analysis%20for%20X-CUBE-STL%20functional%20safety%20support%20package%20AN5829%20rev1.pdf) | 12 | 复用相同原件；工具分析，F429/G071共用 |
| AN5659 | [Safety self-test library Arm® Cortex®-M integration tips AN5659 rev1.pdf](01_ST%E5%AE%98%E6%96%B9PDF/Safety%20self-test%20library%20Arm%C2%AE%20Cortex%C2%AE-M%20integration%20tips%20AN5659%20rev1.pdf) | 23 | 复用相同原件；Cortex-M集成提示，F429/G071共用 |
| LAT1497 | [LAT1497 功能安全应用中，如何计算指定MCU的FMEDA数据_v0.1.pdf](01_ST%E5%AE%98%E6%96%B9PDF/LAT1497%20%E5%8A%9F%E8%83%BD%E5%AE%89%E5%85%A8%E5%BA%94%E7%94%A8%E4%B8%AD%EF%BC%8C%E5%A6%82%E4%BD%95%E8%AE%A1%E7%AE%97%E6%8C%87%E5%AE%9AMCU%E7%9A%84FMEDA%E6%95%B0%E6%8D%AE_v0.1.pdf) | 8 | 新增归档；指定MCU换算示例；G4示例数字不用于G071 |
| LAT1276 | [LAT1276 X-CUBE-STL库的Flash自检配置-v0.21.pdf](01_ST%E5%AE%98%E6%96%B9PDF/LAT1276%20X-CUBE-STL%E5%BA%93%E7%9A%84Flash%E8%87%AA%E6%A3%80%E9%85%8D%E7%BD%AE-v0.21.pdf) | 5 | 新增归档；Flash子集配置提示，不能代替实际G0配置验证 |

6份复用文件为AN5321、AN5698、AN5936、UM2455、AN5829、AN5659；其中通用应用笔记与F429分析共用，UM2455仍是G0专用手册。F4的AN5140/AN5141、UM1840、F4包内资料及原始ZIP继续保留。

| G0包内核查 | 结果 |
| --- | --- |
| 原始 ZIP 存于本机 `99_ST官方原始包/X-CUBE-STL-G0_v2.0.0.zip` | 文件 SHA-256 见归档清单 |
| [Readme原件](99_ST官方原始包/X-CUBE-STL-G0_V2.0.0_Readme.txt) | 从ZIP原样提取 |
| 安装程序MD5 | `e2e7b6c786a81fd9a72fcfc61c847ffd`，与Readme相符 |
| 执行状态 | 未执行安装程序；未据此认定已审阅包内安全手册/证书或已集成STL |

[来件与唯一原件对应、完整SHA-256和归档清单](ST资料归档清单_20261120.json)。ZIP受仓库既有忽略规则管理，本机库已保留。

## DM4主控分析成果

- [DM4传感器 FMEDA V1.23](../../07_北德SIL认证文件/历史文档/DM4传感器_FMEDA_V1.23.xlsx)，含计算过程、取值依据、诊断复核及具体原页截图。

G071的资源和工况分析以V6.02原理图、V6.32程序及工业储罐探头24 h/d情景为依据。主表U1的25 ℃工况永久25.361 FIT、瞬态369.049 FIT。

V1.23 的 ST 案例以适用的高度推荐诊断及响应成立为前提计算，封装采用99%参考DC。主表U1永久/瞬态DC 95.93%/95.34%，残余危险率18.214 FIT。板卡运行证据及整机输出验证另在项目记录中追溯。
