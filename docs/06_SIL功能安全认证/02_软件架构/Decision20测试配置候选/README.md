# Decision 20 受控测试配置候选

本目录保存 Decision 20 的六份受控测试配置候选。每份 JSON 与一个 `evidence_id` 一一对应，定义受控输入、执行步骤、通过判据和必须留存的证据实物。

| `evidence_id` | 文件 |
| --- | --- |
| `A0-async-provenance` | `A0-async-provenance.test-configuration.json` |
| `A0-build-capture` | `A0-build-capture.test-configuration.json` |
| `A0-cubemx-regeneration` | `A0-cubemx-regeneration.test-configuration.json` |
| `A0-ordinary-golden-trace` | `A0-ordinary-golden-trace.test-configuration.json` |
| `A0-startup-uart` | `A0-startup-uart.test-configuration.json` |
| `A0-storage-zero-impact` | `A0-storage-zero-impact.test-configuration.json` |

六份配置当前均为 `unapproved_candidate_open_inputs`，文件内逐项列出必须补齐并批准的精确输入。候选包记录的 SHA-256 只标识当前待审文件的原始 UTF-8 无 BOM 字节，不是正式 `test_configuration_hash`，也不表示测试已经执行或通过。只有开放输入全部关闭且责任人明确批准文件内容及其精确 SHA-256 后，才允许把同一哈希复制到 schema v2 Decision 20 正式绑定；批准前 `open_not_approved`、`blocked_not_satisfied` 和 `production_admitted=0` 保持不变。
