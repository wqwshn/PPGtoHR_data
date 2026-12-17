# 项目协作

- **配置上位机**：按 [Agent 环境配置指南](docs/Agent环境配置指南.md) 使用项目 `.venv`。环境配置阶段只做软件模拟验证。
- **固件与算法**：改动时同步 [在线心率算法实施文档](docs/在线心率算法实施文档.md)；编译、验收和烧录查 [固件版本手册](docs/固件烧录与版本使用手册.md)。`Drivers/` 仅在硬件集成需要时修改。
- **上位机、协议、串口与 Raw**：行为改动时同步 [上位机 UI 说明](docs/上位机UI说明文档.md)；采集操作查 [工作台手册](docs/统一工作台使用说明.md)，缺帧和录制查 [链路诊断](docs/protocol/raw_data_quality_detection.md)及 [CSV 格式](docs/acquisition/原始数据录制文件结构说明.md)。
- **验证**：协议布局、Raw 链路质量、串口、录制、实时心率或固件常量改动时同步回归测试。提交前在项目环境运行 `python -m pytest -q tests`。
- **代码**：C 内部函数用 `static`，宏用大写，模块接口用 `HR_`、`MIMU_` 等前缀。Python 沿用类型提示、dataclass、PyQt 信号与槽、f-string。中文文档、注释和脚本提示使用 UTF-8。
- **交付**：提交聚焦单一范围，采用 `feat:`、`fix:`、`docs:` 等前缀。PR 写明目的、关键文件、验证结果和关联 issue，UI 改动附截图或录屏。构建产物、录制、缓存和 IDE 配置留在本机。
