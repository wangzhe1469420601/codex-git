# LF文本检查与子任务交接

2026-12-12。按主agent最终要求，仅处理本目录交付文本换行及生成脚本的显式LF写入。不再拟合、不重新分析数据、不复跑既有22项测试、无设备访问、无提交或推送。

## 已完成

- analyze_real_session.py的2个write_text、run_offline_validation.py的2个write_text及1个日志open均显式指定newline="\n"。
- 已将9个交付文本由CRLF转换为LF；逐文件核验只发生CRLF到LF的字节替换。全部4个JSON解析内容保持一致。
- 两个生成脚本只做AST与语法编译检查，未执行脚本；估计模块与测试源码字节保持不变。
- 本轮读到的19个外部来源/证据文件及坐标对照文件转换前后SHA256保持不变；未修改任何来源或其记录在诊断JSON中的哈希。

## 哈希语义

real-session-diagnostic.json中的estimator_and_existing_test_artifacts_unchanged记录的是实测分析运行当时的快照，仍原样保留。tests-final.txt本次只转换换行，当前字节SHA256因此改变；原字段不是LF转换后的当前文件指纹，不能再直接用于当前日志字节核验。转换前后映射如下，不表示测试重新运行。source_files、历史来源哈希、frame_metadata_hashes和全部数值/拒绝结果均未改写。

| 文件 | 原CRLF数 | 转换前SHA256 | 当前LF SHA256 |
| --- | ---: | --- | --- |
| historical-dev12-diagnostic.json | 240 | `874f3813038ba01b0f40d9eae5719cc2091f41677365d518198a9c93e9c36a8c` | `9d102ec5fce6209e585df2723e65112ed4d07d25adada709b616fb7b6b856987` |
| real-session-diagnostic.json | 3611 | `72a3d8b01d81c96a5085fcc5391f538baeab1bb1c254e6d03bcc73a63c650cc1` | `d2cc7d4cb01e9cfd064bf53770a427186e651475f1848010ad79c0347aa8f6d8` |
| real-session-diagnostic.md | 96 | `f4a88305a49adafe104d3f1ab95d15bc12483c0d16d8401c99645b2abbaf6b98` | `08b83b1a61ecc60833f37b111a090a2b9d78a9cdbb4b6c8b22a2124744d0abe7` |
| REPORT.md | 52 | `b4744398910d861d329550d3ebf96afc599555aa3891025e98b3bbc188158212` | `4392390258be2d84b229de6446001039a3ab77810fc69b61f687097f73d416af` |
| synthetic-results.json | 2806 | `6204a592bd27c2c3af4d70bc561e9e939420bd27443ded037d524ceb0ba8a9d9` | `13318ab1cff5f10029db07701e4ada54376f12552fbfc05c9e7158df23f3f7e4` |
| test-results.json | 13 | `4b79cab9bdbae71010fadac9166984143685f32ae08e7b0c774b9a9e01b868aa` | `51e87b8a3ca1f942c500ba30bba5926d990b77a5882e85d0e9fa4641da833872` |
| tests-final.txt | 27 | `59cbcf940eb54dd3e721f1aeb2738a0131889af9787d105197bb7ea904df9ea0` | `312f25b698c8019810d0ca529cc6608fd4173cc97071b543c458cbf0812555df` |
| tests-first-implementation.txt | 22 | `f9a70e34a8729f4ff01790bc00d7cbe289e950b6665878ff13c49e18d7ccc7a7` | `c6eea88d1366b8a6b0da9ca445b2e9bb613c7c753b0504f0146aafba7b267bb7` |
| tests-red.txt | 20 | `24caf15bbeb9cd7f342e30e090782e18523619e311adb8f4d58994772b045fac` | `d3b4db590d813bd2e25d7df2f5ca4ca1ce31869bb152192fcf6819057f1ef005` |

## 数学坐标对照与验收边界

只读引用上级field/frame-convention-comparison.json：手眼数学EE使用Rz(b)Ry(pitch)，angle_control预安装腕basis为前者右乘Rz(pi)，同一名义原点。文件记录4组ticks的数值检查，status=numerical_convention_verified_only，physical_equivalence_verified=false。该关系只解释坐标约定，不构成实机几何、安装、轴线、TCP或手眼标定通过。未重算这4组。

严格6对、底座固定轴训练/留出拒绝、腕轴不同上游分组的结论不变。刚性确认不足；T_base_cam/T_Wr_TCP仍为null，calibration_passed仍为false。最近点不是腕中心，沿轴物理原点仍不可辨识。

子任务交接完成。主报告为real-session-diagnostic.md，完整诊断为同名JSON；当前LF字节检查及历史日志哈希解释以本文件为补充。

## 主agent补充的CAD链条证据

主agent已完成官方CAD名义轴线提取及验证；本子任务仅只读核对 `../cad-arm-axis-constraints.json`，未重新提取CAD、拟合或分析实测数据。文件状态为 `nominal_cad_determined`，`physical_mapping_verified=false`。

8个官方舵盘半径9.6 mm的外圆柱提供4组共轴证据。名义链条分量为 upper_a=236.815132922 mm、upper_b=30.002399267 mm、fore_a=215.986170645 mm、fore_b≈0；与原参考值的差均小于0.005 mm。这补充了CAD几何依据，不构成程序关节零位、编码器正负方向或实机映射验收。

声明的运动平面为 C.Y=基座轴Y=-38.35975482068 mm。腕舵盘中面Wc相对腕轴与该平面的交点，沿C.Y偏移 **−1.165 mm**；必须保留，不能吞成0。它是CAD基准差，尚不是程序Wr的安装标定。根据主agent本轮补充，G相对Wc的名义C.Y偏移约+0.385 mm，因此G相对声明运动平面的名义偏移约 **−0.780 mm**；此G偏移说明来自主agent本轮交接，未冒称该轴约束JSON另含G安装测量。实际安装关系仍待校准。

CAD轴方向正负只是CAD约定，不直接等于编码器正负；沿轴物理原点须由指定基准确定。上述新证据不改变本子任务的严格6对、底座固定轴一致性拒绝、腕轴按上游姿态分组及未通过实机标定的结论。子任务至此收尾，后续整合由主agent负责。
