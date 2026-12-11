# RoArm-M2-S + Gripper-A 实机连接参考CAD与PDF

本交付按用户描述、现场连接照片，以及“两侧相同”的明确确认建模：拆除原末端夹持输出件，保留原末端舵机作腕部，用Gripper-A自带Theta双耳支架直接连接，两侧各四颗外围螺钉，合计八颗。基座及官方模型的桌边固定夹完整保留。没有操作实机或更改控制程序。

## 交付文件

- `RoArm-M2-S_Gripper-A_带基座总装.step`：完整参考装配，四个命名分组，毫米单位。
- `RoArm-M2-S_Gripper-A_末端连接详图.step`：前臂末段、腕部、舵盘、独立夹爪与八个螺钉头外观。
- `RoArm-M2-S_Gripper-A_实机连接参考装配图.pdf`：A3横向三页，总装轴测/侧视/俯视、安装孔位/分解关系、实机照片与CAD对应。
- 三页PNG图纸，以及总装和末端安装预览，方便直接查看。

STEP可由支持STEP装配的CAD软件打开；这是可继续测量和编辑几何的装配参考，不含原厂特征树或机械运动约束。源几何含舵机与电路板细节，因此总装文件较大，压缩包便于传递。

## 连接定义与检查

实际使用官方TYPE-1 WRIST结构，移除旧活动输出叉和它的八颗外围M3x4模型螺钉，保留末端固定架、舵机、两舵盘及中心紧固件。Gripper-A的双耳直接取代旧叉；没有叠加旧叉或臆造额外转接板。该清单针对官方腕部参考模型，不是让用户再拆已经安装好的实机。

Gripper-A源模型绕Z轴-90°变换到机械臂模型，双耳孔轴与腕部舵机轴同轴。为了匹配旧孔型与新耳孔，本图将舵盘按绕模型+Y轴45°显示；这是名义装配姿态，不是花键重装要求或编码器零位。CAD保存的夹爪开度也不是用户原HOME开度。

从官方CAD提取的接口尺寸：小孔直径3.2mm，中心孔直径10.8mm，孔分布圆直径14mm，相邻孔距约9.899mm，双耳内距38.02mm，耳板厚度1.5mm。八个外围孔型的轴线投影配准最大残差约0.0000202mm，这是CAD算术残差，不是制造或实机精度。

驱动侧承载面按CAD定位；另一侧名义间隙约0.77mm。用户确认双侧四螺钉布局，并未测量该间隙。不能把0.77mm当成已存在的实机间隙、指定垫片厚度或要求将耳板强行拉拢。八颗螺钉仅画头部参考外观，未虚构杆长、螺纹啮合或未见的内部紧固细节。

新增Gripper-A与附近保留件完成11对静态实体交叠检查，均未检出超过0.001mm³的重叠。舵盘转角后对附近保留件完成8对比较，没有新增重叠；源驱动齿轮与舵盘已有约1.84mm³内部重叠，名义转角后约1.23mm³，完整保留报告，未声称“整机所有组件无重叠”。未做全关节范围扫掠或带载验收。

## 原厂模型的已知问题

Gripper-A自带舵机的一个`XG-ZIJI_16`壳体在原厂STEP中已存在`BRepCheck_SubshapeNotInShape`。通用ShapeFix及重新组织壳体没有消除告警。本交付保留该原厂几何和尺寸，并在PDF和回读检查记录中明确标注，不能称所有实体均合法。该告警部件不属于此次安装耳板或连接孔；安装支架和新增螺钉头均通过相应检查。

预览网格另有六个面无法三角化，定位为原RoArm模型AL-BASE四面、两个名为SOLID的部件各一面；与上述夹爪舵机壳体告警不同。STEP保留其精确几何，没有为消除渲染提示而删面。PDF中使用渲染图表达装配，尺寸标注和进一步建模应以STEP及记录为准。

## 复现与验证

代码使用已有D盘OpenCascade、VTK、reportlab、Pillow、pypdf环境；无需本轮安装。主要入口：

```powershell
$cadPython = 'D:\arms\references\planning_project\outputs\gripper-build\.cad-env\Scripts\python.exe'
& $cadPython cad_common.py
& $cadPython inspect_interface.py
& $cadPython build_assembly.py
& $cadPython render_views.py
& $cadPython make_drawings.py --photo '<local user reference photo>'
& $cadPython verify_delivery.py
```

`assembly-verification.json`保存装配变换、孔型、移除实例及静态检查；`delivery-verification.json`记录最终STEP回读和PDF文本检查；`render-mesh-notes.json`记录源网格告警。PDF三页均渲染检查；最初直径符号字体缺字已改为中文“直径”，最终没有乱码、遮挡或截断。

参考照片和含照片的PDF仅保存在本地交付中；脚本与校验元数据使用现有Git仓库版本管理。大型STEP、渲染中间文件及照片不纳入代码仓库。

## 官方来源

- https://www.waveshare.net/wiki/RoArm-M2-S
- https://www.waveshare.net/wiki/Gripper-A
- https://www.waveshare.net/w/upload/e/eb/RoArm-M2-S_STEP.zip
- https://www.waveshare.net/w/upload/a/ab/Gripper-A_%E5%B8%A6%E9%9A%94%E7%A6%BB%E6%9F%B1.zip

源文件校验见`assembly-verification.json`。已下载原始资料位于`D:/codex/机械臂/官方CAD/微雪-RoArm-M2-Gripper-A-2026-12-11`。
