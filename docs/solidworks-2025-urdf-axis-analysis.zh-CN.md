# SolidWorks 2025 下的 SW2URDF 旋转轴与模型错位分析

审查基线为仓库 `882169e` 与本机导出日志对应的 `15f4949`。本次只分析代码和已有数据，未重新导出装配体。

## 先按症状定位

| 观察 | 最先查什么 | 如何区分 |
|---|---|---|
| 显式把所有独立关节设为零，某一级开始整条链翻转 | 旧版 `GetRPY`、该级 `joint/origin` | 在查看器显示 TF。比较第一个出错的父子坐标系，尤其检查相对 pitch 为 ±90° 的关节。若有 mimic 偏移，单独计入 |
| TF 正确，只有网格偏转或偏移 | STL 的导出坐标系、`visual/origin` 和 `collision/origin` | 将 STL 单独与对应连杆坐标系叠加，核对一个非对称特征点 |
| 零位正确，给正角度后转向反了 | 局部轴符号、参考轴端点顺序、关节正向约定 | 保持其余关节不动，只对目标关节施加一个限位内的小正角 |
| 运动时绕平行的另一根轴画大圆 | 关节原点偏离轴线 | 比较参考轴到关节原点的垂直距离。只改符号无法移动轴线 |
| 同一个装配体有时正常、有时无效 | 子文档的可见状态、组件实例、参照丢失、UI 更新顺序 | 对比两个输出中的 `origin`、`axis`、网格与导出日志 |

对单个旋转关节，运动部分为 `Rot(axis, q)`。在 q = 0 时任一有效轴的旋转都是单位矩阵。因此，零位已经翻转时，不应先对所有 axis 取反。

## 本机证据与版本差异

- 本机 SolidWorks 可执行文件及 Interop 版本均为 `33.0.0.5050`。核实了项目默认引用目录下的四个 DLL 和 `IComponent2.GetRemainingDOFs` 方法签名。签名存在不能保证各返回值的语义，也不能证明完整插件已通过 2025 兼容测试。
- 2025-12-18 的历史导出及 2026-02-05 的启动日志均记录 `1.6.0-1-g15f4949`、构建号 `1.6.7594.29634`。安装记录和 COM 注册信息吻合，但检查时注册的 CodeBase 文件不存在。历史版本可确认，当前能加载的 DLL 尚未确认。
- 历史日志中两次七关节导出共出现 14 条 `Creating joint ... failed`。在 [ExportHelperExtension.cs](../SW2URDF/URDFExport/ExportHelperExtension.cs#L348) 第 348–354、436、480 行，成功返回 true 却被当成 error 打出警告。这 14 条日志恰好走的是成功分支。两次都写到了 URDF 阶段。CSV 列缺失提示也不能直接证明轴方向错误。
- 这两次日志均未出现 `Fixing components for` 或 `R1:`，STL 坐标系名也不带组件后缀。对这两次记录，应优先排查相对姿态计算和手选参考轴。自动翻轴及组件内坐标系问题是其他导出路径的风险。日志指向的两个 URDF 文件已不在原位置，无法确认历史模型中哪个关节触发了问题。
- 仓库仍有维护。2025-05-05 的 `aed57c3` 修正了万向锁分支。比较 `15f4949` 和 `882169e`，`ExportHelperExtension.cs` 中自动翻轴、参考轴读回和局部化算法未改变。仅更新代码无法消除所有方向问题。

## 已复现的缺陷

### 1. 旧版在俯仰角 ±90° 时会写出错误姿态

[LocalizeJoint](../SW2URDF/URDFExport/ExportHelperExtension.cs#L607) 计算父子相对变换后调用 [MathOps.GetRPY](../SW2URDF/Utilities/MathOPS.cs#L156)。旧版在 `abs(R[2,0]) >= 1` 时令 yaw 为零，用 `acos(clamp(R[0,2]))` 求 roll。这个表达式丢失符号，也没有正确处理负俯仰。当前版本使用 `atan2(-R[1,2], R[1,1])`。

最小反例为 `R = Ry(-90°)`。旧版输出 (180°, −90°, 0°)，当前输出 (0°, −90°, 0°)。假设局部轴为 +Z，正确的父系轴为 −X，旧版变成 +X，且网格姿态同时翻转了 180°。这能同时解释“轴反了”和“零位模型翻转”。

从 Git 旧版本和工作区分别提取 C# 方法，仅将矩阵参数容器换成 `double[,]`，保留方法体，在内存中编译执行。每组 roll、yaw 从 −180° 到 165°，步长 15°。用 `Rz(yaw) Ry(pitch) Rx(roll)` 建矩阵并从输出角重建 R′，比较 `acos(clamp((trace(RᵀR′)−1)/2, −1, 1))`，误差大于 0.0001° 计失败。比较旋转矩阵能排除不同欧拉角表示同一姿态的情况。

| pitch | 样本 | 15f4949 失败 | 882169e 失败 |
|---:|---:|---:|---:|
| −90° | 576 | 552 | 0 |
| −89°、0°、89° | 1,728 | 0 | 0 |
| +90° | 576 | 264 | 0 |
| 合计 | 2,880 | 816 | 0 |

最大姿态误差分别为 180° 和约 0.00000121°。这是针对奇异姿态的定向测试，比例不代表真实装配体错误率。当前实现仍建议补充带浮点扰动、极接近 ±90° 的测试。已有用例见 [TestMathOps.cs](../SW2URDF/Test/TestMathOps.cs#L218)。

### 2. 参考轴选择失败可静默输出零轴

[GetRefAxis](../SW2URDF/URDFExport/ExportHelperExtension.cs#L1013) 以零向量开始，`SelectByID2` 返回 false 时直接返回零。端点重合时 `PNorm` 也保留零。[SolidWorks 2025 SelectByID2 文档](https://help.solidworks.com/2025/English/api/sldworksapi/SOLIDWORKS.Interop.sldworks~SOLIDWORKS.Interop.sldworks.iModelDocExtension~SelectByID2.html) 要求被调用文档打开且可见。插件直接对 `comp.GetModelDoc2()` 返回的组件文档调用选择，装配体可见时其零件未必单独可见。

用仓库 [Axis](../SW2URDF/URDF/Axis.cs)、[URDFElement](../SW2URDF/URDF/URDFElement.cs#L137)、[URDFAttribute](../SW2URDF/URDF/URDFAttribute.cs) 源码，替代日志和文本框依赖后，实测默认轴通过必填校验并写出 `<axis xyz="0 0 0" />`。选择失败的条件由源码推导，未模拟 SolidWorks 的实际选择过程。

修复时应按具体组件实例和配置解析特征，避免依赖窗口选择。对 revolute、continuous、prismatic 在读入及写出时检查三个有限数、非零长度并归一化。失败时报告关节、实例和参照名，阻止生成误导性的结果。

### 3. 自动生成轴会因微小扰动反转方向

[CheckReverseAxis](../SW2URDF/URDFExport/ExportHelperExtension.cs#L776) 在局部化及 1e−5 截断后，优先让第一个非零分量为正。[建草图](../SW2URDF/URDFExport/ExportHelperExtension.cs#L750) 据此交换两端，随后再次读取参考轴。用单位坐标系和源码中的判断分支实测如下。

| 输入局部方向 | 是否交换端点 |
|---|---|
| (0, 0, −1) | 是 |
| (−0.000009, 0, 1) | 否 |
| (−0.000011, 0, 1) | 是 |

两个几乎同向的向量会产生相反的草图端点顺序。[SolidWorks 端点示例](https://help.solidworks.com/2025/English/api/sldworksapi/Get_Info_on_Plane_Axis_Example_CPlusPlus_COM.htm) 给出起、终点的排列。插件按 **起点减终点** 读回，测试从 (0,0,0) 到 (0,0,1) 得到 −Z，交换后变成 +Z。自动建线时本身也按正端到负端构造，两个符号操作可能相抵。需在 SW 2025 验证建轴后的实际端点顺序。参考轴只确定几何直线，无法单独定义机器人编码器正向。

建议保存明确的关节正向，自动建轴后与目标方向在同一坐标系比较点积。若只改变正向定义且零位不变，应同步把 [lower, upper] 映射为 [−upper, −lower]，并核对 mimic、标定与控制器映射。不得全局交换减法顺序。

## 其余高优先级风险

以下为源码路径分析，尚未在 SolidWorks 2025 图形会话中逐项复现。表中 E 指 [ExportHelperExtension.cs](../SW2URDF/URDFExport/ExportHelperExtension.cs)，H 指 [ExportHelper.cs](../SW2URDF/URDFExport/ExportHelper.cs)。

| 位置 | 风险与建议 |
|---|---|
| E 902–960、998–1065 | 手选轴只读取方向，丢掉经过的点。若手选坐标系原点不在轴线上，旋转时连杆会偏摆。将轴点 p、单位向量 a、关节原点 o 转到装配体同一坐标系，检查距离 ‖(o−p)×a‖，超差时提示。沿轴平移原点不会改变这条轴线。 |
| E 925–960、314–319，H 428–464、608–611 | 关节计算使用组件变换，STL 却只把去掉组件后缀的坐标系名传给顶层文档，忽略设置及保存的布尔返回值。两个实例同名坐标系无法靠这个字符串区分。默认 visual 和 collision 位姿为零，若网格用错坐标系会直接错位。可在顶层生成唯一等价坐标系并回读验证，或对网格应用明确的逆变换。参见 [SW 2025 STL 坐标系说明](https://help.solidworks.com/2025/english/SolidWorks/sldworks/t_Creating_a_Coordinate_System.htm)。 |
| [AssemblyExportForm.Designer.cs](../SW2URDF/UI/AssemblyExportForm.Designer.cs#L1436) 1436–1451，[AssemblyExportForm.cs](../SW2URDF/UI/AssemblyExportForm.cs#L450) 450–464，[AssemblyExportFormExtension.cs](../SW2URDF/UI/AssemblyExportFormExtension.cs#L278) 278–297 | 最后编辑页只在换轴时重算轴。只改 Origin 下拉框会保留旧的数值，保存时把新名字与旧 origin、axis 一起写回。应统一重算本关节、子关节及网格相对位姿，或禁止在这个阶段单独替换坐标系。 |
| E 337–354、404–479、805–897 | 取第一个所选组件作为主组件。任一字段为自动就重新推断并先把类型设为 fixed，可能覆盖手选类型。调用方忽略推断返回值，以六个姿态量全零代替失败判据，合法的单位变换会被误拒，非零姿态下推断失败可能静默变 fixed。应分别管理手选项、自动项和推断状态。 |
| E 1151–1172、1370–1389 | 参照枚举只到一级组件。深层参照或未加载的文档可能被遗漏，找不到时自动切回推断。应区分未加载、已删除和明确选择自动生成，保留实例路径。 |
| E 810–897、1244–1353 | 固定父件和压缩限位配合缺少异常恢复保护。限位符号只依赖 `Flipped`，未和最终读回的轴、当前姿态零偏统一。应捕获初始状态，使用 finally 恢复，并对非对称限位做正负运动验证。 |
| E 184–198、565–586、298–311 | 自动基座在创建 `Origin_global` 之前已计算惯量，首次计算可能使用无效坐标系。新建基座默认绕 X 转 −90°，已有同名基座直接复用。应先解析基座，再算惯量。整机统一倾斜时先查基座约定。 |

## 判断轴是否真的反了

以 A 为装配体，P 为父连杆，J 为关节坐标系。对刚体变换，代码 `T_PJ = inverse(T_AP) T_AJ`、`a_J = R_AJᵀ a_A` 的基本方向正确。方向向量的齐次末位为 0，平移不参与。按 [ROS KDL 解析器](https://github.com/ros/kdl_parser/blob/ros2/kdl_parser/src/kdl_parser.cpp#L61-L76) 的做法，应先得到 `a_P = R_PJ a_J`，再沿父链累乘至基座。不要直接比较不同关节的局部 xyz。

离线解析仓库 4 个 URDF，共 10 个活动关节，轴长均为 1。[4_WHEELER](../examples/4_WHEELER/4_WHEELER_description/urdf/4_WHEELER_description.urdf) 右侧局部 +X、左侧局部 −X，换算到基座后四轮均为 −X。强制局部轴全正会破坏这个结果。[3_DOF_ARM](../examples/3_DOF_ARM/3_DOF_ARM_description/urdf/3_DOF_ARM_description.urdf) 在零位的三根基座轴依次为 −Z、+Y、−X。以上只验证文件内部计算，不能替代 CAD 正向对照。

## 建议的验证与修复顺序

1. 在装配体副本上确认实际加载的提交号。优先使用包含 `aed57c3` 的构建，重新计算关节运动学，避免复用旧 CSV 的 RPY。先保持同一组手选坐标系和轴，在新目录重导 STL 与 URDF。
2. 比较零位时每级的完整变换，定位首个偏离的关节。若 TF 正确，仅网格有偏差，单独检查 STL 局部坐标。先用顶层唯一命名的坐标系排除实例歧义。
3. 在仿真或查看器逐关节测试限位内的小角度。对于离轴标记点 x，其正向瞬时速度应与 `a × (x−o)` 同向。和 CAD 规定的正向对照后再决定是否翻转。滑动关节直接比较平移方向。
4. 优先补上无效轴阻断、手选坐标系与轴线一致性检查和 UI 刷新。随后处理方向持久化、限位、组件参照和异常恢复。回归用例覆盖负轴、临界微扰、同名多实例、嵌套装配、合法零位、父子坐标系各自旋转及非对称限位。

本次没有编译注册完整 COM 插件、启动 SolidWorks 或操作原装配体。真实故障需要对应装配体、实际导出的 URDF / STL 和正向定义才能最终归因。
