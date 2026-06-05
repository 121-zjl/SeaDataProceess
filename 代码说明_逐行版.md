# 船载雷达运动补偿检测代码说明

本文档说明 `MotionComp_NoUI_Code` 文件夹中各文件的作用。新版无 UI 流程的核心入口是 `Run_MotionComp_NoUI.m`，主处理函数是 `MotionComp_Batch_NoUI.m`。原工程已有的 DBF、脉压、MTD、点迹凝聚和识别函数保留原算法；新代码额外加入船速/heading/roll/pitch 运动补偿、CPI 时间递推、无 UI 图片可视化和多目标跟踪。

## 一、运行入口：Run_MotionComp_NoUI.m

第 1 行：脚本标题，说明这是无 UI 运动补偿检测执行文件。

第 2-3 行：中文注释，提醒先改“用户参数设置”再运行。

第 5 行：`clear` 清空 MATLAB 工作区，避免旧变量影响本次处理。

第 6 行：`clc` 清空命令行窗口，便于查看本次运行输出。

第 8 行：`thisDir = fileparts(mfilename('fullpath'))` 获取当前脚本所在文件夹。

第 9 行：`addpath(thisDir)` 把当前代码文件夹加入 MATLAB 搜索路径，使本文件夹内函数可被调用。

第 11 行：开始“用户参数设置”区域，通常只需要改这一段。

第 14 行：`datFolder` 指定 dat 数据所在目录。默认是当前代码文件夹的上一级，也就是原始数据目录。

第 18 行：`datPattern` 指定要处理的 dat 文件。`*.dat` 表示全部 dat；也可写成单个文件名。

第 25 行：`motionFile` 指定船速/航向/姿态文件路径。为空时按平台速度为 0 处理。船速文件时间列使用 `weekTime`，单位是“当天 0 点开始的毫秒”。若文件中含 `heading`，则用于静止杂波 Doppler 预测；若文件中含 `roll` 和 `pitch`，则用于修正目标方位、俯仰和波束 LOS。

第 29 行附近：时间对齐方式已经固定为毫秒对齐。程序会先把 dat 帧头中的原始 GPS 字符串倒序修正，例如 `00.806590` 修正为 `095608.00`，再按 `hhmmss.ms` 转成首帧 `referenceTime_ms`，然后用 `PRI` 递推每个 CPI 的雷达时间。由于当前雷达时间比真实船速数据时间慢 18 s，代码会再给雷达时间加 `18000 ms`，得到最终用于匹配的 CPI 时间；修正后的 CPI 毫秒时间与船速文件中的 `weekTime` 做最近时间匹配。

第 31 行附近：`radarTimeCorrection_ms = 18 * 1000` 是雷达时钟修正量，单位 ms。正负号规则是：雷达时间慢于真实时间时填正值，例如慢 18 s 填 `+18000`；雷达时间快于真实时间时填负值，例如快 18 s 填 `-18000`；没有时差时填 `0`。

第 35 行：`radarBoresightAzimuthDeg` 指定雷达安装偏角。若船速文件含 `heading`，这里表示雷达相对 `heading` 的固定偏角。

第 39 行：`dopplerSign` 指定 Doppler 偏移方向。若预测静止杂波位置与 RD 图相反，改为 `-1`。

第 41 行附近：`visualizationEnable` 控制是否保存可视化图片。开启后，每个 CPI 会输出两张独立图片：CFAR 后 RD 图、点迹距离-方位-速度图。点迹图横轴为距离，纵轴为方位角，颜色条为速度。

第 45 行附近：`maxCpiFigures` 控制最多保存多少个 CPI 的图片。调试时可设为 `2` 或 `5`，正式批处理可设为 `inf`。

第 48 行附近：`visualizationOutputDir` 指定图片输出目录。为空时，程序自动生成“输出 mat 文件名 + `_figures`”文件夹。

第 50 行附近：`trackingEnable` 控制是否执行多目标跟踪。跟踪输入是点迹凝聚后的 `Spot_Out_Struct`。

第 53 行附近：`trackingGateDistance_m` 和 `trackingGateVelocity_mps` 分别控制位置关联门限和径向速度辅助门限。漏关联较多时可以适当增大；误关联较多时应减小。

第 57 行附近：`trackingMinConfirmHits` 和 `trackingMaxMisses` 控制航迹确认和删除。当前默认 3 次命中确认，连续丢失超过 2 次删除。

第 43-45 行：设置 dat 帧头长度、GPS 时间偏移和 GPS 字符长度。当前按《64 通道存储数据格式》配置：帧头 512 字节，采集板 A 的 GPS 时间偏移 320 字节，长度 16，ASCII。

第 49-50 行：生成带时间戳的输出 mat 文件名，避免覆盖旧结果。

第 56 行：调用 `MotionComp_DefaultConfig()` 生成完整默认配置。

第 57-72 行：把用户设置写入 `config` 结构体，后续主程序只读取 `config`。

第 76-85 行：在命令行打印本次运行使用的路径、文件匹配式、船速文件和输出文件。

第 87 行：调用 `MotionComp_Batch_NoUI(config)` 执行完整检测流程。

第 90-101 行：运行完成后统计 CPI 数量、点迹总数、单 CPI 最大点迹数。

第 103-105 行：把 `Detect_Result`、`Debug`、`config` 放回 MATLAB 工作区，便于运行后直接查看。

## 二、默认配置：MotionComp_DefaultConfig.m

第 1 行：定义函数，输出 `config` 配置结构体。

第 4-8 行：给出调用示例。

第 14 行：`rootDir` 获取配置文件所在目录。

第 16-28 行：设置数据路径、文件匹配规则、输出文件、船速文件、距离段、是否保存调试信息等。

第 30-36 行：设置时间递推和可视化参数。`config.Time.UsePriBasedCpiTime = true` 表示 CPI 时间使用“首帧 GPS 时间 + CPI 起始帧偏移 * PRI”计算；`config.Time.RadarTimeCorrection_ms = 18000` 表示雷达时间比真实时间慢 18 s，因此匹配船速 `weekTime` 前把雷达时间整体加 18 s；`config.Visualization.Enable = true` 表示默认保存调试图片。每个 CPI 默认保存两张图片：`CfarFigureFile` 对应 CFAR 后 RD 检测图，`SpotFigureFile` 对应点迹距离-方位-速度图。

第 38 行附近：设置跟踪参数。`config.Tracking.Enable = true` 表示开启多目标跟踪；`MinConfirmHits` 和 `MinTrackLength` 控制确认航迹的最短命中次数；`GateDistance_m` 和 `GateVelocity_mps` 控制航迹与点迹的关联范围。

第 48 行附近：`config.Tracking.UseGroundVelocity = true` 表示优先用 `velocityGround` 做速度辅助关联；`IgnoreFalseAtr = true` 表示 ATR 标记为虚警的点不送入跟踪。

第 50 行附近：设置航迹图显示参数。`SaveFigure` 控制是否保存航迹图；`OutputDir` 控制航迹图保存目录，空字符串表示保存到输出 mat 同名的 `_figures` 文件夹。`PlotBackgroundDetections` 控制是否在总览图中用淡灰色显示所有输入点迹；`PlotShowLabels` 控制是否显示航迹编号；`PlotLabelMinTrackLength` 控制至少包含几个点的航迹才允许标号；`PlotMaxLabels` 控制总览图最多显示多少个编号；`PlotSaveSmallMultiples` 控制是否额外保存“按航迹分组小图”。

这些显示参数只影响图片，不改变跟踪结果本身。若图太乱，可以把 `PlotShowLabels` 改成 `false`，或者把 `PlotMaxLabels` 改小；若背景点影响观察，可以把 `PlotBackgroundDetections` 改成 `false`；若只想保留更稳定航迹，应调整 `MinConfirmHits` 和 `MinTrackLength`，这会改变最终确认航迹数量。

第 38-47 行：设置 dat 帧格式。当前直接按 Word 文档配置：帧头 512 字节，采集板 A 的 GPS 时间偏移 320 字节，长度 16，ASCII；采集板 A 的 GPS 秒内计数偏移 384 字节，长度 4，80 MHz 计数。

第 40-49 行：设置运动补偿参数。`heading + RadarBoresightAzimuthDeg + DBF波束角` 得到每个波束的基础方位；`EnableAttitudeCompensation = true` 表示启用 roll/pitch 姿态补偿；`RollSign` 和 `PitchSign` 是符号修正因子，若验证发现补偿方向相反，把对应项从 `1` 改为 `-1`。

第 51-59 行：设置改进 CFAR 参数，包括参考单元、保护单元、OS-CFAR 排序位置和静止杂波带屏蔽。

第 61-107 行：把原 GUI 中常用雷达参数搬到代码里，包括载频、PRI、采样率、帧长、距离段、积累帧数、CFAR 门限和点迹凝聚门限。

第 109-126 行：设置实时处理通道重排顺序 `Channel_seq`。

第 128-137 行：设置 DBF 系数对应的通道顺序 `Channel_seq_dbf`。

第 139 行：把 `Para` 放入 `config.Para`，供主处理函数使用。

## 三、主处理流程：MotionComp_Batch_NoUI.m

第 1 行：主函数入口，输入 `config`，输出检测结果 `Detect_Result` 和调试信息 `Debug`。

第 4-11 行：用注释列出完整处理流程。

第 13-17 行：若用户未传配置，则自动调用默认配置；若传入配置，则与默认配置合并，保证缺省项存在。

第 19-27 行：读取处理参数 `Para`，检查距离段和积累方式是否合法。当前无 UI 版本默认跑 MTD 流程。

第 29-34 行：加载 DBF 标定文件，例如 `DBF_coef.mat`、`DBF_angle_h.mat` 等。

第 35-36 行：根据高本振相位关系对 DBF 系数取共轭，并设置水平波束数。

第 37 行：生成脉冲压缩匹配滤波器系数。

第 39 行：读取船速/航向文件，推荐列名为 `weekTime, v_north, v_east, v_down, heading`。

第 40 行：列出待处理 dat 文件。

第 41-49 行：初始化检测结果结构体。

第 51-58 行：初始化调试结构、最大点迹数、距离起点、积累帧数和每次读取的脉冲块长度。

第 60-64 行：检查积累帧数是否能被分块长度整除。

第 70 行：开始逐个 dat 文件处理。

第 72 行：组成当前 dat 文件完整路径。

第 73 行：读取当前 dat 文件完整帧数。

第 80 行：读取每帧 GPS 时间表，生成 `gpsRawText`、`gpsTimeText`、`gpsTimeOfDay_ms` 和 `referenceTime_ms`。其中 `gpsRawText` 是帧头原始读取字符串，`gpsTimeText` 是倒序修正后的字符串，两个毫秒字段单位都是 ms。注意：这里的 `referenceTime_ms` 仍然是 dat 帧头给出的雷达时钟时间；最终用于匹配船速的 `Detect_Result.FrameTime_ms` 会在此基础上再加 `RadarTimeCorrection_ms`。

第 81 行附近：取当前 dat 文件第一个有效 `referenceTime_ms` 作为时间基准。因为实测帧头 GPS 字符串可能多帧重复，不能直接用每个 CPI 中心帧的重复时间。

第 82 行：按 `Acc_Frame_Num` 把 dat 文件切成多个 CPI。

第 87 行：开始逐 CPI 处理。

第 88-96 行：计算当前 CPI 的时间。默认先用公式 `首帧referenceTime_ms + (CPI起始帧号 - 首帧号) * PRI` 得到雷达 CPI 时间，所以相邻 CPI 时间差为 `Acc_Frame_Num * PRI`，例如 `1024 * 200 us = 204.8 ms`。随后函数会加上 `config.Time.RadarTimeCorrection_ms`，当前为 `+18000 ms`，得到最终用于船速匹配、运动补偿和跟踪记录的 `FrameTime_ms`。

第 97 行：调用 `MotionComp_MatchShipVelocity`，按最近时间差匹配船速和 `heading`。

第 99-112 行：分段读取 IQ 数据，完成通道重排、通道幅相校正、DBF 和脉冲压缩。

第 114 行：对一个 CPI 的脉压结果做 MTD，得到 RD 数据。

第 115-117 行：根据船速和 `heading` 预测每个波束的静止杂波 Doppler bin。

第 118-121 行：围绕预测 Doppler bin 进行静止杂波抑制，不再固定抑制中心零多普勒。

第 123-127 行：取预测静止杂波位置的能量，作为后续调试和门限参考。

第 129 行：把复数 RD 数据转成功率数据。

第 130-133 行：调用运动补偿版 OS-CFAR，参考窗避开静止杂波预测带。

第 139-141 行：调用比幅测角函数，输出每个检测点的方位角。

第 142-145 行：调用点迹凝聚函数，把 RD 检测点凝聚为目标点迹。

第 146 行：给点迹增加 `velocityGround`，即扣除平台静止杂波速度后的近似地固系径向速度。

第 148-154 行：若开启识别，则进行微多普勒虚假点消除、特征提取和 ATR。

第 158-166 行：把当前 CPI 的结果写入 `Detect_Result`，包括 `FrameTime_ms`、匹配到的运动信息、点迹凝聚结果和可视化图片路径。`FrameTime_ms` 是已经加过 `RadarTimeCorrection_ms` 的最终对齐时间；`RadarTimeCorrection_ms` 保存本次使用的雷达时钟修正量；`FigureFile` 为包含两张图路径的结构体，`CfarFigureFile` 和 `SpotFigureFile` 分别保存 CFAR 图和点迹图路径。

第 168-181 行：保存调试信息，包括匹配船速、heading、波束绝对方位、静止杂波 bin、CFAR 输出结构、CFAR 图、点迹凝聚结果和图片路径等。

第 183-187 行：打印当前 CPI 的处理进度。

第 190 行附近：所有 CPI 处理结束后，若 `config.Tracking.Enable = true`，调用 `MotionComp_TrackDetections` 做多目标跟踪，并把结果写入 `Track_Result` 和 `Detect_Result.Track_Result`。

第 200 行附近：保存输出 mat 文件，包含 `Detect_Result`、`Debug`、`Track_Result`、`TrackDebug` 和 `config`；开启可视化时打印图片输出文件夹。

第 210 行以后：主函数后面的 `local...` 是局部辅助函数，分别用于判断是否开启跟踪、CPI 时间基准提取、PRI 递推时间、雷达时钟修正、可视化图片保存、加载标定、生成匹配滤波器、列出 dat 文件、计算距离起点和合并配置结构体。其中 `localRadarTimeCorrectionMs` 读取 `config.Time.RadarTimeCorrection_ms`，当前返回 `18000 ms`；`localSaveCpiVisualization` 为每个 CPI 分别保存 CFAR 后 RD 图和点迹距离-方位-速度图；点迹图优先使用 `velocityGround` 作为颜色条速度，若没有该字段则使用原始 `velocity`。

## 四、dat 读取：MotionComp_ReadSegmentDat.m

第 1 行：函数入口，读取指定 dat 文件中从 `pulseStartID` 开始的 `pulseNum` 个脉冲。

第 4-6 行：说明每帧结构为“帧头 + IQ 数据”。

第 8-13 行：根据 `PRI`、`Fs`、通道数计算每帧 IQ 数据长度。

第 14 行：计算真实帧长度；若用户未指定，使用 `FrameHeaderBytes + IQ数据字节数`。

第 17-22 行：打开 dat 文件，打开失败则报错。

第 24-37 行：逐帧定位 IQ 数据起始位置，并读取 int16 格式的 I/Q 数据。

第 39-42 行：把一维 I/Q 交织数据重排为“通道 × 脉冲 × 距离采样点”的复数矩阵。

## 五、GPS 时间读取：MotionComp_ReadFrameGpsTime.m

第 1 行：函数入口，读取 dat 帧头中的 GPS ASCII 时间。

第 4-10 行：说明读取依据来自《64 通道存储数据格式》：帧头 512 字节，A 板 GPS 时间偏移 320 字节，A 板 GPS 秒内计数偏移 384 字节。

第 12-14 行：说明 `referenceTime_ms` 由倒序修正后的 GPS ASCII 解析得到，表示当天 0 点开始的毫秒数。

第 16-20 行：根据文件大小和帧长度计算完整帧数。

第 22-30 行：整理需要读取的帧号。

第 32-37 行：打开 dat 文件，打开失败则报错。

第 39-45 行：初始化输出数组，包括 GPS 字符串、GPS 日内秒、秒内计数和秒内计数换算值。

第 47-68 行：逐帧跳到文档给出的 GPS 时间偏移 320 字节，读取 16 字节 ASCII；原始值保存到 `gpsRawText`，倒序修正后的值保存到 `gpsTimeText`，再解析为当天 0 点开始的毫秒数；同时读取偏移 384 字节处的 4 字节秒内计数，作为调试参考。

第 70-76 行：使用修正后的 GPS ASCII 解析时间作为 `referenceTime_ms`。本函数只负责按帧头解析原始 GPS 时间；主处理流程默认只取首个有效 `referenceTime_ms` 作为基准，再按 PRI 递推每个 CPI 的时间。

第 78-83 行：输出时间表，供主程序提取首帧时间基准，并辅助检查帧头 GPS 是否重复。

第 97-113 行：`localNormalizeGpsText` 负责倒序修正 GPS 字符串，`localParseGpsAsciiMs` 把修正后的 `hhmmss.ms` 转换成当天 0 点开始的毫秒数。

第 116-128 行：`localUnwrapDay` 处理跨午夜导致的时间回绕。

## 六、船速、heading 和姿态读取：MotionComp_LoadShipVelocity.m

第 1 行：函数入口，读取船速/航向文件。

第 6-14 行：初始化输出结构体，默认认为没有有效船速。

第 16-25 行：若文件为空则返回；若文件不存在则报错。

第 27-35 行：根据扩展名读取 `.mat`、`.csv` 或 `.xlsx`。

第 37-41 行：查找时间、北向速度、东向速度、天向/下向速度、`heading`、`roll` 和 `pitch` 列。时间列推荐使用 `weekTime`，单位为当天 0 点开始的毫秒。当前真值文件中字段名为 `heading`、`pitch`、`roll`，代码会直接识别。

第 43-51 行：检查必要列，缺少 `v_down` 时自动补 0，缺少 `heading` 时按无航向处理，缺少 `roll/pitch` 时按 0 姿态角处理。

第 53-71 行：把数据转成列向量，去除无效值，按时间排序。`weekTime` 会作为毫秒值保存到 `motion.time_ms`，用于匹配主流程递推得到的 CPI 时间；`roll` 和 `pitch` 会保存到 `motion.roll` 和 `motion.pitch`，并用 `motion.hasRoll`、`motion.hasPitch` 标记是否来自真值文件。

第 73-89 行：`localExtractContainer` 从 mat 文件中取出表格或结构体。

第 90-109 行：`localGetColumn` 根据候选列名查找变量。

第 111-121 行：`localNameMatch` 忽略大小写和下划线，增强列名兼容性。

第 123-134 行：`localToMilliseconds` 把 datetime、duration 或数值时间转成毫秒。

## 七、最近时间匹配：MotionComp_MatchShipVelocity.m

第 1 行：函数入口，输入船速结构体和查询时间。

第 4-15 行：初始化匹配结果，默认速度、heading、roll 和 pitch 为 0。

第 17-19 行：如果没有有效船速数据，直接返回默认值。

第 21 行：计算船速时间序列中与当前 dat 时间差最小的位置。

第 22-36 行：取出匹配到的时间、时间差、速度、heading、roll 和 pitch。后续所有运动补偿、姿态补偿和跟踪都使用这一帧匹配出的 `motionNow`。

## 八、静止杂波 Doppler 预测：MotionComp_CalcStaticClutterBins.m

第 1 行：函数入口，输出每个波束的静止杂波 Doppler bin。

第 7-10 行：计算波长、PRI、Doppler 中心 bin 和波束数。

第 12-18 行：整理 DBF 水平波束角，保证长度与波束数一致。

第 20-25 行：如果当前船速匹配结果中有 heading，则使用该 heading。

第 26 行附近：先计算每个波束在雷达/船体坐标系下的基础方位 `azBodyRelDeg = RadarBoresightAzimuthDeg + DBF波束角`，再调用 `MotionComp_AttitudeCorrectAngles` 用当前 CPI 的 `roll/pitch` 修正到船体水平坐标系，得到 `azRelDeg` 和 `elDeg`。最后再加 `heading` 得到相对正北的绝对方位 `azDeg`。

第 27-32 行：根据姿态补偿后的方位和俯仰角构造每个波束的 LOS 单位向量。这样船体横滚和纵摇引起的波束指向变化会进入静止杂波 Doppler 预测。

第 33-35 行：把船速投影到 LOS，得到静止海面/岸线在雷达中的相对径向速度。

第 36-39 行：把径向速度换算成 Doppler 频率和 Doppler bin。

第 41-50 行：输出调试信息，包括平台 heading、roll、pitch、补偿前波束角、补偿后波束角、静止杂波速度和 Doppler bin。

## 九、静止杂波抑制：MotionComp_StaticClutterSuppress.m

第 1 行：函数入口，输入 RD 数据、静止杂波 bin 和抑制半宽。

第 8-13 行：初始化输出 RD 数据和静止杂波掩膜。

第 15-23 行：逐波束找到预测静止杂波带，并把该 Doppler 区间置零。

## 十、运动补偿 CFAR：MotionComp_CfarRangeDopplerOS.m

第 1-2 行：函数入口，输入 RD 功率图，输出 CFAR 判决、检测点结构、门限和噪声矩阵。

第 5-8 行：说明改进点：参考窗避开静止杂波带，抑制带内不输出点迹。

第 10-19 行：检查输入矩阵维度是否正确。

第 22-30 行：读取 CFAR 参数并初始化输出矩阵。

第 32-38 行：逐波束构造静止杂波掩膜。

第 40-51 行：逐距离单元估计背景噪声。

第 53-77 行：逐 Doppler 单元取左右参考窗，去掉保护单元和静止杂波带，计算 OS-CFAR 门限。

第 79-81 行：若当前单元超过门限，则标记为检测点。

第 85-103 行：汇总所有波束检测点，生成 `CFAR_Out_Struct`，供后续测角和点迹凝聚使用。

## 十一、姿态角补偿：MotionComp_AttitudeCorrectAngles.m 和 MotionComp_AttitudeCompensateSpots.m

`MotionComp_AttitudeCorrectAngles.m` 是通用测角补偿函数。它的输入是雷达/船体坐标系下的方位 `azBody_deg` 和俯仰 `elBody_deg`，以及当前 CPI 匹配出的 `motionNow.roll`、`motionNow.pitch`。输出是修正到船体水平坐标系后的方位 `azCorrected_deg` 和俯仰 `elCorrected_deg`。

补偿采用三维视线向量，不是简单把角度相加。代码先把测得的方位/俯仰转成右-前-上的单位向量：

`xBody = cos(el) * sin(az)`：右向分量，右侧为正。

`yBody = cos(el) * cos(az)`：前向分量，雷达正前方为正。

`zBody = sin(el)`：上向分量，向上为正。

然后按 pitch 和 roll 做旋转。默认约定为：`pitch` 船头上仰为正，`roll` 右舷下沉为正。若真值文件定义相反，通过 `config.MotionComp.PitchSign` 或 `config.MotionComp.RollSign` 改符号。

旋转后得到水平坐标系下的视线向量，再用：

`azCorrected = atan2d(xLevel, yLevel)` 得到补偿后方位角。

`elCorrected = atan2d(zLevel, hypot(xLevel, yLevel))` 得到补偿后俯仰角。

`MotionComp_AttitudeCompensateSpots.m` 是点迹结构体补偿函数。它在点迹凝聚之后、地固系速度附加之前执行。现有算法只有水平测角 `Spot_Out_Struct.angle`，该角度是雷达阵面相对角；补偿前代码会先加上 `RadarBoresightAzimuthDeg`，得到船体坐标中的原始方位 `angleBodyRaw`，再用 roll/pitch 修正。现有算法没有真实垂直测角字段，因此代码会把 `RadarBoresightElevationDeg + VerticalAngleDeg` 作为原始俯仰 `elevationRaw`；如果以后点迹结构中已有 `elevation` 或 `elevation_deg` 字段，则优先使用真实测得的俯仰。

补偿后点迹新增字段如下：

`angleRaw`：姿态补偿前的原始雷达方位角。

`angleBodyRaw`：加上雷达安装方位偏角后的原始船体坐标方位角，即 `angleRaw + RadarBoresightAzimuthDeg`。

`elevationRaw`：姿态补偿前的原始雷达俯仰角。

`angle`：姿态补偿后的水平坐标方位角。为了让后续 ATR、跟踪和画图直接使用校正角度，代码会用校正值覆盖原来的 `angle`。

`elevation`：姿态补偿后的俯仰角。

`angleCorrected` 和 `elevationCorrected`：与 `angle/elevation` 相同，保留这个字段是为了调试时能明确看到“这是校正后结果”。

`rollCompDeg` 和 `pitchCompDeg`：当前点迹使用的 roll/pitch 修正角，单位为度。

`attitudeCompensated`：逻辑标志，表示该点迹是否启用了有效的姿态补偿。

## 十二、地固系速度附加：MotionComp_AddGroundRelativeVelocity.m

第 1 行：函数入口，给点迹增加平台运动扣除后的速度字段。

第 7-12 行：若没有点迹，则输出默认 0。

第 14-21 行：整理波束角和每个波束的静止杂波速度。新版主流程传入的是经过 roll/pitch 修正后的 `staticInfo.beamAzimuthRelDeg`，因此 `staticClutterVelocity` 与补偿后的点迹方位角保持一致。

第 23-29 行：根据点迹角度插值得到该点迹所在方向的静止杂波速度。

第 31-33 行：保留原始速度 `velocity`，新增 `velocityGround = velocity - staticClutterVelocity`。

## 十三、多目标跟踪：MotionComp_TrackDetections.m

第 1 行：函数入口，输入 `Detect_Result` 和 `config`，输出 `Track_Result` 和 `TrackDebug`。

第 4-13 行：说明跟踪输入和算法步骤。跟踪不重新处理 IQ 数据，只使用已经凝聚好的点迹。

第 15-25 行：读取跟踪配置。若输入的是旧 mat 文件、其中没有 `config.Tracking`，函数会自动补上默认跟踪参数。

第 27-34 行：初始化活动航迹、已结束航迹、调试结构和下一个航迹编号。

第 36-42 行：逐 CPI 取出点迹，并把已有航迹预测到当前 CPI 时间。

第 43 行：调用 `localAssociateTracks` 做航迹-点迹关联。当前实现为距离门限、速度门限约束下的最近邻贪心关联，不依赖 MATLAB 跟踪工具箱。

第 45-58 行：对关联成功的航迹做 Kalman 更新，并记录本帧关联关系。

第 60-65 行：未关联到点迹的航迹记为一次丢失。

第 67-71 行：未被任何航迹使用的点迹会起始新航迹。

第 73-75 行：连续丢失次数超过 `MaxMisses` 的航迹从活动列表移到结束列表。

第 77-82 行：保存每个 CPI 的跟踪调试信息，包括本帧点迹、关联航迹编号、关联点迹编号和活动航迹编号。

第 85 行附近：汇总全部航迹，筛选确认航迹，并生成 `Track_Result.Summary` 和航迹图。`Track_Result.FigureFile` 保存主总览图路径；`Track_Result.FigureFiles.Overview` 也保存主总览图路径；`Track_Result.FigureFiles.SmallMultiples` 保存按航迹分组的小图路径。

第 97-143 行：定义空航迹、空点迹和从 `Spot_Out_Struct` 提取跟踪量测的辅助函数。量测包含 `range_km`、`angle_deg`、内部计算用的雷达局部坐标 `x_m/y_m`、速度和幅度。

第 145-173 行：把点迹的距离/方位转换到雷达局部直角坐标。`x_m = range * sind(angle)` 是相对雷达法线的左右偏移，`y_m = range * cosd(angle)` 是沿雷达法线的前向投影；这两个量只用于 Kalman 恒速模型内部计算，最终跟踪图已经改为距离-方位角显示。

第 175-193 行：用恒速模型预测航迹状态。状态向量为 `[x, y, vx, vy]`。

第 195-254 行：构造关联代价矩阵并做贪心关联。只有距离小于 `GateDistance_m` 且速度差小于 `GateVelocity_mps` 的点迹才允许关联。

第 256-276 行：新航迹起始。初始位置来自点迹 `x/y`，初始速度用径向速度沿方位角投影得到，是一个近似值。

第 278-296 行：Kalman 更新。量测矩阵只使用位置 `x/y`，速度由恒速模型和连续量测逐步估计。

第 298-334 行：记录漏检、航迹历史、删除过期航迹、筛选确认航迹。

第 336 行以后：保存航迹可视化结果。新版会保存两类图：`Track_Result.png` 是总览图，适合看全部确认航迹的大致分布；`Track_Result_ByTrack.png` 是分组图，把航迹按点数排序后拆到多个小坐标轴里，适合查看密集区域中每条航迹的细节。

`localSaveTrackFigure` 的主要变量含义如下：

`figureFile`：主总览图 `Track_Result.png` 的完整路径。旧代码只返回这一个路径，所以保留它兼容已有脚本。

`figureFiles`：结构体，保存多张图路径。`figureFiles.Overview` 是总览图路径，`figureFiles.SmallMultiples` 是分组图路径。

`cfg`：`config.Tracking` 的本地变量，里面包含跟踪门限和绘图开关，例如 `PlotShowLabels`、`PlotMaxLabels`、`PlotSaveSmallMultiples`。

`figureDir`：航迹图输出文件夹。若 `config.Tracking.OutputDir` 为空，则自动使用输出 mat 同名的 `_figures` 文件夹。

`smallMultiplesFile`：分航迹小图的完整保存路径，文件名为 `Track_Result_ByTrack.png`。

`fig`：MATLAB 图窗句柄。这里使用 `Visible='off'`，表示不弹出窗口，只在后台保存 PNG。

`detRange_km` 和 `detAngle_deg`：从 `TrackDebug` 中收集到的所有输入跟踪点迹，分别表示距离和方位角。它们在总览图中以淡灰色背景点显示，只用于参考点迹分布，不表示确认航迹。

`bg`：背景点迹散点图句柄。代码会通过 `localSetAlpha(bg, 0.22)` 降低透明度，使背景点不遮挡确认航迹。

`colors`：每条航迹对应的绘图颜色。`localTrackColors` 会根据航迹数量生成颜色，航迹多时使用 HSV 色环，尽量让相邻航迹颜色不同。

`allVelocity`：所有确认航迹历史点中的速度集合，用于设置速度颜色条的范围。若全部速度无效，则退化为 0，避免 colorbar 报错。

`labelIdx`：需要在总览图中标注编号的航迹索引。不是所有航迹都标注，避免标签混叠。它由 `localSelectLabelTrackIdx` 根据 `PlotLabelMinTrackLength`、`PlotMaxLabels` 和航迹点数筛选。

循环变量 `k`：当前绘制第 k 条确认航迹。`tracks(k)` 是第 k 条航迹结构体，`tracks(k).history` 保存这条航迹所有历史量测。

`h`：当前航迹的历史结构体。常用字段包括 `h.range_km`、`h.angle_deg`、`h.velocity_mps`、`h.time_ms`、`h.cpiIndex` 和 `h.detectionIndex`。

`plot(h.range_km, h.angle_deg, '-')`：画当前航迹的连线。横轴是距离，纵轴是方位角，这样和检测点迹图保持一致。

`velocityColor`：当前航迹每个历史点的速度值。散点颜色由它决定，因此颜色条显示的是速度，单位为 `m/s`。

`scatter(h.range_km, h.angle_deg, ..., velocityColor)`：画当前航迹的历史点。点的位置表示距离和方位，点颜色表示速度。

`plot(h.range_km(1), h.angle_deg(1), 'o')`：画航迹起点。起点使用空心圆，便于判断航迹从哪里开始。

`plot(h.range_km(end), h.angle_deg(end), 's')`：画航迹终点。终点使用实心方块，便于判断航迹最后到哪里。

`text(..., sprintf(' T%d', tracks(k).id))`：给部分航迹标注编号。`tracks(k).id` 是航迹编号，不一定连续，因为中间有些航迹可能未确认或被删除。

`cb = colorbar`：创建速度颜色条。`cb.Label.String = '速度 / (m/s)'` 指明颜色对应的是径向速度。

`set(gca, 'CLim', ...)`：设置速度颜色映射范围，使不同航迹点的速度颜色有可比性。

`localSetTrackAxis(tracks)`：根据确认航迹本身的距离和方位范围自动设置坐标轴。这样总览图不会被远处背景点拉大，密集航迹区域会更清楚。

`localExportFigure(fig, figureFile)`：保存主总览图。优先使用 `exportgraphics`，如果 MATLAB 版本不支持，则退回 `saveas`。

`localSaveTrackSmallMultiples(tracks, smallMultiplesFile)`：保存分航迹小图。该图会把确认航迹按点数从多到少排序，最多显示前 24 条，每条航迹独占一个小坐标轴。

`localGetCfg(cfg, fieldName, defaultValue)`：读取配置字段的辅助函数。如果 `cfg` 中没有某个绘图参数，就使用默认值，保证旧 mat 文件也能重新画图。

`localTrackColors(trackNum)`：生成航迹颜色。航迹少时用 `lines`，航迹多时用 `hsv`，避免 46 条航迹全部颜色太接近。

`localSetAlpha(handleObj, alphaValue)`：设置散点透明度。主要用于背景点，使其变淡。

`localSelectLabelTrackIdx(tracks, cfg)`：筛选哪些航迹显示编号。`trackLen` 表示每条航迹包含的历史点数；`candidateIdx` 是点数达到 `PlotLabelMinTrackLength` 的航迹；最后最多取 `PlotMaxLabels` 条。

`localCollectTrackRangeAngle(tracks)`：收集所有确认航迹的距离和方位，用于自动确定总览图坐标范围。

`localSaveTrackSmallMultiples` 中的 `panelNum` 表示分组图最多显示的航迹数，当前最多 24 条；`colNum` 和 `rowNum` 控制小图排布；`tiledlayout` 创建网格布局；每个 `nexttile` 对应一条航迹。

`localSetSingleTrackAxis(h)`：给单条航迹的小图设置局部坐标范围。它只根据当前航迹自己的 `range_km` 和 `angle_deg` 设置坐标轴，所以密集在一起的航迹拆开后能看得更清楚。

## 十四、保留的原算法依赖文件

`NB_DBF_64_16.m`：对 64 通道阵元数据做 DBF，输出 16 个水平波束数据。

`PC.m`：对 DBF 后的回波做脉冲压缩。

`MTD_Simple.m`：对一个 CPI 的脉压数据沿脉冲维做 FFT，形成 RD 平面。

`AzimuthEsti_Func_hecha_cosd_multi_target_amp_select.m`：根据多波束幅度关系估计目标方位角。

`Spot_Func_Simple.m`：把 CFAR 输出的 RD 检测点进行距离、多普勒和角度凝聚，形成点迹。

`Doppler_spectrum_cancel_MTD.m`：合并同一目标附近的微多普勒点，减少重复点迹。

`Feature_Extraction_new.m`：从点迹 Doppler 谱中提取极值点数、谱宽等特征。

`ATR.m`：根据幅度、速度、距离和角度关系做简单假目标/目标类别标记。

`DBF_coef.mat`、`DBF_angle_h.mat`、`DBF_angle_v.mat`、`slope_ratio_h.mat`、`cross_angle_h.mat`：DBF 和比幅测角所需标定文件。

## 十五、常用调试字段

`Debug(k).motion`：第 k 个 CPI 匹配到的船速、heading 和时间差。

`Debug(k).radarTimeCorrection_ms`：第 k 个 CPI 使用的雷达时钟修正量，当前为 `18000 ms`。正值表示雷达时间慢，需要加到雷达时间上再匹配真实船速时间。

`Detect_Result.RadarTimeCorrection_ms`：本次处理统一使用的雷达时钟修正量，当前为 `18000 ms`。

`Debug(k).platformHeadingDeg`：实际参与计算的平台 heading。

`Debug(k).beamAzimuthDeg`：16 个波束的绝对方位角。

`Debug(k).beamElevationDeg`：16 个波束经过 roll/pitch 修正后的俯仰角。

`Debug(k).attitudeInfo`：当前 CPI 点迹姿态补偿信息，包含 `rollRawDeg`、`pitchRawDeg`、`rollUsedDeg`、`pitchUsedDeg`、`hasRoll` 和 `hasPitch`。

`Debug(k).clutterBins`：根据船速和 heading 预测的静止杂波 Doppler bin。

`Debug(k).staticVelocityByBeam_mps`：每个波束预测的静止杂波径向速度。

`Debug(k).sumMat`：CFAR 后多个波束叠加的 RD 检测图。

`Debug(k).cfarOut`：CFAR 输出的检测点结构，包含 RD 检测点坐标和各波束幅度。

`Debug(k).spotOut`：点迹凝聚后的结构，包含 `range`、`velocity`、`angle`、`elevation`、`amp`、`velocityGround` 等字段。其中 `angle/elevation` 已经是 roll/pitch 姿态补偿后的角度。

`Debug(k).figureFile`：该 CPI 对应的可视化图片路径结构体，含 `CfarFile` 和 `SpotFile` 两个字段。

`Detect_Result.FigureFile{k}`：第 k 个 CPI 的可视化图片路径结构体，含 `CfarFile` 和 `SpotFile` 两个字段。

`Detect_Result.CfarFigureFile{k}`：第 k 个 CPI 的 CFAR 后 RD 检测图路径。

`Detect_Result.SpotFigureFile{k}`：第 k 个 CPI 的点迹距离-方位-速度图路径。

`Detect_Result.Spot_Out_Struct{k}.velocity`：原始雷达径向速度。

`Detect_Result.Spot_Out_Struct{k}.velocityGround`：扣除静止杂波速度后的近似地固系径向速度。

`Detect_Result.Spot_Out_Struct{k}.angleRaw`：姿态补偿前的原始雷达方位角。

`Detect_Result.Spot_Out_Struct{k}.angleBodyRaw`：加上安装偏角后的原始船体坐标方位角。

`Detect_Result.Spot_Out_Struct{k}.elevationRaw`：姿态补偿前的原始雷达俯仰角。当前没有垂直测角时，它等于 `RadarBoresightElevationDeg + VerticalAngleDeg`。

`Detect_Result.Spot_Out_Struct{k}.angle`：姿态补偿后的水平坐标方位角，后续跟踪和检测点图默认使用这个字段。

`Detect_Result.Spot_Out_Struct{k}.elevation`：姿态补偿后的俯仰角。

`Detect_Result.Spot_Out_Struct{k}.rollCompDeg` 和 `pitchCompDeg`：当前 CPI 用于角度补偿的横滚和纵摇角。

`Track_Result.Tracks`：确认航迹数组。每条航迹包含 `id`、`state`、`hits`、`misses`、`confirmed` 和 `history`。

`Track_Result.AllTracks`：所有起始过的航迹，包括未确认航迹，便于调试门限。

`Track_Result.Summary.ConfirmedTrackNum`：确认航迹数量。

`Track_Result.FigureFile`：航迹总览 PNG 文件路径。该字段为了兼容旧代码保留，当前等同于 `Track_Result.FigureFiles.Overview`。

`Track_Result.FigureFiles.Overview`：新版航迹总览图路径，文件名通常为 `Track_Result.png`。图中横轴为距离，纵轴为方位角，灰色淡点为输入跟踪的全部点迹，彩色线和点为确认航迹，颜色条为速度。

`Track_Result.FigureFiles.SmallMultiples`：新版分航迹小图路径，文件名通常为 `Track_Result_ByTrack.png`。该图把确认航迹按点数排序后分到多个小图中，适合查看总览图中混叠严重的区域。

`Track_Result.Tracks(k).id`：第 k 条确认航迹的编号。编号来自跟踪过程中创建航迹的顺序，可能不连续。

`Track_Result.Tracks(k).state`：第 k 条航迹最后一次 Kalman 状态，格式为 `[x_m; y_m; vx_mps; vy_mps]`。其中 `x_m/y_m` 是内部局部直角坐标，不是最终画图坐标。

`Track_Result.Tracks(k).hits`：该航迹累计成功关联到点迹的次数。数值越大，说明航迹持续时间越长或更稳定。

`Track_Result.Tracks(k).misses`：该航迹当前连续漏检次数。超过 `MaxMisses` 后会从活动航迹中删除。

`Track_Result.Tracks(k).history.range_km`：该航迹每次关联到点迹时的距离，单位 km，是航迹图横轴数据。

`Track_Result.Tracks(k).history.angle_deg`：该航迹每次关联到点迹时的方位角，单位度，是航迹图纵轴数据。

`Track_Result.Tracks(k).history.elevation_deg`：该航迹每个历史点对应的姿态补偿后俯仰角，单位度。当前跟踪图没有画俯仰，但该字段可用于后续三维图或俯仰随时间分析。

`Track_Result.Tracks(k).history.velocity_mps`：该航迹每个历史点的速度，优先来自 `velocityGround`。航迹图中的颜色条就是根据这个字段绘制。

`Track_Result.Tracks(k).history.time_ms`：该航迹每个历史点对应的 CPI 时间，单位 ms，用于判断航迹先后顺序。

`Track_Result.Tracks(k).history.cpiIndex`：该历史点来自第几个 CPI，便于回查对应的检测图。

`TrackDebug(k).detections`：第 k 个 CPI 输入跟踪的点迹量测。

`TrackDebug(k).pairTrackIds`：第 k 个 CPI 中成功关联的航迹编号。

`TrackDebug(k).pairDetectionIndices`：第 k 个 CPI 中成功关联的点迹编号。
