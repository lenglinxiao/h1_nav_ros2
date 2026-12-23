# 小艺小艺 · 车外语音识别热词

## 一、唤醒短语

小艺小艺

## 二、车控指令语料（标准语料）

| 语料 | 用例编号 |
| --- | --- |
| 开启充电口盖 | Outside_Voice_Control_027、029 |
| 关闭充电口盖 | Outside_Voice_Control_028、030 |
| 开启前备箱/前舱盖 | Outside_Voice_Control_001、003 |
| 关闭前备箱/前舱盖 | Outside_Voice_Control_002、004 |
| 开启后备箱/尾门 | Outside_Voice_Control_005、007 |
| 关闭后备箱/尾门 | Outside_Voice_Control_006、008 |
| 开启主驾车门 | Outside_Voice_Control_009、013 |
| 开启副驾车门 | Outside_Voice_Control_010、014 |
| 开启左后车门 | Outside_Voice_Control_011、015 |
| 开启右后车门 | 待确认 |

## 三、热词上传

共 15 条热词，包含 1 条唤醒短语和 14 条车控指令。斜杠两侧的名称分别与动词组合，例如“开启前备箱”和“开启前舱盖”。

在 AIUI 的「语音识别配置 → 识别热词」上传 GBK 编码的 hot_words_xiaoyi.txt。编辑后请保留 GBK 编码，避免平台按 GBK 读取 UTF-8 文件时出现乱码。权重按示例统一设为 4.0。识别热词用于帮助转写，M2 硬件唤醒词需另行配置。

[下载热词 TXT](hot_words_xiaoyi.txt)

上传排查记录：原 UTF-8 文件被平台报错，已转为 GBK。经 Python 和 iconv 回读核对，模板首行和 15 条热词及权重均未改变。平台重新上传结果待确认。
