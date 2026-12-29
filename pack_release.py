from pathlib import Path
import json, zipfile, hashlib
root=Path(__file__).resolve().parent
reports=root/'reports'
read=lambda p:json.loads(p.read_text(encoding='utf-8'))
short=read(reports/'adapter-2026-12-29T11-48-15-591Z'/'summary.json')
old=read(reports/'adapter-2026-12-29T11-42-33-627Z'/'summary.json')
external=read(reports/'adapter-2026-12-29T11-42-37-138Z'/'summary.json')
final=read(reports/'adapter-2026-12-29T11-50-59-015Z'/'summary.json')
rec=read(reports/'python_recognition.json')
ui=read(reports/'ui_smoke.json')
test=read(reports/'test_report.json')
diag=reports/ui['diagnosticZip']
with zipfile.ZipFile(diag) as z:
 assert z.testzip() is None
 evidence=z.namelist()
lines=['# 本机验收与限制', '', '测试日期：2026-12-29。Windows 本地项目，Python 3.10.13 + NumPy 1.26.4 + OpenCV 4.10.0 + Node/Edge。全部为合成样本及仿真，非实车验证。','',
'## 真实 Python 闭环（相机像素与相对传感器入，轮速指令出）','',
'场景 | 通过 | 结束原因 | 仿真秒 | 环通过计数 | 横偏 RMS cm | 十字/电磁门 | 首个诊断',
'---|---|---|---:|---|---:|---|---']
rows=[r for r in old['scenes'] if r['scenario']!='full']+[r for r in short['scenes'] if r['scenario']=='obstacle']+final['scenes']
if not any(r['scenario']=='complex' for r in final['scenes']):rows += [r for r in short['scenes'] if r['scenario']=='complex']
for r in rows:lines.append(f"{r['scenario']} | {'通过' if r['success'] else '未通过'} | {r['stop']} | {r['t']:.2f} | {r['rings']} | {r['rmsCm']:.2f} | {r['crossOk']}/{r['gatePass']} | {(r.get('firstFailure') or {}).get('reason','无')}")
lines+=['','左/右环、左右两个八字顺序各为1次确定性场景的功能验证，不是统计通过率。首个诊断即使功能通过也可能存在（过程评估窗的几何标签有局限）。同一场景还须测试不同初始偏差、速度、真实噪声。基础/复杂双圈尚未完赛；基础长程出界，红砖发生实际接触诊断。60秒短测基础2/6环次数、复杂3/10。不能拿参考回放来补算法结果。','',
'## 识别分类：独立 Python HTTP 固定标注样本，逐帧状态复位','',
'样本集 | 正确/总量 | 负例误报 | 端到端平均/P95延迟 ms','---|---:|---:|---:']
for r in rec['profiles']:lines.append(f"{r['profile']} | {r['correct']}/{r['n']} ({r['accuracy']:.2%}) | {r['ringOrCrossFalsePositives']}/{r['negativeTotal']} | {r['httpMeanMs']:.2f}/{r['httpP95Ms']:.2f}")
lines += ['','三个样本集共213帧，正例每个元素9帧，负例35帧/组。生成规则与类别标签固定，不代表实际赛道准确率；样本相似，部分检测窗难度较小。错误图与混淆矩阵见 reports/python_recognition.json 和 recognition-fixtures。重测：启动桥后 node simulator/recognition_batch.js。','',
'## 失败诊断与可换算法','',
f"独立 simulator/examples/row_demo.py：直线通过（RMS {external['scenes'][0]['rmsCm']:.2f}cm）；左环0/1（到达终点不算通过）。浏览器实际 Python 开始单步；独立插件在 F27/0.867s 漏识别左单环，前帧F26，诊断9帧，暂停定位/导出实际原始帧成功：{ui['diagnosticZip']}，ZIP CRC 全通过（{len(evidence)}项）。",
'','## 几何、动力学、电磁、自检','',
f"JS仿真自检 {test['passed']} PASS / {test['failed']} FAIL，另外明确报告样例完整赛道与红砖未通过。完整几何参考74.8797m，3环各2次、4直穿十字、3斑马线；复杂109.4428m，5环各2次、9直穿十字、3斑马线，参考路径无非法断口/锥外越界。这是独立几何参考，不是闭环完赛。",
'同组轮速命令，低摩擦(.25/.20)较高摩擦(.90/.72)模拟打滑0.117→1.800s、制停距离0.537→0.648m；低摩擦加3N负压模拟打滑回落0.117s，法向力约4.12→7.12N。均是模型验证，未实测。电磁有限环150kHz在左右偏差±.25m场景通过；离场、丢包、饱和、反向场线二义性另自检。','',
'## 下一步','',
'平台和可替换的共享算法工程已经交付；不是完成比赛的最终可烧录程序。根据真实相机/控制板标定以及比赛现场素材，继续改善连续环进出、红砖回避、断口返库、复杂赛道与抗扰，再做实车适配。TRAVEO 需要C/C++移植；未烧录或发控制指令。']
(reports/'ACCEPTANCE.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
files=[]
for p in root.iterdir():
 if p.is_file() and p.suffix.lower() in {'.js','.py','.md','.html','.css','.cmd','.txt'}:files.append(p)
for folder in ['algorithm','board','simulator','.vscode']:
 files.extend(p for p in (root/folder).rglob('*') if p.is_file() and p.suffix.lower() in {'.py','.json','.h','.c','.md','.txt','.cmake','.js','.css','.html'})
for name in ['ACCEPTANCE.md','test_report.json','python_recognition.json','ui_smoke.json','preview-complex.png','preview-eight-python.png','preview-failure.png',ui['diagnosticZip']]:
 files.append(reports/name)
for folder in ['adapter-2026-12-29T11-42-33-627Z','adapter-2026-12-29T11-42-37-138Z','adapter-2026-12-29T11-48-15-591Z','adapter-2026-12-29T11-50-59-015Z','recognition-fixtures']:
 files.extend(p for p in (reports/folder).rglob('*') if p.is_file() and p.suffix.lower() in {'.json','.ppm','.pgm'})
out=root.parent/'QJ27_Algorithm_Simulation_v1.zip'
with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for p in sorted(set(files)):z.write(p,'QJ27_Algorithm_Simulation/'+p.relative_to(root).as_posix())
with zipfile.ZipFile(out) as z:
 assert z.testzip() is None
 print('ZIP',str(out),'files',len(z.namelist()),'bytes',out.stat().st_size,'sha256',hashlib.sha256(out.read_bytes()).hexdigest())
print('diagnostic export CRC OK',len(evidence))
print('long path status',[(x['scenario'],x['stop'],x['t']) for x in final['scenes']])
