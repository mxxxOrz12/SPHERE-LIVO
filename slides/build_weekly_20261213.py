#!/usr/bin/env python3
"""Build the weekly group-meeting deck from the merged deck's template."""
import copy
import sys
from pptx import Presentation
from pptx.util import Emu, Inches, Pt
from pptx.oxml.ns import qn
from lxml import etree

SRC, OUT = sys.argv[1], sys.argv[2]
A = 'http://schemas.openxmlformats.org/drawingml/2006/main'
INK, BLUE, RED = '111111', '1F5AA6', 'B3261E'
NBSP = ' '

prs = Presentation(SRC)
rule_xml = copy.deepcopy([s for s in prs.slides[0].shapes if s.name == 'Shape 0'][0]._element)
title_xml = copy.deepcopy([s for s in prs.slides[0].shapes if s.name == 'Text 1'][0]._element)
layout = prs.slides[0].slide_layout

# Drop every existing slide (and its relationship) so only the new ones remain.
sldIdLst = prs.slides._sldIdLst
for sldId in list(sldIdLst):
    prs.part.drop_rel(sldId.get(qn('r:id')))
    sldIdLst.remove(sldId)


def run_xml(text, size=20, bold=False, color=INK):
    r = etree.SubElement(etree.Element('dummy'), qn('a:r'))
    rpr = etree.SubElement(r, qn('a:rPr'), lang='zh-CN', sz=str(size * 100), dirty='0')
    if bold:
        rpr.set('b', '1')
    fill = etree.SubElement(rpr, qn('a:solidFill'))
    etree.SubElement(fill, qn('a:srgbClr'), val=color)
    for tag, cs in (('a:latin', '0'), ('a:ea', '-122'), ('a:cs', '-120')):
        etree.SubElement(rpr, qn(tag), typeface='Noto Sans SC', pitchFamily='34', charset=cs)
    t = etree.SubElement(r, qn('a:t'))
    t.text = text
    return r


def para(text, level=0, bullet=True, size=20, bold=False, color=INK, before=0, align='l', line=30):
    p = etree.Element(qn('a:p'))
    attrs = {'algn': align}
    if bullet:
        attrs.update(marL=str(250190 + 254000 * level), indent='-250190')
        if level:
            attrs['lvl'] = str(level)
    else:
        attrs.update(marL='0', indent='0')
    ppr = etree.SubElement(p, qn('a:pPr'), **attrs)
    ln = etree.SubElement(ppr, qn('a:lnSpc'))
    etree.SubElement(ln, qn('a:spcPts'), val=str(line * 100))
    if before:
        sb = etree.SubElement(ppr, qn('a:spcBef'))
        etree.SubElement(sb, qn('a:spcPts'), val=str(before * 100))
    if bullet:
        etree.SubElement(ppr, qn('a:buSzPct'), val='100000')
        etree.SubElement(ppr, qn('a:buChar'), char='•' if level == 0 else '◦')
    else:
        etree.SubElement(ppr, qn('a:buNone'))
    pieces = text if isinstance(text, list) else [(text, color)]
    for piece, col in pieces:
        p.append(run_xml(piece, size, bold, col))
    end = etree.SubElement(p, qn('a:endParaRPr'), lang='zh-CN', sz=str(size * 100), dirty='0')
    return p


def textbox(slide, x, y, w, h, paras, anchor='t'):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    body = tb._element.find(qn('p:txBody'))
    for child in list(body):
        body.remove(child)
    bp = etree.SubElement(body, qn('a:bodyPr'), wrap='square', lIns='0', tIns='0', rIns='0', bIns='0',
                          rtlCol='0', anchor=anchor)
    etree.SubElement(bp, qn('a:noAutofit'))
    etree.SubElement(body, qn('a:lstStyle'))
    for p in paras:
        body.append(p)
    return tb


def cell_border(tcpr, tag, color='BCBCBC'):
    ln = etree.SubElement(tcpr, qn(tag), w='12700', cap='flat', cmpd='sng', algn='ctr')
    f = etree.SubElement(ln, qn('a:solidFill'))
    etree.SubElement(f, qn('a:srgbClr'), val=color)
    etree.SubElement(ln, qn('a:prstDash'), val='solid')


def table(slide, x, y, widths, row_h, rows, colors=None, align=None):
    """rows[0] is the header. colors[(r, c)] overrides the text colour of a cell."""
    colors = colors or {}
    nrows, ncols = len(rows), len(widths)
    gf = slide.shapes.add_table(nrows, ncols, Inches(x), Inches(y), Inches(sum(widths)),
                                Inches(sum(row_h) if isinstance(row_h, list) else row_h * nrows))
    tbl = gf._element.find('.//' + qn('a:tbl'))
    tblPr = tbl.find(qn('a:tblPr'))
    for k in list(tblPr.attrib):
        del tblPr.attrib[k]
    for child in list(tblPr):
        tblPr.remove(child)
    for i, gc in enumerate(tbl.find(qn('a:tblGrid'))):
        gc.set('w', str(Inches(widths[i])))
    for r, tr in enumerate(tbl.findall(qn('a:tr'))):
        tr.set('h', str(Inches(row_h[r] if isinstance(row_h, list) else row_h)))
        for c, tc in enumerate(tr.findall(qn('a:tc'))):
            for child in list(tc):
                tc.remove(child)
            body = etree.SubElement(tc, qn('a:txBody'))
            etree.SubElement(body, qn('a:bodyPr'))
            etree.SubElement(body, qn('a:lstStyle'))
            al = (align[c] if align else 'l')
            body.append(para(rows[r][c], bullet=False, bold=(r == 0), line=24, align=al,
                             color=colors.get((r, c), INK)))
            tcpr = etree.SubElement(tc, qn('a:tcPr'), marL='91440', marR='91440', marT='45720',
                                    marB='45720', anchor='ctr')
            for tag in ('a:lnL', 'a:lnR', 'a:lnT', 'a:lnB'):
                cell_border(tcpr, tag)
            if r == 0:
                f = etree.SubElement(tcpr, qn('a:solidFill'))
                etree.SubElement(f, qn('a:srgbClr'), val='ECECEC')
    return gf


def new_slide(title, notes=None):
    s = prs.slides.add_slide(layout)
    for ph in list(s.placeholders):
        ph._element.getparent().remove(ph._element)
    tree = s.shapes._spTree
    tree.append(copy.deepcopy(rule_xml))
    t = copy.deepcopy(title_xml)
    t.find('.//' + qn('a:t')).text = title
    tree.append(t)
    # unique shape ids
    for i, el in enumerate(tree.iter(qn('p:cNvPr')), start=2):
        el.set('id', str(i))
    if notes:
        ns = s.notes_slide
        if ns.notes_text_frame is None:
            P = 'http://schemas.openxmlformats.org/presentationml/2006/main'
            from pptx.oxml import parse_xml
            sp = parse_xml(
                f'<p:sp xmlns:p="{P}" xmlns:a="{A}"><p:nvSpPr><p:cNvPr id="3" name="Notes"/>'
                '<p:cNvSpPr><a:spLocks noGrp="1"/></p:cNvSpPr><p:nvPr><p:ph type="body" idx="1"/></p:nvPr>'
                '</p:nvSpPr><p:spPr><a:xfrm><a:off x="685800" y="4572000"/><a:ext cx="5486400" cy="4114800"/>'
                '</a:xfrm></p:spPr><p:txBody><a:bodyPr/><a:lstStyle/><a:p/></p:txBody></p:sp>')
            ns.shapes._spTree.append(sp)
        ns.notes_text_frame.text = notes
    return s


def renumber(slide):
    for i, el in enumerate(slide.shapes._spTree.iter(qn('p:cNvPr')), start=2):
        el.set('id', str(i))


def signed(v):
    """Signed value with colour: blue when the error decreases, red when it grows (|v| >= 1)."""
    s = f'{v:+.1f}'.replace('-', '−')
    if abs(v) < 1.0:
        return s, INK
    return s, (BLUE if v < 0 else RED)


# ---------------------------------------------------------------- slide 1
s = new_slide('1. Oxford Spires 实验与只修正位姿结论',
              '回放速率：原始分辨率计算量大，0.5× 时处理跟不上回放（积压从 0.2 s 增至 7.9 s，内存随之上涨），'
              '改为 0.2× 后正常。三档使用相同速率。\n'
              '资源：视觉更新耗时 P50 约 24 ms、P95 约 33 ms；峰值内存 2.78 GiB。\n'
              'Hilti 难序列的只修正位姿结果见上次汇报（原始分辨率，每组 2 个种子）。')
textbox(s, 0.67, 1.3, 12.36, 0.9, [
    para('设置：observatory-quarter-01、keble-college-02，原始分辨率 1440×1080', bullet=False),
    para(f'0.2× 回放，每组 2 个种子，单位{NBSP}mm', bullet=False),
])
rows = [['序列', '指标', '仅 LIO', '默认方法', '只修正位姿'],
        ['observatory-quarter-01', 'ATE', '152.5', '159.2 ± 1.1', '182.5 ± 11.9'],
        ['observatory-quarter-01', '1 s RPE', '6.2', '6.4 ± 0.4', '6.3 ± 0.1'],
        ['keble-college-02', 'ATE', '58.8', '60.7 ± 3.6', '60.4 ± 4.5'],
        ['keble-college-02', '1 s RPE', '5.1', '4.9', '4.9']]
table(s, 0.67, 2.25, [3.5, 1.7, 2.0, 2.55, 2.55], 0.55, rows, align=['l', 'l', 'r', 'r', 'r'])
textbox(s, 0.67, 5.2, 12.36, 1.8, [
    para('只修正位姿在 Oxford 上 4 组中 3 组误差增大，ATE 平均增大 11.5 mm，主要来自 observatory-quarter-01'),
    para('Hilti 难序列上 8 组中 4 组改善、4 组误差增大；两个数据集上均无稳定改善', before=10),
    para('保留开关，默认关闭，不再增加实验', before=10),
])
renumber(s)

# ---------------------------------------------------------------- slide 2
s = new_slide('2. 视觉作用分析（SPHERE-LIVO 与 Omni-LIVO）',
              '视觉贡献按每条序列 4 个相位均值计算；纯 LIO 是确定性的，各跑 1 次。'
              '数据来自 v2 对比批次（半分辨率）。exp04/05/06/16 用稠密真值的 ATE，其余用稀疏真值的位置 RMSE。\n'
              '表中略去 exp04（SPHERE −0.1，Omni −0.2）和 exp05（−0.2，−0.3），两者均为 LiDAR 主导的施工区序列。'
              '颜色只标绝对值不小于 1 mm 的差值。')
textbox(s, 0.67, 1.3, 12.36, 0.9, [
    para('设置：Hilti 九条序列，半分辨率，每档 4 个种子', bullet=False),
    para(f'视觉贡献 = 加视觉 − 同程序纯 LIO，单位{NBSP}mm，负值表示误差减小', bullet=False),
])
contrib = [('exp06', 'ATE', -6.9, -4.2),
           ('exp07', 'RMSE', -0.1, 0.5), ('exp09', 'RMSE', -35.7, -13.0), ('exp10', 'RMSE', -2.5, -2.5),
           ('exp15', 'RMSE', -24.2, -16.5), ('exp16', 'ATE', 11.8, 67.9), ('exp21', 'RMSE', 4.7, 0.8),
           ('8 条稀疏均值', 'RMSE', -7.4, -4.0), ('4 条稠密均值', 'ATE', 1.1, 15.8)]
rows = [['序列', '指标', 'SPHERE', 'Omni-LIVO']]
colors = {}
for i, (seq, m, a, b) in enumerate(contrib, start=1):
    ta, ca = signed(a)
    tb_, cb = signed(b)
    rows.append([seq, m, ta, tb_])
    colors[(i, 2)] = ca
    colors[(i, 3)] = cb
table(s, 0.67, 2.2, [2.2, 1.2, 1.55, 1.75], 0.44, rows, colors, align=['l', 'l', 'r', 'r'])
textbox(s, 7.75, 2.3, 5.28, 4.9, [
    para('两种方法的改善都集中在 exp06、exp09、exp15'),
    para('exp16 上两者误差都增大', before=14),
    para(f'长走廊 exp07 上两者均不到 1{NBSP}mm，Hilti 中没有 LiDAR 退化序列', before=14),
    para(f'原始分辨率下，SPHERE 在三条稀疏序列上平均减小 12.1{NBSP}mm，Oxford 上 ATE 平均增大 4.3{NBSP}mm',
         before=14),
    para('视觉收益小在两种方法上一致，可能由 LiDAR 约束较强引起', before=14),
])
renumber(s)

# ---------------------------------------------------------------- slide 3
s = new_slide('3. M2DGR 数据准备',
              '相机话题与标定的对应：third = midleft（朝左），fourth = midright（朝右），fifth = backleft（朝后），'
              'sixth = backright（朝后，较模糊）。前向双目 454 对匹配，后向双目 17 对匹配。\n'
              '外参旋转微调残差：hall_02 较大，可能由玻璃窗引起；gate_03 为 1.7–3.1 px。\n'
              '补丁接受率：hall_02 Base 全部相机 97.99%–98.58%，third 两个相位为 98.38% 和 98.34%。\n'
              '覆盖判据对所有方法统一使用。')
textbox(s, 0.67, 1.3, 12.36, 0.9, [
    para('设置：hall_02、gate_03、walk_01；相机 left、third、fourth、fifth，覆盖 360°',
         bullet=False),
])
rows = [['内容', '方法', '结果'],
        ['相机话题与标定对应', '光流方向、前后双目视差', '前向视差 +30.2 px，后向 −9.0 px'],
        ['外参', '官方外参与旋转微调对比', '微调量达到 ±5° 边界，gate_03 误差增大；采用官方外参'],
        ['后向相机镜头模型', '畸变多项式单调性检查', '约 77° 处折返，入射角上限设为 75°'],
        ['相机时间偏差补偿', '逐相机统计时间偏差', f'中位数在 ±6{NBSP}ms 内，P95 为 17\u2060–\u206020{NBSP}ms；98.6% 图像组被处理'],
        ['各相机补丁接受率', '逐相机接受补丁数日志', 'third 相机 98.3%，与其他相机一致'],
        ['时序覆盖判据', '位姿间隔统计', f'最大间隔 ≤ 0.5{NBSP}s；大于 0.25{NBSP}s 的间隔超出 0.1{NBSP}s 部分累计 ≤ 时长 1%']]
table(s, 0.67, 1.95, [2.85, 3.35, 5.8], [0.5, 0.55, 0.72, 0.55, 0.72, 0.55, 0.72], rows)
textbox(s, 0.67, 6.8, 12.36, 0.45, [
    para('进度 13/30：hall_02 10/10，gate_03 3/10，walk_01 0/10', bullet=False),
])
renumber(s)

# ---------------------------------------------------------------- slide 4
s = new_slide('4. Omni-LIVO 内存问题',
              'WSL 已从 8 GB 扩到 12 GB 内存，交换空间 32 GB。gate_03 失败时进程占用 10.83 GiB，可用内存 176 MiB，'
              '交换空间仍有 27.3 GiB 未用。\n'
              'Omni-LIVO 的 capVisualMap 只在 map_sliding_en 为 true 时生效（max_visual_voxels 默认 10000）。\n'
              '重试前调整内核内存参数（swappiness、watermark_scale_factor、min_free_kbytes），并让驱动脚本在内存申请失败时重试。')
textbox(s, 0.67, 1.3, 6.6, 5.8, [
    para('Omni-LIVO 在 M2DGR 上内存持续增长'),
    para(f'hall_02 峰值 10.87{NBSP}GiB', level=1),
    para('gate_03 运行到 29.6% 时因内存不足退出', level=1),
    para('每个视觉特征保存一幅整图的引用；官方 Hilti 配置未开启地图滑窗，视觉地图不被裁剪', before=16),
    para('为保证公平，不修改 Omni-LIVO 的参数', before=16),
    para('调整系统内存参数后重试一次', level=1),
    para('仍失败则记为“12 GB 内存下无法完成”', level=1),
])
rows = [['方法与数据', '峰值内存'],
        ['Omni-LIVO，hall_02', f'10.87{NBSP}GiB'],
        ['Omni-LIVO，gate_03', '未完成'],
        ['SPHERE-LIVO，Oxford', f'2.78{NBSP}GiB'],
        ['SPHERE-LIVO，M2DGR', '[待补]']]
table(s, 7.55, 1.4, [3.75, 1.73], 0.62, rows, align=['l', 'r'])
textbox(s, 7.55, 4.85, 5.48, 2.2, [
    para('数据集不同，不能直接比较'),
    para('M2DGR 上的同口径内存对比待补', before=12),
])
renumber(s)

# ---------------------------------------------------------------- slide 5
s = new_slide('5. 数据采集平台')
textbox(s, 0.67, 1.3, 5.6, 5.8, [
    para('主控：树莓派 5，ROS1 Noetic'),
    para(f'LiDAR：Livox Avia，点云 10{NBSP}Hz，内置 IMU 200{NBSP}Hz', before=16),
    para(f'相机：海康 MV-CB013-A0UC-S，图像 10{NBSP}Hz', before=16),
    para('镜头：185° 鱼眼', before=16),
    para('已完成两类传感器接入，可在 RViz 中同时显示，并录制 ROS bag', before=16),
    para('镜头视场超过 180°，可用于验证宽视场鱼眼模型', before=16),
    para('相机与 LiDAR 尚未时间同步', before=16),
])
import os
pic = s.shapes.add_picture(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'platform_rviz.png'),
                           Inches(6.55), Inches(1.4), width=Inches(6.48))
pic.name = 'Platform RViz'
textbox(s, 6.55, 1.4 + pic.height / 914400 + 0.15, 6.48, 0.5, [
    para('RViz 中的 Avia 点云（左）与鱼眼图像（右）', bullet=False, align='ctr'),
])
renumber(s)

# ---------------------------------------------------------------- slide 6
s = new_slide('小结与下一步')
textbox(s, 0.67, 1.3, 5.95, 5.8, [
    para('本周', bullet=False, bold=True),
    para('只修正位姿在 Hilti 和 Oxford 上均无稳定改善，不作为默认', before=22),
    para('视觉收益小在 Omni-LIVO 上同样存在', before=22),
    para('M2DGR 相机对应、外参、时间补偿验证完成，实验完成 13/30', before=22),
    para('搭建树莓派 5 采集平台，可录制 LiDAR 和鱼眼图像', before=22),
])
textbox(s, 7.05, 1.3, 5.98, 5.8, [
    para('下一步', bullet=False, bold=True),
    para('完成 M2DGR 剩余 17 次运行，绘制大视场对比图', before=22),
    para('分析 exp15、exp16 后半程视觉匹配减少的原因', before=22),
    para('LiDAR 退化实验：Newer College 多相机 stairs 序列，或人为删减扫描线', before=22),
    para('采集平台：相机内参、相机与 LiDAR 外参标定，时间同步检查', before=22),
])
renumber(s)

prs.save(OUT)
print('saved', OUT, len(prs.slides), 'slides')
