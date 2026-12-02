#!/usr/bin/env python3
"""Build the two contact sheets used in the B2-E report (Windows-side PIL)."""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parents[1]
VIZ = HERE / 'viz'
FONT = 'C:/Windows/Fonts/msyh.ttc'


def font(size):
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default()


CASES = {
    'sheet_success.png': [
        ('w250e_obs_a_m_west_1.png', '近景 1.9 m：3/3 检出，全部唯一分配（含 5.9 m 的 b_m_w3）'),
        ('w250e_obs_b_m_west.png', '观察位 B：近箱 + 远箱，检出框与货位 ROI 对齐'),
        ('w250e_obs_c_m_west.png', '观察位 C：c_m_w2 唯一分配；左侧棕色纸箱正确留 UNKNOWN'),
        ('w250e_oblique_a_m.png', '斜视 2.4 m：单箱唯一分配，斜视 ROI 仍包住检测框'),
        ('w250e_close_a_m.png', '近景特写：近箱全部分配，远箱按 7 m 门限处理'),
        ('w252_35f14b_obs_b_m_east.png', '合并缺陷修复：相邻 b_m_w1 / b_m_w3 两箱都检出并分配'),
    ],
    'sheet_failure.png': [
        ('w252_0822d8_obs_a_s_west.gt.png', '10.4 m 远距：检测存在但超出 7 m，保留 UNKNOWN（不再强分）'),
        ('w250e_obs_a_m_west_1.gt.png', '9.9 m 处 c_m_w2 未检出（FN）：远距小目标仍是主要漏检'),
        ('w252_35f14b_obs_c_m_west.gt.png', '空货位：棕色纸箱被当作 tote 候选（B2-C 的 carton 类 0 实例）'),
        ('w248_obs_a_m_east.png', '无位姿的 legacy 空场景：82 个棕色纸箱 FP 的来源'),
        ('w252_35f14b_obs_a_n_east.gt.png', 'a_n 排无 catalog 货位：3 个检测全部 UNKNOWN'),
        ('w252_35f14b_obs_b_m_east.gt.png', 'GT 对照：GT 只取投影框内蓝色连通域，检测含侧面，IoU 0.46 未达 0.5'),
    ],
}

for out_name, items in CASES.items():
    cols, rows = 3, 2
    cell_w, cell_h = 640, 360
    cap_h = 78
    sheet = Image.new('RGB', (cols * cell_w, rows * (cell_h + cap_h)), (18, 18, 18))
    draw = ImageDraw.Draw(sheet)
    f = font(19)
    for i, (fname, cap) in enumerate(items):
        x0, y0 = (i % cols) * cell_w, (i // cols) * (cell_h + cap_h)
        img = Image.open(VIZ / fname).convert('RGB').resize((cell_w, cell_h), Image.LANCZOS)
        sheet.paste(img, (x0, y0))
        draw.rectangle([x0, y0 + cell_h, x0 + cell_w, y0 + cell_h + cap_h], fill=(28, 28, 28))
        draw.text((x0 + 8, y0 + cell_h + 8), cap, font=f, fill=(235, 235, 235),
                  spacing=4)
    out = VIZ / out_name
    sheet.save(out)
    print('wrote', out, sheet.size)
