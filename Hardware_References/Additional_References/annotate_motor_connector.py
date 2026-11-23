from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


root = Path(r"D:\zhinengche")
board = Image.open(root / "tmp/pdfs/pcb3-detail-5.png").convert("RGB")
width = 1600
height = round(board.height * width / board.width)
board = board.resize((width, height), Image.Resampling.LANCZOS)
top = 140
canvas = Image.new("RGB", (width, top + height + 150), "white")
canvas.paste(board, (0, top))
draw = ImageDraw.Draw(canvas)
font_path = r"C:\Windows\Fonts\msyh.ttc"
title_font = ImageFont.truetype(font_path, 40)
font = ImageFont.truetype(font_path, 29)
bold = ImageFont.truetype(r"C:\Windows\Fonts\msyhbd.ttc", 30)
draw.text((55, 24), "电机输出电压测量：U12（motor）", font=title_font, fill="#111111")
draw.text((55, 85), "图中两圈对应接口的两个金属端子 / 焊点", font=font, fill="#333333")

cx = round(width * 0.345)
for frac, label, color in [(0.441, "红表笔", "#d82232"), (0.539, "黑表笔", "#111111")]:
    cy = top + round(height * frac)
    radius = 38
    draw.ellipse((cx - radius, cy - radius, cx + radius, cy + radius), outline=color, width=7)
    draw.rectangle((125, cy - 25, 325, cy + 26), fill="white")
    draw.text((150, cy - 22), label, font=bold, fill=color)
    draw.line((325, cy, cx - radius, cy), fill=color, width=5)
    draw.polygon([(cx - radius, cy), (cx - radius - 15, cy - 9), (cx - radius - 15, cy + 9)], fill=color)

y = top + height + 12
draw.text((55, y), "直流电压档；红线插 VΩ，黑线插 COM。", font=font, fill="#111111")
draw.text((55, y + 50), "保持电机连接，断电夹好表笔后再测试；勿让表笔短接两端。", font=font, fill="#111111")
canvas.save(root / "handoff/motor-connector-measurement.png")
