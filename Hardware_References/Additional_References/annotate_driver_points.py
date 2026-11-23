from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


root = Path(r"D:\zhinengche")
im = Image.open(root / "tmp/pdfs/pcb3-inspect-5.png").convert("RGB")
draw = ImageDraw.Draw(im)
font = ImageFont.truetype(r"C:\Windows\Fonts\arialbd.ttf", 32)

# Coordinates follow the PDF's component-side orientation.
points = [
    ((808, 1040, 1100, 1190), "A: U23", (820, 1195), "#d71920"),
    ((668, 848, 840, 1035), "B: C27", (640, 810), "#d71920"),
    ((884, 247, 1055, 443), "C: C28", (845, 200), "#d71920"),
    ((677, 524, 836, 819), "D: U12 MOTOR", (414, 478), "#005bb5"),
]
for box, label, pos, color in points:
    draw.rectangle(box, outline=color, width=6)
    bounds = draw.textbbox(pos, label, font=font)
    draw.rectangle((bounds[0] - 5, bounds[1] - 5, bounds[2] + 5, bounds[3] + 5), fill="white")
    draw.text(pos, label, fill=color, font=font)

output = root / "handoff/driver-voltage-testpoints.png"
im.save(output)
print(output)

detail = Image.open(root / "tmp/pdfs/pcb3-detail-5.png")
detail.crop((2230, 1040, 3280, 2050)).save(root / "tmp/pdfs/pcb3-driver-crop.png")

connector = Image.new("RGB", (700, 660), "white")
source = Image.open(root / "tmp/pdfs/pcb3-inspect-5.png")
connector.paste(source.crop((1250, 315, 1450, 620)).resize((400, 610)), (20, 20))
cd = ImageDraw.Draw(connector)
for index, y in enumerate((363, 400, 437, 474, 511, 548)):
    yy = 20 + (y - 315) * 2
    cd.line((180, yy, 435, yy), fill="#005bb5", width=3)
    cd.text((450, yy - 18), f"Point {6 - index}", font=font, fill="#005bb5")
connector.save(root / "handoff/driver-u14-measurement-order.png")

board4 = Image.open(root / "tmp/pdfs/pcb4-detail-4.png")
back4 = Image.open(root / "tmp/pdfs/pcb4-detail-5.png").transpose(Image.Transpose.FLIP_LEFT_RIGHT)
for tag, board in (("front", board4), ("back", back4)):
    board.crop((1300, 1650, 2550, 2920)).save(root / f"tmp/pdfs/pcb4-{tag}-link.png")
    board.crop((2070, 2350, 4290, 2960)).save(root / f"tmp/pdfs/pcb4-{tag}-bottom-header.png")
    board.crop((2040, 950, 4290, 1450)).save(root / f"tmp/pdfs/pcb4-{tag}-top-header.png")

detail.crop((2140, 700, 3350, 1660)).save(root / "tmp/pdfs/pcb3-control-top.png")
