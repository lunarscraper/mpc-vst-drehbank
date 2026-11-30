#!/usr/bin/env python3
"""Draws the Drehbank's page backgrounds (plugins/Drehbank/assets/bg_*.png, 1280 x 628 = the MPC's tab area):
brushed silver like the old Freqrush panel, a darker band behind each row of four controls (one Q-Link group,
ui.json "qlinkGroups": "rows"), the row's title in the gap above it, the wordmark at the top right.
The controls come from the SDK's ui.json generator (SDK 1.1 tools/gen_ui.py: slots at x 23/343/663/983,
y 45/196/346/497, 278 x 107). Needs Pillow. Run from anywhere: python3 tools/make_backgrounds.py"""
import os
import random
from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "plugins", "Drehbank", "assets")
W, H = 1280, 628
ROW_Y = [45, 196, 346, 497]
SLOT_H = 107
FONT = os.path.join(HERE, "fonts", "TitilliumWeb-SemiBold.ttf")
PAGES = {
    "bg_filter.png": ["FILTER 1", "FILTER 2", "BANK", "PEGEL"],
    "bg_envlfo.png": ["HÜLLKURVE", "ADSR", "LFO", "LFO-ZIELE / VCA"],
    "bg_mod.png": ["FM / AM", "EINGANG / MIDI"],
    "bg_preset.png": ["SPEICHERPLATZ  -  PRESET wählen, LOAD lädt, SAVE speichert"],
}


def brushed():
    rnd = random.Random(7)
    img = Image.new("RGB", (W, H))
    px = img.load()
    for y in range(H):
        base = 214 - int(30 * y / H)                    # light at the top, a little darker below
        v = base + rnd.randint(-5, 5)                   # one brushed streak per line: small PNGs
        for x in range(W):
            px[x, y] = (v - 4, v - 1, v + 3)            # a cool silver
    return img.filter(ImageFilter.BoxBlur(1))


def page(titles):
    img = brushed()
    d = ImageDraw.Draw(img, "RGBA")
    font = ImageFont.truetype(FONT, 26)
    mark = ImageFont.truetype(FONT, 28)
    mark_w = d.textlength("DREHBANK", font=mark)
    for row, title in enumerate(titles):
        y = ROW_Y[row]
        d.rounded_rectangle((12, y - 6, W - 12, y + SLOT_H + 6), radius=14, fill=(40, 44, 50, 34), outline=(30, 33, 38, 140), width=2)
        d.text((24, y - 41), title, font=font, fill=(24, 27, 31))
        end = W - 24 - (mark_w + 18 if row == 0 else 0)   # the wordmark sits at the end of the first title line
        d.line((24 + d.textlength(title, font=font) + 14, y - 26, end, y - 26), fill=(30, 33, 38, 110), width=2)
    d.text((W - 24 - mark_w, 3), "DREHBANK", font=mark, fill=(47, 125, 225))
    return img


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for name, titles in PAGES.items():
        page(titles).save(os.path.join(OUT, name), optimize=True)
        print("wrote", name)
