"""Makes esp32_time/datefont.h: the smooth-edged lettering of the date display.

Run:  python date_font.py    (after changing a size or the font)
Font: DejaVu Sans Condensed Bold (free licence). 4 bits per pixel = 16 levels, 0 = black.
"""
import os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = 'C:/Windows/Fonts/DejaVuSansCondensed-Bold.ttf'
NAMES = 'MONDAYTUESDAYWEDNESDAYTHURSDAYFRIDAYSATURDAYSUNDAY' \
        'JANUARYFEBRUARYMARCHAPRILMAYJUNEJULYAUGUSTSEPTEMBEROCTOBERNOVEMBERDECEMBER'
FONTS = [('NAME', 20, ''.join(sorted(set(NAMES)))),   # name, height of a capital in pixels, characters
         ('DAY', 88, '0123456789'),
         ('DAY2', 70, '0123456789'),                  # the day when the pattern lines are showing
         ('SMALL', 12, ' *-0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ')]   # the pattern lines; * is drawn as a middle dot

def sized(height):
    """The font size that makes a capital this many pixels high."""
    size = 5
    while True:
        f = ImageFont.truetype(FONT, size)
        b = f.getbbox('H', anchor='ls')
        if b[3] - b[1] >= height: return f
        size += 1

out = ['// Made by date/date_font.py - change the sizes there. DejaVu Sans Condensed Bold.',
       '#pragma once', '#include <Arduino.h>', '',
       '// One character: columns, pixels to the next one, first byte in the bitmap.',
       '// 4 bits per pixel, left pixel in the high half, every row starts on a new byte.',
       'struct Glyph { char c; uint8_t width; int8_t left; uint8_t advance; uint16_t start; };',
       'struct DateFont { const Glyph *glyphs; int count; const uint8_t *bits; int height; };', '']
for name, height, chars in FONTS:
    f = sized(height); data = []; glyphs = []; pad = 2     # rounded tops and bottoms stick out a little
    for char in chars:
        c = '\u00b7' if char == '*' else char
        x0, y0, x1, y1 = f.getbbox(c, anchor='ls')
        if c == ' ': x0 = x1 = 0                           # nothing to draw, only its advance
        up = max(0, y1 - pad) if c == 'J' else 0           # this font's J hangs below the line: lift it
        w = x1 - x0
        im = Image.new('L', (max(w, 1), height + 2 * pad), 0)
        ImageDraw.Draw(im).text((-x0, height + pad - up), c, fill=255, font=f, anchor='ls')
        if up: im.paste(0, (0, 0, w, pad))                 # ...and cut it to the height of the others
        glyphs.append(f"  {{ '{char}', {w}, {x0}, {round(f.getlength(c))}, {len(data)} }},")
        for y in range(im.height):
            row = [(im.getpixel((x, y)) + 8) // 17 for x in range(w)] + [0] * (w % 2)
            data += [row[i] << 4 | row[i + 1] for i in range(0, len(row), 2)]
    assert len(data) < 65536
    out += [f'const Glyph {name}_GLYPHS[] = {{'] + glyphs + ['};', f'const uint8_t {name}_BITS[] = {{']
    out += ['  ' + ','.join(map(str, data[i:i + 32])) + ',' for i in range(0, len(data), 32)]
    out += ['};', f'const DateFont {name}_FONT = {{ {name}_GLYPHS, {len(chars)}, {name}_BITS, {height + 2 * pad} }};', '']
    print(name, len(chars), 'characters,', len(data), 'bytes')
open(os.path.join(HERE, '..', 'esp32_time', 'datefont.h'), 'w', newline='\n').write('\n'.join(out))
