"""Designs A-Z for one Clock of Clocks board (4 clocks wide, 6 high).

Each letter is an outline, like the digits: a path from clock to clock, and every
clock on it points its two hands at its neighbours. Unused clocks park at 225/225.
Run:  python letters.py   -> letters.png (preview), letters_esp32.txt (hand angles for
      esp32_time/shapes.h, which is what the clock uses) and letters_table.txt (the same
      for the two Mega sketches, only used if the ESP32's shapes aren't available)
Clocks are written "column row", e.g. 30 = top right. 0 = up, 90 = right.
"""
import math, os, re
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
PARK = (225, 225)

# Closed paths. "10-13" = every clock from 10 to 13 in a straight line (also diagonal).
PATHS = {
 'A': ["05-01 10-20 31-35 25-23 13-15", "11-21 22-12"],
 'B': ["00-20 31-34 25-05 04-01", "11-21 22-12", "13-23 24-14"],
 'C': ["01 10-30 31-11 12-14 24-34 35-15 04-02"],
 'D': ["00-20 31-34 25-05 04-01", "11-21 22-24 14-12"],
 'E': ["00-30 31-11 12-22 23-13 14-34 35-05 04-01"],
 'F': ["00-30 31-11 12-22 23-13 14-15 05-01"],
 'G': ["01 10-30 31-11 12-14 24 23-33 34-35 25-15 04-02"],
 'H': ["00-10 11-12 22-20 30-35 25-23 13-15 05-01"],
 'I': ["00-30 31-21 22-24 34-35 25-05 04-14 13-11 01"],
 'J': ["20-30 31-34 25-15 04-03 13-14 24-21"],
 'K': ["00-10 11-12 21-20 30-31 22-23 34-35 25-24 13-15 05-01"],
 'L': ["00-10 11-14 24-34 35-05 04-01"],
 'N': ["00-10 11 22-20 30-35 25-24 13-15 05-01"],
 'O': ["01 10-20 31-34 25-15 04-02", "11-21 22-24 14-12"],
 'P': ["00-20 31-32 23-13 14-15 05-01", "11-21 22-12"],
 'Q': ["01 10-20 31-34 25-15 04-02", "11-21 22-23 14-12"],
 'R': ["00-20 31-32 23 34-35 25-24 13-15 05-01", "11-21 22-12"],
 'S': ["30-10 01-02 13-23 24-04 05-25 34-33 22-12 11-31"],
 'T': ["00-30 31-21 22-25 15-11 01"],
 'U': ["00-10 11-14 24-20 30-35 25-05 04-01"],
 'Z': ["00-30 31-13 14-34 35-05 04-03 12-21 11-01"],
}
# Letters with a point between two clocks: open paths, plus the loose hands set by angle
OPEN = {
 'M': (["11 00 01-05 15-12", "21 30 31-35 25-22"], {'11':135, '21':225, '12':135, '22':225}),
 'V': (["15 04-00 10-14", "25 34-30 20-24"],       {'15':135, '25':225, '14':135, '24':225}),
 'X': (["11 10 00 01 12 13 04 05 15 14", "21 20 30 31 22 23 34 35 25 24"],
       {'11':135, '21':225, '14':45, '24':315}),
 'Y': (["11 10 00 01 12-15 25-22 31 30 20 21"],    {'11':135, '21':225}),
}
OPEN['W'] = ([re.sub(r'(\d)(\d)', lambda m: m[1] + str(5 - int(m[2])), p) for p in OPEN['M'][0]],
             {k[0] + str(5 - int(k[1])): 180 - a if a < 180 else 540 - a for k, a in OPEN['M'][1].items()})
# Hands that don't follow the path
SET = {
 'A': {'00': (315, 315), '30': (45, 45)},   # the unused corners point outwards
 'B': {'32': (0, 225), '33': (315, 180)},   # waist pulled in, as on the 8
 'Q': {'24': (315, 135), '35': (315, 315)}, # the tail
}

def clocks(path):
    out = []
    for part in path.split():
        a, _, b = part.partition('-')
        x, y = int(a[0]), int(a[1]); out.append((x, y))
        if b:
            X, Y = int(b[0]), int(b[1])
            assert X == x or Y == y or abs(X - x) == abs(Y - y), part
            while (x, y) != (X, Y):
                x += (X > x) - (X < x); y += (Y > y) - (Y < y); out.append((x, y))
    return out

def angle(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    assert max(abs(dx), abs(dy)) == 1, f"{a} and {b} aren't neighbours"
    return round(math.degrees(math.atan2(dx, -dy))) % 360

def build(ch):
    paths, loose = OPEN[ch] if ch in OPEN else (PATHS[ch], {})
    hands = {}
    for path in paths:
        c = clocks(path); n = len(c)
        assert len(set(c)) == n, (ch, "path crosses itself")
        for i, k in enumerate(c):
            assert k not in hands, (ch, k, "used twice"); hands[k] = []
            if i > 0 or ch not in OPEN: hands[k].append(angle(k, c[i - 1]))
            if i < n - 1 or ch not in OPEN: hands[k].append(angle(k, c[(i + 1) % n]))
    for k, a in loose.items(): hands[int(k[0]), int(k[1])].append(a)
    for k, v in SET.get(ch, {}).items(): hands[int(k[0]), int(k[1])] = list(v)
    assert all(len(v) == 2 for v in hands.values()), (ch, hands)
    return [tuple(hands.get((x, y), PARK)) for y in range(6) for x in range(4)]

def digits():
    """The digits as they are in the two sketches, to compare with."""
    halves = []
    for m in (1, 2):
        src = open(os.path.join(HERE, '..', f'clock24_M{m}', f'clock24_M{m}.ino'), encoding='utf-8').read()
        body = src.split('int16_t DIGITS[10]')[1].split('};')[0]
        halves.append([[int(v) for v in r.split(',')] for r in re.findall(r'\*/\s*\{([^}]*)\}', body)])
    out = {}
    for d in range(10):
        f = halves[0][d] + halves[1][d]
        out[str(d)] = [(f[i], f[i + 1]) for i in range(0, 48, 2)]
    return out

def draw(glyphs, name, cols=9):
    S, P = 3, 22; W, H = 4 * P + 34, 6 * P + 50
    rows = -(-len(glyphs) // cols)
    im = Image.new('RGB', (cols * W * S, rows * H * S), 'white'); d = ImageDraw.Draw(im)
    font = ImageFont.truetype('arial.ttf', 15 * S)
    for i, (ch, g) in enumerate(glyphs.items()):
        ox, oy = (i % cols) * W + 17, (i // cols) * H + 28
        d.text(((ox + 2 * P) * S, (oy - 13) * S), ch, fill='#999', font=font, anchor='mm')
        for k, pair in enumerate(g):
            x, y = (ox + (k % 4 + .5) * P) * S, (oy + (k // 4 + .5) * P) * S; r = P * S / 2
            d.ellipse((x - r + 2, y - r + 2, x + r - 2, y + r - 2), outline='#ddd', width=2)
            col = '#ddd' if pair == PARK else 'black'
            for a in pair:
                t = math.radians(a)
                d.line((x, y, x + r * math.sin(t), y - r * math.cos(t)), fill=col, width=4 * S)
            d.ellipse((x - 2 * S, y - 2 * S, x + 2 * S, y + 2 * S), fill=col)
    im.save(os.path.join(HERE, name))

def esp32(c, g):
    """One entry of CHARS in esp32_time/shapes.h, laid out like the board: 4 x 6 clocks."""
    rows = ['    ' + '  '.join(f'{a:3},{b:3},' for a, b in g[i:i + 4]) for i in range(0, 24, 4)]
    return f"  {{ '{c}', {{\n" + '\n'.join(rows) + '\n  } },\n'

if __name__ == '__main__':
    letters = {c: build(c) for c in 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'}
    look = {}
    for c, g in {**digits(), **letters}.items():
        key = tuple(tuple(sorted(p)) for p in g)
        if key in look: print("SAME SHAPE:", c, look[key])
        look.setdefault(key, c)
    draw({**letters, **digits()}, 'letters.png')
    with open(os.path.join(HERE, 'letters_table.txt'), 'w') as f:
        for half, name in ((0, 'Mega 1 - top half'), (12, 'Mega 2 - bottom half')):
            f.write(f'// {name}\n')
            for c, g in letters.items():
                f.write(f"  /* {c} */ {{ " + ', '.join(f'{a},{b}' for a, b in g[half:half + 12]) + ' },\n')
    with open(os.path.join(HERE, 'letters_esp32.txt'), 'w') as f:
        for c, g in letters.items(): f.write(esp32(c, g))
    print(len(letters), 'letters,', len(look), 'different shapes')
