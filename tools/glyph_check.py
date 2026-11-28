import json

path = r'D:\html\esp32-s3\xiaozhi-esp32\managed_components\78__xiaozhi-fonts\charsets\common.json'
d = json.load(open(path, encoding='utf-8'))

cps = d.get('codepoints') or []
chars = set(chr(c) for c in cps if 0 < c < 0x110000)

out = []
out.append('count field: %r, codepoints: %d' % (d.get('count'), len(cps)))
out.append('glyphs resolved: %d' % len(chars))

tests = [
    '生物防护抗AI学习系统',
    '长按 3 秒关机',
    '电量',
    '大约还能用',
    '小时',
    '分钟',
    '正在充电',
    '请充电',
    '音量',
    '系统就绪',
    '掩蔽播放器',
]
for t in tests:
    miss = [c for c in t if c.strip() and c not in chars]
    out.append('%-26s missing=%s' % (t, ''.join(miss) if miss else 'none'))

open(r'D:\kicad\deepseek\bps3\glyph_check.txt', 'w', encoding='utf-8').write('\n'.join(out))
print('written')
