import sys

def strip(src):
    out = []
    i = 0
    n = len(src)
    while i < n:
        if src.startswith('//', i):
            j = src.find('\n', i)
            i = n if j < 0 else j
        elif src.startswith('/*', i):
            j = src.find('*/', i + 2)
            i = n if j < 0 else j + 2
        elif src[i] == '"':
            i += 1
            while i < n and src[i] != '"':
                if src[i] == '\\':
                    i += 1
                i += 1
            i += 1
        elif src[i] == "'":
            i += 1
            while i < n and src[i] != "'":
                if src[i] == '\\':
                    i += 1
                i += 1
            i += 1
        else:
            out.append(src[i])
            i += 1
    return ''.join(out)


def check(f):
    src = open(f, encoding='utf-8', errors='replace').read()
    s = strip(src)
    pairs = {'(': ')', '[': ']', '{': '}'}
    stack = []
    line = 1
    for ch in s:
        if ch == '\n':
            line += 1
        elif ch in pairs:
            stack.append((ch, line))
        elif ch in pairs.values():
            if not stack:
                return f, False, 'unmatched %s at line %d' % (ch, line)
            o, ol = stack.pop()
            if pairs[o] != ch:
                return f, False, 'mismatch %s(L%d) vs %s(L%d)' % (o, ol, ch, line)
    if stack:
        return f, False, 'unclosed %s at line %d' % (stack[-1][0], stack[-1][1])
    return f, True, 'OK'


files = sys.argv[1:]
for f in files:
    name, ok, msg = check(f)
    print('%-45s %s' % (name, msg))
