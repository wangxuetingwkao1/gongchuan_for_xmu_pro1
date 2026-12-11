"""按参数表指针修改源码初值；支持标量、结构体成员和数组，不改运行时赋值。"""
import math
from pathlib import Path
import re
import shutil
import time


FIELDS = {
    'EyeSetting': ['observe_lift', 'approach_lift', 'contact_lift', 'safe_lift', 'observe_ext',
                   'target_u', 'target_v', 'contact_u', 'contact_v', 'window_u', 'window_v',
                   'gain_u', 'gain_v', 'max_step_mm', 'max_step_deg', 'ring_yaw', 'ring_ext'],
    'ArmPose': ['yaw', 'ext', 'lift'],
}


def _mask(source):
    return re.sub(rb'/\*.*?\*/|//[^\r\n]*', lambda m: b' ' * len(m[0]), source, flags=re.S)


def _trim(mask, start, end):
    while start < end and chr(mask[start]).isspace():
        start += 1
    while end > start and chr(mask[end - 1]).isspace():
        end -= 1
    return start, end


def _children(mask, start, end):
    start, end = _trim(mask, start, end)
    if mask[start:start + 1] != b'{' or mask[end - 1:end] != b'}':
        raise ValueError('参数不是可定位的结构体或数组初值')
    result, depth, begin = [], 0, start + 1
    for pos in range(begin, end - 1):
        char = mask[pos:pos + 1]
        if char in (b'{', b'(', b'['):
            depth += 1
        elif char in (b'}', b')', b']'):
            depth -= 1
        elif char == b',' and depth == 0:
            a, b = _trim(mask, begin, pos)
            if a < b:
                result.append((a, b))
            begin = pos + 1
    a, b = _trim(mask, begin, end - 1)
    if a < b:
        result.append((a, b))
    return result


def _span(source, pointer):
    mask = _mask(source)
    root = re.match(r'\w+', pointer)
    if not root:
        return None
    root = root[0]
    tail = pointer[len(root):]
    declaration = rb'\b(EyeSetting|ArmPose|float|uint8_t|uint32_t|PID_Struct)\s+' + root.encode() + rb'\s*(?:\[[^\]]*\]\s*)*=\s*'
    matches = list(re.finditer(declaration, mask))
    if len(matches) == 1:
        match = matches[0]
        start = match.end()
        depth, end = 0, start
        while end < len(mask):
            char = mask[end:end + 1]
            if depth == 0 and char in (b';', b','):
                break
            if char in (b'{', b'(', b'['):
                depth += 1
            elif char in (b'}', b')', b']'):
                depth -= 1
            end += 1
        if end == len(mask):
            return None
        start, end = _trim(mask, start, end)
        struct_type = match[1].decode()
        for token in re.finditer(r'\.(\w+)|\[(\d+)\]', tail):
            children = _children(mask, start, end)
            member = token[1]
            if member:
                designated = []
                for a, b in children:
                    found = re.match(rb'\.' + member.encode() + rb'\s*=\s*', mask[a:b])
                    if found:
                        designated.append((a + found.end(), b))
                if designated:
                    if len(designated) != 1:
                        return None
                    start, end = designated[0]
                else:
                    fields = FIELDS.get(struct_type, [])
                    if member not in fields or fields.index(member) >= len(children):
                        return None
                    start, end = children[fields.index(member)]
                struct_type = ''
            else:
                index = int(token[2])
                if index >= len(children):
                    return None
                start, end = children[index]
        start, end = _trim(mask, start, end)
        if b'{' not in mask[start:end]:
            return start, end
        return None
    # PID默认值在初始化函数内逐成员赋值；只认唯一的数字常量赋值。
    pattern = rb'(?<![\w.])' + re.escape(pointer.encode()) + rb'\s*=\s*([-+]?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?[fFuU]?)\s*;'
    matches = list(re.finditer(pattern, mask))
    return matches[0].span(1) if len(matches) == 1 else None


def write_defaults(root, catalog, values):
    root = Path(root)
    paths = list((root / 'USER').glob('*.c'))
    original = {path: path.read_bytes() for path in paths}
    changed = dict(original)
    saved, missing = [], []
    for name, value in values.items():
        item = catalog.get(name)
        value = float(value)
        if item is None or not item['rw'] or not math.isfinite(value):
            raise ValueError('不是可写的有限参数：' + name)
        if item['type'] != 'f32' and value != int(value):
            raise ValueError('整数参数不能写小数：' + name)
        matches = []
        for path, source in changed.items():
            span = _span(source, item['ptr'])
            if span:
                matches.append((path, span))
        if len(matches) != 1:
            missing.append(name)
            continue
        literal = '%.9g' % value
        if item['type'] == 'f32':
            if '.' not in literal and 'e' not in literal.lower():
                literal += '.0'
            literal += 'f'
        else:
            literal += 'U'
        path, (start, end) = matches[0]
        changed[path] = changed[path][:start] + literal.encode() + changed[path][end:]
        saved.append(name)
    stamp = time.strftime('%Y%m%d-%H%M%S') + '-' + str(time.time_ns())
    for path, source in changed.items():
        if source != original[path]:
            shutil.copy2(path, path.with_name(path.name + '.before-page-source-' + stamp + '.bak'))
            path.write_bytes(source)
    return saved, missing
