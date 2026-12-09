"""把 `armor_2027_141x133_red_4_leds.glb` 里的两颗 LED 网格（灯底 LEDS_BASE + 数字 LEDS_DIGIT）
烘成一张可直接贴在一块 quad 上的 RGB 贴图，输出红/蓝两版。

为什么要烘：珠子间距 0.49 mm，10 m 处一个像素覆盖约 7.8 mm —— 一颗珠子只有 1/16 像素，
几何层面无法被抗锯齿/滤波，只能把它"预滤波"进贴图，再靠 mipmap 让 GPU 按距离选层。

坐标约定（与 `src/robomaster/armor/plate_2027.rs` 里的 quad UV 严格对应）：
    观察者站在 +X 看向板面：板体局部 +Y 是屏幕右、+Z 是屏幕上、+X 是朝外的法向。
    （实测 vehicle.glb 四块装甲的板体 +Z 全都指向世界上方，故这套约定对四块板通用。）
    u = (y - y_min) / (y_max - y_min)      -> 贴图列（img 左边缘 = -Y）
    v = (z_max - z) / (z_max - z_min)      -> 贴图行（img 顶行 = +Z = 上）
Bevy 的 UV 原点在图片左上角，所以上面这套映射正好让数字"正着"朝外。

用法: python tools/bake_led_panel.py
"""
import json
import struct
import zlib

SRC = "assets/armor_2027_141x133_red_4_leds.glb"
OUT_RED = "assets/armor_2027_panel_red.png"
OUT_BLUE = "assets/armor_2027_panel_blue.png"

TEX_W = 1024          # 贴图宽（对应 Z 方向 123.9 mm -> 8.27 px/mm）
SUB_ROWS = 4          # 每个像素行内的子采样行数（纵向 4 倍超采样，横向用解析覆盖）

# 颜色（sRGB 0~1，贴图本身就是 sRGB 编码，Bevy 用 Rgba8UnormSrgb 读入）。
# 灯底/数字的原始值来自 glTF 的 baseColorFactor（线性空间），这里换算成 sRGB 便于核对。
BG = (0.020, 0.020, 0.023)                 # 珠缝里透出的板体暗色
RED_BASE = (0.451, 0.194, 0.152)           # linear (0.20, 0.03, 0.018)
RED_DIGIT = (1.000, 0.653, 0.349)          # linear (1.00, 0.38, 0.10)
BLUE_BASE = (0.152, 0.194, 0.484)          # 红蓝通道对调
BLUE_DIGIT = (0.349, 0.653, 1.000)


def load_glb(path):
    data = open(path, "rb").read()
    off, gltf, binary = 12, None, None
    while off < len(data):
        length, kind = struct.unpack_from("<I4s", data, off)
        off += 8
        chunk = data[off:off + length]
        off += length
        if kind == b"JSON":
            gltf = json.loads(chunk.decode("utf-8"))
        elif kind == b"BIN\x00":
            binary = chunk
    return gltf, binary


COMPONENT = {5126: ("f", 4), 5123: ("H", 2), 5125: ("I", 4)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def read_accessor(gltf, binary, index):
    acc = gltf["accessors"][index]
    view = gltf["bufferViews"][acc["bufferView"]]
    base = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
    fmt, size = COMPONENT[acc["componentType"]]
    n = NCOMP[acc["type"]]
    stride = view.get("byteStride") or size * n
    return [struct.unpack_from("<" + fmt * n, binary, base + i * stride)
            for i in range(acc["count"])]


def add_span(cov, row, x0, x1, weight, width):
    """把区间 [x0, x1]（像素坐标）按重叠长度累加到这一行的覆盖度上。"""
    if x1 <= x0:
        return
    x0 = max(0.0, x0)
    x1 = min(float(width), x1)
    if x1 <= x0:
        return
    px = int(x0)
    while px < width:
        left = px
        right = px + 1
        overlap = min(x1, right) - max(x0, left)
        if overlap > 0.0:
            cov[row * width + px] += overlap * weight
        if right >= x1:
            break
        px += 1


def rasterize(triangles, width, height, cov):
    """面积覆盖扫描线：每个像素行内做 SUB_ROWS 次水平采样，横向按覆盖长度精确累加。"""
    for (ax, ay), (bx, by), (cx, cy) in triangles:
        ys = (ay, by, cy)
        y0 = max(0, int(min(ys)))
        y1 = min(height - 1, int(max(ys)))
        edges = (((ax, ay), (bx, by)), ((bx, by), (cx, cy)), ((cx, cy), (ax, ay)))
        for row in range(y0, y1 + 1):
            for sub in range(SUB_ROWS):
                y = row + (sub + 0.5) / SUB_ROWS
                xs = []
                for (px_, py_), (qx_, qy_) in edges:
                    # 半开区间规则，避免共享边被算两次
                    if (py_ <= y < qy_) or (qy_ <= y < py_):
                        t = (y - py_) / (qy_ - py_)
                        xs.append(px_ + t * (qx_ - px_))
                if len(xs) < 2:
                    continue
                xs.sort()
                for k in range(0, len(xs) - 1, 2):
                    add_span(cov, row, xs[k], xs[k + 1], 1.0 / SUB_ROWS, width)


def write_png(path, width, height, pixels):
    """最简 PNG 编码：8 位 RGB、每行 filter=0。"""
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw.extend(pixels[y * width * 3:(y + 1) * width * 3])

    def chunk(tag, payload):
        body = tag + payload
        return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 9))
    png += chunk(b"IEND", b"")
    open(path, "wb").write(png)


def main():
    gltf, binary = load_glb(SRC)

    # 面板范围直接取 LED 网格自带的包围盒（Y 是 141 方向、Z 是 133 方向，X 恒定 0.0052）
    lo_y = lo_z = 1e9
    hi_y = hi_z = -1e9
    layers = {}
    for node in gltf["nodes"]:
        name = node.get("name", "")
        if "LEDS" not in name:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        pos = read_accessor(gltf, binary, prim["attributes"]["POSITION"])
        idx = [i[0] for i in read_accessor(gltf, binary, prim["indices"])]
        for p in pos:
            lo_y, hi_y = min(lo_y, p[1]), max(hi_y, p[1])
            lo_z, hi_z = min(lo_z, p[2]), max(hi_z, p[2])
        layers[name] = (pos, idx)

    # 面板宽 = 板体局部 Y 方向跨度（141 方向），高 = 局部 Z 方向跨度（133 方向）
    height = round(TEX_W * (hi_z - lo_z) / (hi_y - lo_y))
    print(f"面板 Y×Z = {((hi_y - lo_y) * 1000):.1f} x {((hi_z - lo_z) * 1000):.1f} mm "
          f"-> 贴图 {TEX_W} x {height}，{TEX_W / ((hi_y - lo_y) * 1000):.2f} px/mm")

    def project(pos, idx):
        tris = []
        for t in range(0, len(idx), 3):
            tri = []
            for k in range(3):
                _, y, z = pos[idx[t + k]]
                u = (y - lo_y) / (hi_y - lo_y)
                v = (hi_z - z) / (hi_z - lo_z)
                tri.append((u * TEX_W, v * height))
            tris.append(tuple(tri))
        return tris

    cov = {"base": [0.0] * (TEX_W * height), "digit": [0.0] * (TEX_W * height)}
    for name, (pos, idx) in layers.items():
        key = "digit" if "DIGIT" in name else "base"
        tris = project(pos, idx)
        print(f"  烘 {name}: {len(tris)} 个三角形")
        rasterize(tris, TEX_W, height, cov[key])

    for path, base_color, digit_color in ((OUT_RED, RED_BASE, RED_DIGIT),
                                          (OUT_BLUE, BLUE_BASE, BLUE_DIGIT)):
        out = bytearray(TEX_W * height * 3)
        for i in range(TEX_W * height):
            cb = min(1.0, cov["base"][i])
            cd = min(1.0, cov["digit"][i])
            for ch in range(3):
                value = BG[ch] * (1.0 - cb) + base_color[ch] * cb
                value = value * (1.0 - cd) + digit_color[ch] * cd
                out[i * 3 + ch] = max(0, min(255, round(value * 255)))
        write_png(path, TEX_W, height, out)
        print(f"  写出 {path}")


if __name__ == "__main__":
    main()
