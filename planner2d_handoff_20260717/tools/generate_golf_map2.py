from __future__ import annotations

import csv
import math
import struct
from pathlib import Path

from PIL import Image, ImageDraw


WIDTH = 1000.0
HEIGHT = 1000.0
POINT_STEP = 0.05


COURSE = [
    (72, 112), (48, 165), (70, 230), (128, 286), (170, 350),
    (184, 446), (168, 570), (190, 690), (240, 780), (310, 826),
    (382, 818), (426, 782), (450, 724), (456, 642), (445, 566),
    (474, 520), (515, 500), (540, 532), (530, 600), (522, 706),
    (532, 832), (570, 920), (632, 960), (706, 952), (752, 900),
    (770, 812), (762, 710), (744, 610), (758, 526), (812, 490),
    (908, 468), (960, 420), (958, 352), (916, 314), (846, 305),
    (790, 330), (750, 372), (716, 382), (680, 360), (638, 316),
    (600, 248), (554, 158), (500, 100), (430, 72), (356, 78),
    (300, 122), (264, 192), (224, 180), (194, 132), (132, 92),
]


GRASS_AREAS = [
    ("西南草坪", [(72, 112), (48, 165), (75, 230), (150, 300), (180, 420),
                (168, 570), (205, 700), (285, 790), (380, 810), (430, 760),
                (442, 640), (418, 520), (350, 410), (280, 270), (220, 180), (135, 95)]),
    ("北部草坪", [(475, 520), (525, 500), (550, 550), (525, 700), (535, 835),
                (575, 920), (640, 958), (710, 945), (752, 890), (768, 800),
                (754, 700), (730, 610), (680, 560), (600, 525)]),
    ("东部草坪", [(705, 385), (758, 525), (825, 492), (910, 466), (958, 420),
                (954, 352), (910, 315), (842, 308), (785, 335), (748, 375)]),
    ("南部草坪", [(265, 190), (300, 120), (360, 80), (430, 72), (500, 100),
                (555, 160), (610, 255), (640, 320), (605, 350), (535, 330),
                (470, 270), (420, 210), (350, 190)]),
]


ELLIPSE_OBSTACLES = [
    (122, 170, 18, 10, "沙坑"), (166, 214, 13, 22, "沙坑"),
    (220, 294, 28, 12, "沙坑"), (292, 438, 20, 14, "树林岛"),
    (330, 468, 14, 10, "沙坑"), (350, 502, 18, 11, "沙坑"),
    (600, 885, 22, 12, "沙坑"), (675, 902, 16, 25, "沙坑"),
    (650, 660, 24, 18, "树林岛"), (610, 596, 11, 9, "沙坑"),
    (674, 545, 12, 18, "沙坑"), (720, 592, 12, 32, "沙坑"),
    (838, 390, 34, 13, "沙坑"), (902, 400, 12, 18, "沙坑"),
    (865, 430, 14, 11, "树林岛"), (520, 188, 45, 20, "水障碍"),
]


CORRIDORS = [
    ((385, 565), (585, 600)),
    ((650, 565), (830, 430)),
    ((210, 205), (320, 190)),
]


def sample_segment(a: tuple[float, float], b: tuple[float, float], step: float):
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    count = max(1, math.ceil(length / step))
    for index in range(count):
        ratio = index / count
        yield a[0] + (b[0] - a[0]) * ratio, a[1] + (b[1] - a[1]) * ratio


def polygon_wall(points: list[tuple[float, float]]):
    for index, point in enumerate(points):
        next_point = points[(index + 1) % len(points)]
        dx = next_point[0] - point[0]
        dy = next_point[1] - point[1]
        length = math.hypot(dx, dy)
        normal_x, normal_y = -dy / length, dx / length
        for x, y in sample_segment(point, next_point, POINT_STEP):
            for offset in (-0.10, -0.05, 0.0, 0.05, 0.10):
                yield x + normal_x * offset, y + normal_y * offset


def ellipse_wall(cx: float, cy: float, rx: float, ry: float):
    circumference = math.pi * (3 * (rx + ry) - math.sqrt((3 * rx + ry) * (rx + 3 * ry)))
    count = math.ceil(circumference / POINT_STEP)
    for index in range(count):
        angle = 2 * math.pi * index / count
        for offset in (-0.10, -0.05, 0.0, 0.05, 0.10):
            yield cx + (rx + offset) * math.cos(angle), cy + (ry + offset) * math.sin(angle)


def free_mask() -> Image.Image:
    mask = Image.new("1", (1000, 1000), 0)
    draw = ImageDraw.Draw(mask)
    for _, points in GRASS_AREAS:
        draw.polygon(image_polygon(points), fill=1)
    for start, end in CORRIDORS:
        draw.line([(start[0], HEIGHT-start[1]), (end[0], HEIGHT-end[1])], fill=1, width=28)
    return mask


def mask_boundary_wall(mask: Image.Image):
    pixels = mask.load()
    for image_y in range(1000):
        for x in range(1000):
            if not pixels[x, image_y]:
                continue
            world_y = HEIGHT - image_y
            if x == 0 or not pixels[x - 1, image_y]:
                yield from sample_segment((x, world_y - 1), (x, world_y), POINT_STEP)
            if x == 999 or not pixels[x + 1, image_y]:
                yield from sample_segment((x + 1, world_y), (x + 1, world_y - 1), POINT_STEP)
            if image_y == 0 or not pixels[x, image_y - 1]:
                yield from sample_segment((x, world_y), (x + 1, world_y), POINT_STEP)
            if image_y == 999 or not pixels[x, image_y + 1]:
                yield from sample_segment((x + 1, world_y - 1), (x, world_y - 1), POINT_STEP)


def svg_points(points: list[tuple[float, float]]) -> str:
    return " ".join(f"{x:.1f},{HEIGHT-y:.1f}" for x, y in points)


def write_svg(path: Path) -> None:
    grass = "\n".join(
        f'<polygon points="{svg_points(points)}" fill="#72b84f" opacity="0.78" '
        f'stroke="#d7f0b1" stroke-width="2"/><text x="{sum(x for x, _ in points)/len(points):.1f}" '
        f'y="{HEIGHT-sum(y for _, y in points)/len(points):.1f}" class="label">{name}</text>'
        for name, points in GRASS_AREAS
    )
    obstacles = "\n".join(
        f'<ellipse cx="{cx}" cy="{HEIGHT-cy}" rx="{rx}" ry="{ry}" '
        f'fill="{("#d7bd72" if kind == "沙坑" else "#27633a" if kind == "树林岛" else "#3c91c7")}" '
        f'stroke="#263238" stroke-width="2"><title>{kind}</title></ellipse>'
        for cx, cy, rx, ry, kind in ELLIPSE_OBSTACLES
    )
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="1200" viewBox="0 0 1000 1000">
<style>.label{{font:700 19px sans-serif;fill:#17351e;text-anchor:middle;paint-order:stroke;stroke:#eaf7df;stroke-width:4px}}.small{{font:15px sans-serif;fill:#253238}}</style>
<rect width="1000" height="1000" fill="#566b3b"/>
<path d="M0 760 C160 700 110 550 0 510 Z" fill="#397fae" opacity=".9"/>
<path d="M350 1000 C500 850 650 930 760 1000 Z" fill="#397fae" opacity=".9"/>
{grass}
<path d="M385 435 L585 400 M650 435 L830 570 M210 795 L320 810" fill="none" stroke="#c8dc8b" stroke-width="28" stroke-linecap="round"/>
{obstacles}
<g class="small"><rect x="20" y="20" width="360" height="94" rx="8" fill="white" opacity=".88"/><text x="38" y="50">高尔夫球场规划地图 2（示意地图）</text><text x="38" y="76">绿色：可通行草坪/通道　沙色/深绿/蓝色：禁区</text><text x="38" y="100">坐标范围：1000 m × 1000 m；点云边界采样：0.05 m</text></g>
</svg>'''
    path.write_text(svg, encoding="utf-8")


def image_polygon(points: list[tuple[float, float]]):
    return [(round(x), round(HEIGHT - y)) for x, y in points]


def write_png(path: Path) -> None:
    image = Image.new("RGB", (1000, 1000), "#566b3b")
    draw = ImageDraw.Draw(image)
    draw.polygon([(0, 760), (0, 510), (110, 550), (160, 700)], fill="#397fae")
    draw.polygon([(350, 1000), (760, 1000), (650, 930), (500, 850)], fill="#397fae")
    for _, points in GRASS_AREAS:
        draw.polygon(image_polygon(points), fill="#72b84f", outline="#263238", width=4)
    for start, end in CORRIDORS:
        draw.line([(start[0], HEIGHT-start[1]), (end[0], HEIGHT-end[1])],
                  fill="#c8dc8b", width=28)
    colors = {"沙坑": "#d7bd72", "树林岛": "#27633a", "水障碍": "#3c91c7"}
    for cx, cy, rx, ry, kind in ELLIPSE_OBSTACLES:
        draw.ellipse((cx-rx, HEIGHT-cy-ry, cx+rx, HEIGHT-cy+ry),
                     fill=colors[kind], outline="#263238", width=2)
    image.save(path)


def write_ply(path: Path) -> int:
    points = list(mask_boundary_wall(free_mask()))
    for cx, cy, rx, ry, _ in ELLIPSE_OBSTACLES:
        points.extend(ellipse_wall(cx, cy, rx, ry))
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(points)}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "property uchar class_id\nend_header\n"
    ).encode("ascii")
    with path.open("wb") as output:
        output.write(header)
        for x, y in points:
            output.write(struct.pack("<fffBBBB", x, y, 0.0, 96, 76, 48, 1))
    return len(points)


def write_boundary(path: Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("x_m", "y_m"))
        writer.writerows(COURSE)


def main() -> None:
    data_dir = Path(__file__).resolve().parents[1] / "data"
    svg_path = data_dir / "golf_course_map2.svg"
    png_path = data_dir / "golf_course_map2.png"
    ply_path = data_dir / "golf_obstacle_pointcloud2.ply"
    boundary_path = data_dir / "boundary_xy2.csv"
    write_svg(svg_path)
    write_png(png_path)
    point_count = write_ply(ply_path)
    write_boundary(boundary_path)
    print(f"created {svg_path}")
    print(f"created {png_path}")
    print(f"created {ply_path} with {point_count} points")
    print(f"created {boundary_path}")


if __name__ == "__main__":
    main()
