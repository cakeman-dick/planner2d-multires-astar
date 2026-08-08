from __future__ import annotations

import csv
import struct
from pathlib import Path

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFont


WIDTH_M, HEIGHT_M = 540.0, 290.0
GRID = 0.05
GRID_SCALE = int(round(1.0 / GRID))
PREVIEW_SCALE = 3
AREA_SCALE = 10

# Irregular operational boundary traced around the golf-course land visible in
# the supplied satellite image. Residential land north/east of the course and
# the ocean/coves are outside the planning domain.
BOUNDARY = [
    (0, 278), (48, 274), (82, 260), (110, 240), (132, 215),
    (145, 240), (151, 274), (164, 290), (220, 290), (252, 282),
    (280, 257), (293, 220), (300, 178), (298, 145),
    (340, 126), (384, 106), (430, 84), (477, 59), (520, 32),
    (540, 18), (540, 0), (468, 0), (420, 8), (374, 20),
    (330, 34), (292, 45), (260, 52), (236, 52), (214, 43),
    (190, 36), (166, 43), (142, 59), (120, 82), (103, 108),
    (89, 139), (77, 169), (61, 196), (38, 220), (13, 239),
]

FAIRWAYS = [
    [(0,263),(58,258),(91,242),(108,215),(114,180),(118,143),(130,112),
     (126,79),(112,48),(91,22),(64,7),(37,13),(20,37),(25,71),(38,105),
     (43,139),(34,177),(17,209)],
    [(165,286),(190,287),(208,268),(215,234),(213,196),(205,162),(207,132),
     (226,108),(254,101),(276,112),(290,139),(294,174),(289,216),(278,255),
     (250,283),(218,290)],
    [(100,84),(129,67),(158,54),(186,55),(215,73),(241,93),(270,104),
     (302,98),(338,80),(377,61),(421,43),(468,25),(514,7),(540,3),
     (540,30),(507,46),(471,61),(431,80),(391,100),(349,119),(308,137),
     (269,141),(231,129),(194,112),(158,101),(126,96)],
]

PATHS = [
    [(78,18),(96,50),(108,83),(116,118),(125,153),(142,183),(160,214),(170,252),(174,286)],
    [(96,78),(135,88),(178,100),(220,114),(263,123),(307,116),(351,99),(397,78),(445,55),(493,32),(535,13)],
    [(205,141),(188,158),(173,181),(164,210),(162,244),(165,282)],
    [(128,151),(168,146),(207,145),(246,151),(283,146)],
]

SAND = [
    (20,267,8,4),(42,262,7,4),(66,253,8,4),(88,239,6,3),
    (96,95,8,4),(85,70,7,4),(72,52,6,4),(58,39,6,3),
    (190,264,6,4),(204,251,6,5),(211,229,5,3),(206,163,5,4),
    (220,153,4,3),(233,134,10,4),(143,72,5,3),(154,60,5,3),
    (174,55,5,3),(281,108,6,4),(299,97,6,4),(319,86,5,3),
    (344,76,7,3),(365,67,7,3),(388,59,8,3),(411,50,8,3),
    (443,36,12,4),(477,24,9,3),(507,14,8,3),
]

def image_points(points, scale):
    return [(round(x * scale), round((HEIGHT_M - y) * scale)) for x, y in points]


def draw_ellipse(draw, item, scale, fill, outline=None, width=1):
    cx, cy, rx, ry = item
    draw.ellipse(((cx-rx)*scale, (HEIGHT_M-cy-ry)*scale,
                  (cx+rx)*scale, (HEIGHT_M-cy+ry)*scale),
                 fill=fill, outline=outline, width=width)


def obstacle_mask():
    size = (round(WIDTH_M * GRID_SCALE), round(HEIGHT_M * GRID_SCALE))
    mask = Image.new("1", size, 0)
    draw = ImageDraw.Draw(mask)
    for item in SAND:
        draw_ellipse(draw, item, GRID_SCALE, 1)
    return mask


def area_statistics():
    size = (round(WIDTH_M * AREA_SCALE), round(HEIGHT_M * AREA_SCALE))
    walkable = Image.new("1", size, 0)
    walkable_draw = ImageDraw.Draw(walkable)
    walkable_draw.polygon(image_points(BOUNDARY, AREA_SCALE), fill=1)
    for item in SAND:
        draw_ellipse(walkable_draw, item, AREA_SCALE, 0)

    grass = Image.new("1", size, 0)
    grass_draw = ImageDraw.Draw(grass)
    for polygon in FAIRWAYS:
        grass_draw.polygon(image_points(polygon, AREA_SCALE), fill=1)
    grass = ImageChops.logical_and(grass, walkable)
    cell_area = 1.0 / (AREA_SCALE * AREA_SCALE)
    walkable_histogram = walkable.histogram()
    grass_histogram = grass.histogram()
    walkable_area = (sum(walkable_histogram) - walkable_histogram[0]) * cell_area
    grass_area = (sum(grass_histogram) - grass_histogram[0]) * cell_area
    return grass_area, walkable_area


def write_area_statistics(path: Path, grass_area: float,
                          walkable_area: float):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("green_grass_m2", "total_walkable_m2"))
        writer.writerow((f"{grass_area:.2f}", f"{walkable_area:.2f}"))


def write_ply(path: Path) -> int:
    occupied = np.asarray(obstacle_mask(), dtype=np.bool_)
    count = int(np.count_nonzero(occupied))
    header = ("ply\nformat binary_little_endian 1.0\n" f"element vertex {count}\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\n"
              "property uchar class_id\nend_header\n").encode("ascii")
    record = np.dtype([("x","<f4"),("y","<f4"),("z","<f4"),
                       ("red","u1"),("green","u1"),("blue","u1"),("class_id","u1")])
    with path.open("wb") as output:
        output.write(header)
        for image_y in range(occupied.shape[0]):
            xs = np.flatnonzero(occupied[image_y])
            if xs.size == 0:
                continue
            rows = np.empty(xs.size, dtype=record)
            rows["x"] = (xs.astype(np.float32) + 0.5) * GRID
            rows["y"] = HEIGHT_M - (image_y + 0.5) * GRID
            rows["z"] = 0.0
            rows["red"], rows["green"], rows["blue"], rows["class_id"] = 96, 76, 48, 1
            output.write(rows.tobytes())
    return count


def write_boundary(path: Path):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("x_m", "y_m"))
        writer.writerows(BOUNDARY)


def write_preview(path: Path, grass_area: float, walkable_area: float):
    width, height = round(WIDTH_M*PREVIEW_SCALE), round(HEIGHT_M*PREVIEW_SCALE)
    image = Image.new("RGB", (width, height), "#e8ece8")
    domain_mask = Image.new("1", (width, height), 0)
    ImageDraw.Draw(domain_mask).polygon(image_points(BOUNDARY, PREVIEW_SCALE), fill=1)
    terrain = Image.new("RGB", (width, height), "#a78f64")
    draw = ImageDraw.Draw(terrain)
    for polygon in FAIRWAYS:
        draw.polygon(image_points(polygon, PREVIEW_SCALE), fill="#65a94c", outline="#e4efc5", width=2)
    for path_points in PATHS:
        draw.line(image_points(path_points, PREVIEW_SCALE), fill="#747975", width=4*PREVIEW_SCALE, joint="curve")
        draw.line(image_points(path_points, PREVIEW_SCALE), fill="#9fa49c", width=2*PREVIEW_SCALE, joint="curve")
    for item in SAND:
        draw_ellipse(draw, item, PREVIEW_SCALE, "#f2df7e", "#8a7629", 2)
    image.paste(terrain, mask=domain_mask)
    draw = ImageDraw.Draw(image)
    draw.line(image_points(BOUNDARY + [BOUNDARY[0]], PREVIEW_SCALE),
              fill="#c62828", width=3*PREVIEW_SCALE, joint="curve")
    font_path = Path("C:/Windows/Fonts/msyh.ttc")
    font = ImageFont.truetype(str(font_path), 15) if font_path.exists() else ImageFont.load_default()
    legend_left = width - 650
    draw.rounded_rectangle((legend_left,18,width-18,184), radius=10,
                           fill="#f7f5e8", outline="#333")
    labels = [("#65a94c",f"草坪：可通行，可选起终点；面积 {grass_area:,.1f} m²"),
              ("#a78f64","其他陆地：可通行，不可选起终点"),
              ("#9fa49c","检修道路：可通行，不可选起终点"),
              ("#f2df7e","沙坑：唯一不可通行障碍"),
              ("#c62828",f"红线内总可通行面积：{walkable_area:,.1f} m²")]
    for index,(color,text) in enumerate(labels):
        x=legend_left+16; y=31+index*30
        draw.rectangle((x,y,x+24,y+14),fill=color,outline="#333")
        draw.text((x+34,y-2),text,fill="#202020",font=font)
    bar_y = height - 28
    draw.line((width-330,bar_y,width-30,bar_y),fill="white",width=7)
    draw.line((width-330,bar_y,width-30,bar_y),fill="#202020",width=3)
    draw.text((width-220,bar_y-27),"100 m",fill="white",font=font,stroke_width=2,stroke_fill="#202020")
    image.save(path)


def write_walkable_mask(path: Path):
    image = Image.new("1", (round(WIDTH_M), round(HEIGHT_M)), 0)
    draw = ImageDraw.Draw(image)
    draw.polygon(image_points(BOUNDARY, 1), fill=1)
    image.save(path)


def write_walkable_mask_pgm(path: Path):
    image = Image.new("L", (round(WIDTH_M * GRID_SCALE), round(HEIGHT_M * GRID_SCALE)), 0)
    draw = ImageDraw.Draw(image)
    draw.polygon(image_points(BOUNDARY, GRID_SCALE), fill=255)
    with path.open("wb") as output:
        output.write(f"P5\n{image.width} {image.height}\n255\n".encode("ascii"))
        output.write(image.tobytes())


def main():
    data = Path(__file__).resolve().parents[1] / "data"
    ply = data / "golf_obstacle_pointcloud_real2.ply"
    boundary = data / "boundary_xy_real2.csv"
    preview = data / "golf_course_real_preview2.png"
    walkable = data / "golf_walkable_mask2.png"
    walkable_pgm = data / "golf_walkable_mask_real2.pgm"
    area_stats = data / "golf_area_stats_real2.csv"
    grass_area, walkable_area = area_statistics()
    write_boundary(boundary)
    write_preview(preview, grass_area, walkable_area)
    write_area_statistics(area_stats, grass_area, walkable_area)
    write_walkable_mask(walkable)
    write_walkable_mask_pgm(walkable_pgm)
    count = write_ply(ply)
    with ply.open("rb") as source:
        raw = source.read(512)
    header_end = raw.index(b"end_header\n") + len(b"end_header\n")
    assert ply.stat().st_size - header_end == count * 16
    print(f"created {preview}")
    print(f"created {ply} ({count} occupied 5 cm cells)")
    print(f"created {walkable}")
    print(f"created {walkable_pgm}")
    print(f"created {area_stats} (green grass {grass_area:.2f} m2, "
          f"total walkable {walkable_area:.2f} m2)")
    print(f"created {boundary} ({len(BOUNDARY)} boundary vertices)")


if __name__ == "__main__":
    main()
