from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter
import math
from PIL import ImageFont


SCALE = 3
WIDTH_M, HEIGHT_M = 540, 290


def px(points):
    return [(round(x * SCALE), round((HEIGHT_M - y) * SCALE)) for x, y in points]


def ellipse(draw, cx, cy, rx, ry, fill, outline=None, width=1):
    draw.ellipse(((cx-rx)*SCALE, (HEIGHT_M-cy-ry)*SCALE,
                  (cx+rx)*SCALE, (HEIGHT_M-cy+ry)*SCALE),
                 fill=fill, outline=outline, width=width)


def main():
    root = Path(__file__).resolve().parents[1]
    out = root / "data" / "golf_course_real_preview2.png"
    image = Image.new("RGB", (WIDTH_M*SCALE, HEIGHT_M*SCALE), "#77765d")
    draw = ImageDraw.Draw(image)
    font_path = "C:/Windows/Fonts/msyh.ttc"
    legend_font = ImageFont.truetype(font_path, 15) if Path(font_path).exists() else ImageFont.load_default()

    # Terrain background with gentle relief shading inferred from the terrain screenshots.
    for y in range(image.height):
        shade = int(12 * math.sin(y / 75.0) + 8 * math.sin(y / 29.0))
        draw.line((0, y, image.width, y), fill=(112+shade, 111+shade, 83+shade))

    water = [(0,0),(0,230),(55,224),(94,205),(112,175),(109,130),(93,92),
             (112,55),(170,40),(184,0)]
    draw.polygon(px(water), fill="#2f7895")
    cove = [(155,0),(171,45),(205,54),(246,43),(286,18),(320,0)]
    draw.polygon(px(cove), fill="#2f7895")

    # Mown golf surfaces traced from the supplied satellite view.
    fairways = [
        [(0,263),(75,255),(103,235),(112,206),(115,168),(130,119),(125,70),(99,27),(65,4),(32,12),(18,48),(30,94),(43,140),(35,186),(10,219)],
        [(165,284),(188,286),(208,267),(215,230),(212,187),(203,145),(209,109),(235,96),(270,103),(289,129),(293,174),(287,220),(275,260),(245,285)],
        [(109,82),(132,64),(158,51),(183,53),(210,72),(236,91),(270,103),(304,94),(337,74),(380,57),(425,38),(470,19),(518,0),(540,0),(540,37),(501,53),(460,67),(417,86),(378,104),(337,122),(300,137),(260,139),(219,125),(180,109),(141,99)],
    ]
    for polygon in fairways:
        draw.polygon(px(polygon), fill="#5fa845", outline="#d6e7a7", width=2*SCALE)

    # Areas between fairways are not hard walls: rough grass remains conditionally traversable.
    rough = [(95,80),(120,105),(150,111),(183,118),(213,140),(201,158),(164,154),(129,142),(101,122)]
    draw.polygon(px(rough), fill="#8da75b")

    # Golf cart paths and public roads.
    paths = [
        [(82,15),(102,55),(112,102),(125,145),(146,178),(164,210),(175,255)],
        [(109,79),(159,91),(206,111),(252,123),(303,116),(352,94),(407,68),(470,41),(535,18)],
        [(205,142),(184,160),(166,189),(159,222),(161,277)],
    ]
    for path in paths:
        draw.line(px(path), fill="#72746f", width=3*SCALE, joint="curve")

    # Water, sand bunkers, buildings/tree belts are obstacle classes for later point-cloud work.
    bunkers = [(25,267,9,4),(45,261,7,4),(73,252,8,4),(94,92,8,4),(82,65,7,4),
               (71,49,6,4),(197,258,6,4),(207,246,6,5),(208,160,5,4),(221,151,4,3),
               (232,132,10,4),(144,70,5,3),(154,58,5,3),(174,54,5,3),(282,107,6,4),
               (300,96,6,4),(321,84,5,3),(388,60,8,3),(411,51,8,3),(445,34,12,4)]
    for item in bunkers:
        ellipse(draw, *item, "#eee5c9", "#746d55", SCALE)

    tree_belts = [[(100,210),(128,216),(145,202),(143,182),(119,179)],
                  [(290,145),(327,154),(354,142),(340,126),(306,127)],
                  [(365,130),(412,147),(455,140),(472,119),(430,104),(390,109)]]
    for belt in tree_belts:
        draw.polygon(px(belt), fill="#315c31")

    buildings = [(126,222,18,12),(300,188,20,13),(344,177,16,11),(392,164,17,12),(452,151,20,14)]
    for cx, cy, rx, ry in buildings:
        draw.rectangle(((cx-rx)*SCALE,(HEIGHT_M-cy-ry)*SCALE,
                        (cx+rx)*SCALE,(HEIGHT_M-cy+ry)*SCALE), fill="#9a806c", outline="#443b35", width=2)

    # Contours indicate qualitative relief only; numeric z needs DEM/elevation samples.
    for offset in range(5):
        contour = [(230+offset*18,278),(245+offset*20,238),(263+offset*22,204),
                   (286+offset*24,178),(320+offset*26,158),(360+offset*28,150)]
        draw.line(px(contour), fill="#c9bfa1", width=1)

    # Legend and scale bar.
    draw.rounded_rectangle((18,18,510,116), radius=12, fill="#f7f5e8", outline="#333")
    entries = [("#5fa845","球道/短草：优先可通行"),("#8da75b","长草/rough：条件可通行"),
               ("#72746f","道路/球车道：可通行"),("#eee5c9","沙坑：障碍或高代价"),
               ("#315c31","树木/灌木：障碍"),("#2f7895","海水/水体：障碍")]
    for index,(color,text) in enumerate(entries):
        x=32+(index%2)*240; y=31+(index//2)*27
        draw.rectangle((x,y,x+24,y+14),fill=color,outline="#333")
        draw.text((x+34,y-1),text,fill="#202020",font=legend_font)
    bar_y=image.height-35
    draw.line((image.width-330,bar_y,image.width-30,bar_y),fill="white",width=7)
    draw.line((image.width-330,bar_y,image.width-30,bar_y),fill="#202020",width=3)
    draw.text((image.width-220,bar_y-27),"100 m",fill="white",font=legend_font,stroke_width=2,stroke_fill="#202020")

    image = image.filter(ImageFilter.GaussianBlur(radius=0.15))
    image.save(out)
    print(out)


if __name__ == "__main__":
    main()
