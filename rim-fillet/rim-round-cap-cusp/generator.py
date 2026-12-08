"""Writes the VectorCraft commands of the rim-round schematic (house style: solidcore/docs/agent-style.md)."""
import json
import math
import sys

OUT = sys.argv[1]  # the figure's folder
NAME = sys.argv[2]

BLUE, BLACK, PALE_BLUE, GREY, DARK, RED, PALE_GREY = (
    "#1f6fb2", "#000000", "#dce9f5", "#999999", "#555555", "#b2381f", "#eeeeee")
W, H = 1500, 800
cmds = []


def add(command, **params):
    cmds.append({"command": command, "params": params})
    return f"${len(cmds) - 1}.id"


def style(i, fill, stroke, weight, dash):
    if fill:
        add("paint.setFill", id=i, color=fill)
    else:
        add("paint.setFill", id=i, none=True)
    if stroke:
        add("paint.setStroke", id=i, color=stroke)
        add("stroke.set", id=i, weight=weight, cap="butt", join="miter",
            dash=dash or [], startArrow=None, endArrow=None, arrowAlign="tip")
    else:
        add("paint.setStroke", id=i, none=True)


def rect(x, y, w, h, fill=None, stroke=None, weight=1.0, dash=None):
    style(add("shape.rectangle", x=x, y=y, width=w, height=h), fill, stroke, weight, dash)


def line(pts, color, weight, dash=None, closed=False, fill=None):
    i = add("path.create", anchors=[{"x": round(x, 3), "y": round(y, 3)} for x, y in pts],
            closed=closed)
    style(i, fill, color, weight, dash)


def dot(x, y, r, fill, stroke=None):
    i = add("shape.ellipse", x=x - r, y=y - r, width=2 * r, height=2 * r)
    style(i, fill or "#ffffff", stroke, 1.5, None)


def circle(c, r, color, weight, dash=None, fill=None, n=120):
    pts = [(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n))
           for i in range(n)]
    line(pts, color, weight, dash, closed=True, fill=fill)


def text(x, y, s, size=14, style_="Regular", color=BLACK):
    i = add("text.create", x=x, y=y, text=s, size=size, font="Helvetica", style=style_,
            color=color, justify="left")
    add("text.setStyle", id=i, fill=color, stroke="none")


# the part: slab 100 x 100 x 20, edges rounded 10; pocket 80 x 80; corners rounded 22; rim 2
P, RO, RC, RB, TOP = 40.0, 10.0, 22.0, 2.0, 20.0
A = (-(P - RC), P - RC)          # the corner round's axis, for the corner at (-40, 40)
RS = RC + RB                     # the ball centres' radius about it
TS = math.acos((P - A[1]) / RS)  # where the ball leaves the outer round for the cap
ZC = TOP - RO + math.sqrt((RO - RB) ** 2 - RB ** 2)  # the straight rim's ball centre height

add("file.new", name="Rim round past a corner round's cap that comes to a point",
    width=W, height=H, units="Points", backgroundContents="white", created=1796774400)
rect(0, 0, W, H, fill="#ffffff")
text(40, 45, "A 2 mm rim round where the pocket's walls stand on the outer rounds' tangent lines", 20, "Bold")
text(40, 72, "Slab 100 x 100 x 20, every edge rounded 10; pocket 80 x 80 through it; its corners "
     "rounded 22; the rim round 2 along the walls' top. One corner, at (-40, 40). To scale.", 12)

# ---- left panel: plan view of the corner ---------------------------------------------
S1 = 12.0
ox, oy = 640.0, 130.0  # page point of (x, y) = (-10, 52)


def plan(x, y):
    return ox + S1 * (x + 10.0), oy + S1 * (52.0 - y)


def polar(r, th):
    return A[0] - r * math.sin(th), A[1] + r * math.cos(th)


text(40, 118, "Plan view, looking down", 14, "Bold")
# the outer rounds' bands (grey): y in [40, 50] and x in [-50, -40]
corner = [plan(-40 - RO * math.sin(math.pi / 2 * i / 30), 40 + RO * math.cos(math.pi / 2 * i / 30))
          for i in range(31)]
line([plan(-10, 40), plan(-10, 50)] + corner + [plan(-50, 10), plan(-40, 10), plan(-40, 40)],
     None, 0.0, closed=True, fill=PALE_GREY)
line([plan(-10, 50)] + corner + [plan(-50, 10)], GREY, 1.0)
# the corner round's cap (flat, z = 20): between the arc r 22 and the lines y = 40, x = -40
arc = [plan(*polar(RC, math.pi / 2 * i / 90)) for i in range(91)]
cap = arc + [plan(-40, 40)]
line(cap, None, 0.0, closed=True, fill="#f6f1d8")
# the walls: y = 40 (x > -18), the arc, x = -40 (y < 18)
line([plan(-10, 40), plan(-18, 40)] + arc + [plan(-40, 18), plan(-40, 10)], BLACK, 2.0)
# the smooth seams between the cap and the outer rounds (the outer rounds' tangent lines)
line([plan(-18, 40), plan(-40, 40)], DARK, 1.5, [6, 4])
line([plan(-40, 40), plan(-40, 18)], DARK, 1.5, [6, 4])


def top_contact(th):
    """The rim round's contact on the top at angle th: on an outer round, else the cap."""
    x, y = polar(RS, th)
    if y > P:
        return x, P + (y - P) * RO / (RO - RB)
    if x < -P:
        return -P - (-P - x) * RO / (RO - RB), y
    return x, y


rail = [plan(-10, P + RB * RO / (RO - RB))] + \
       [plan(*top_contact(math.pi / 2 * i / 180)) for i in range(181)] + \
       [plan(-P - RB * RO / (RO - RB), 10)]
wall = [plan(-10, 40), plan(-18, 40)] + arc + [plan(-40, 18), plan(-40, 10)]
line(rail + list(reversed(wall)), BLUE, 0.0, closed=True, fill=PALE_BLUE)
line(rail, BLUE, 2.0)
# where the ball leaves the outer round for the cap, and back
for th in (TS, math.pi / 2 - TS):
    dot(*plan(*top_contact(th)), 5, RED)
# the Joins at the arc's ends
for p in (plan(-18, 40), plan(-40, 18)):
    dot(*p, 5, BLACK)
text(plan(-18, 40)[0] + 8, plan(-18, 40)[1] - 10, "V", 14, "Bold")

# labels
line([(plan(-18, 40)[0] + 4, plan(-18, 40)[1] - 4), (700, 150)], DARK, 1.0)
text(700, 140, "V: the rim meets the corner's arc. The cap", 12)
text(700, 156, "comes to a point here: the seam y = 40 leaves", 12)
text(700, 172, "V along the rim (the arc is tangent to it)", 12)
line([plan(-31, 40.2), (430, 150)], DARK, 1.0)
text(330, 130, "seam: cap | outer round (smooth)", 12)
line([plan(*top_contact(TS)), (700, 330)], DARK, 1.0)
text(705, 326, "23.6 degrees along the arc (acos 22/24) the", 12, color=RED)
text(705, 342, "ball rolls from the outer round onto the cap", 12, color=RED)
line([plan(-37.5, 37.5), (700, 420)], DARK, 1.0)
text(705, 416, "the corner round's flat cap (yellow), z = 20", 12)
line([plan(-12, 41.2), (700, 520)], DARK, 1.0)
text(705, 510, "the rim round (blue), from the wall to its contact", 12)
text(705, 526, "on the top: on the outer round past the arc's ends", 12)
text(705, 542, "and near them, on the cap in between", 12)
text(40, 668, "The outer rounds (grey) are tangent to the cap along the seams, so the top is", 12)
text(40, 684, "smooth there. Near V the cap is narrower than the ball reaches, so both rounds'", 12)
text(40, 700, "balls at V rest on the outer round: the rim's along all of its straight.", 12)

line([(1015, 100), (1015, 720)], GREY, 1.0)

# ---- right panel: the section through V, square to the rim (x = -18) ------------------
S2 = 26.0
ex, ez = 1050.0, 640.0  # page point of (y, z) = (38, 8)


def sec(y, z):
    return ex + S2 * (y - 38.0), ez - S2 * (z - 8.0)


text(1040, 118, "Section through V, square to the rim", 14, "Bold")
# the material: the outer round's half disc beside the wall, y >= 40
low = math.asin(-0.2)  # the section's bottom, z = 8
line([sec(40, 8), sec(40, 20)] + [sec(40 + RO * math.cos(t), 10 + RO * math.sin(t))
      for t in [math.pi / 2 - (math.pi / 2 - low) * i / 80 for i in range(81)]],
     DARK, 1.5, closed=True, fill=PALE_GREY)
text(sec(41.0, 9.0)[0], sec(41.0, 9.0)[1], "outer round, R 10", 12, color=DARK)
text(sec(38.2, 14)[0], sec(38.2, 14)[1], "wall", 12, color=DARK)
# the cap's plane carried past V (dashed): the plane the arc's round is defined on
line([sec(38, 20), sec(40, 20)], DARK, 1.0, [6, 4])
line([sec(40, 20), sec(45, 20)], RED, 1.0, [3, 3])
# the shared ball, on the wall and the outer round
circle(sec(42, ZC), S2 * RB, BLUE, 2.5, fill=PALE_BLUE)
dot(*sec(42, ZC), 3, BLUE)
dot(*sec(40, ZC), 4, BLACK)
dot(*sec(40 + RB * RO / (RO - RB), 10 + math.sqrt(60) * RO / (RO - RB)), 4, BLACK)
# main's ball for the arc's round, on the cap's plane carried on
circle(sec(42, TOP - RB), S2 * RB, RED, 1.5, [5, 4])
dot(*sec(42, TOP - RB), 3, RED)

line([(sec(42, ZC)[0] + 60, sec(42, ZC)[1] + 40), (1300, 560)], DARK, 1.0)
text(1250, 575, "the Join's one ball: on the", 12, "Bold", BLUE)
text(1250, 591, "wall and the outer round,", 12, color=BLUE)
text(1250, 607, "centre z = 17.746", 12, color=BLUE)
line([(sec(42, TOP - RB)[0] + 55, sec(42, TOP - RB)[1] - 45), (1320, 170)], DARK, 1.0)
text(1220, 150, "main: the arc's ball on the cap's", 12, "Bold", RED)
text(1220, 166, "plane carried on, z = 18: 0.254 off", 12, color=RED)
text(1040, 700, "main: the Join looked for the section's end on the seam,", 12, "Bold")
text(1040, 716, "which no rail crosses at V: refused (status 1001).", 12)
text(1040, 744, "this PR: the side where the cap comes to a point ends on", 12, "Bold")
text(1040, 760, "the outer round; the arc's round rolls onto the cap past", 12)
text(1040, 776, "23.6 degrees, its pieces ending on that ball.", 12)

text(40, 760, "Values from the solidcore-ops tests a_rim_round_on_the_outer_round_rolls_onto_"
     "the_corner_round_s_cap_partway and a_rim_round_round_a_pocket_that_runs_out_takes_its_tips.", 12)

add("text.fonts")
add("document.save", path=f"{OUT}/{NAME}.vectorcraft", format="vectorcraft", compress=False,
    preview=False, pdfCompatible=False, modified=1796774400)
add("document.export", path=f"{OUT}/{NAME}.png", format="png", scale=1.5, background="white",
    artboard=0)
json.dump(cmds, open(f"{OUT}/commands.json", "w"), indent=1)
print(len(cmds), "commands")
