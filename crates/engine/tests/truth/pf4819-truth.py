# Independent volume of the rounded cone and its 0.12 inward closed shell (PF4819).
# Body K = frustum r2 (z=0) -> r1 (z=3) with its top rim rounded by a rolling-ball law r(phi);
# its inner parallel body (cavity) is the frustum moved in by t with the law r - t on the same
# centres (identity); this script integrates both volumes by meridian sections, the pocket at the
# rim = the corner triangle at the in-plane centre less the union of all balls' sections.
import math, sys
SQ10 = math.sqrt(10.0)
vals = [float(x) for x in sys.argv[1:4]] if len(sys.argv) > 3 else [0.14, 0.28, 0.14]
T = float(sys.argv[4]) if len(sys.argv) > 4 else 0.12

def law(phi):
    s = (phi / (2 * math.pi)) % 1.0
    if s <= 0.5:
        return vals[0] + (vals[1] - vals[0]) * s / 0.5
    return vals[1] + (vals[2] - vals[1]) * (s - 0.5) / 0.5

def centre(r):  # (rho, z) of the ball touching z=3 and the cone 3 rho + z = 6, inside
    zc = 3.0 - r
    return ((6.0 - zc - r * SQ10) / 3.0, zc)

def gl(n):  # Gauss-Legendre nodes/weights on [-1,1]
    xs, ws = [], []
    for i in range(1, n + 1):
        x = math.cos(math.pi * (i - 0.25) / (n + 0.5))
        for _ in range(100):
            p0, p1 = 1.0, x
            for k in range(2, n + 1):
                p0, p1 = p1, ((2 * k - 1) * x * p1 - (k - 1) * p0) / k
            dp = n * (x * p1 - p0) / (x * x - 1)
            dx = p1 / dp
            x -= dx
            if abs(dx) < 1e-16:
                break
        xs.append(x); ws.append(2 / ((1 - x * x) * dp * dp))
    return xs, ws
GX, GW = gl(24)

def quad(f, a, b, pieces):
    h = (b - a) / pieces; tot = 0.0
    for k in range(pieces):
        lo = a + k * h
        for x, w in zip(GX, GW):
            tot += w * f(lo + (x + 1) * h / 2) * h / 2
    return tot

ALPHA_C = math.atan2(3.0, 1.0)

def pocket(theta, t):
    r0 = law(theta) - t
    rc, zc = centre(law(theta))
    def s_cover(alpha):
        er, ez = math.sin(alpha), math.cos(alpha)
        def s_of(d):
            phi = theta + d
            rr = law(phi) - t
            pr, pz = centre(law(phi))
            # p = (rc + s er, 0, zc + s ez); ball centre (pr cos d, pr sin d, pz)
            dx, dy, dz = rc - pr * math.cos(d), -pr * math.sin(d), zc - pz
            b = er * dx + ez * dz
            c = dx * dx + dy * dy + dz * dz - rr * rr
            disc = b * b - c
            return -b + math.sqrt(disc) if disc >= 0 else -1.0
        best_d, best = 0.0, s_of(0.0)
        n = 80
        for i in range(-n, n + 1):
            d = 0.25 * i / n
            v = s_of(d)
            if v > best:
                best, best_d = v, d
        lo, hi = best_d - 0.25 / n, best_d + 0.25 / n
        g = (math.sqrt(5) - 1) / 2
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
        fa, fb = s_of(a), s_of(b)
        for _ in range(60):
            if fa > fb:
                hi, b, fb = b, a, fa
                a = hi - g * (hi - lo); fa = s_of(a)
            else:
                lo, a, fa = a, b, fb
                b = lo + g * (hi - lo); fb = s_of(b)
        return max(best, fa, fb, s_of(lo), s_of(hi))
    def ring(alpha):
        sF = min(r0 / math.cos(alpha), r0 / math.cos(ALPHA_C - alpha))
        sc = min(s_cover(alpha), sF)
        return rc * (sF ** 2 - sc ** 2) / 2 + math.sin(alpha) * (sF ** 3 - sc ** 3) / 3
    return quad(ring, 0.0, ALPHA_C, 8)

def frustum_moment(t):
    z0, z1 = t, 3.0 - t
    f = lambda z: ((6.0 - t * SQ10 - z) / 3.0) ** 2 / 2
    return quad(f, z0, z1, 2)

def volume(t, pieces=16):
    mf = frustum_moment(t) * 2 * math.pi
    p = quad(lambda th: pocket(th, t), 0.0, math.pi, pieces)  # law symmetric about pi
    return mf - 2 * p

vk = volume(0.0); vc = volume(T)
print(f"law {vals} t {T}: solid {vk:.9f} cavity {vc:.9f} hollow {vk - vc:.9f}")
