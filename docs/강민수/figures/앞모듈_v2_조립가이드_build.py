"""앞 모듈 v2 조립 가이드 페이지를 만든다. 실행: python 앞모듈_v2_조립가이드_build.py  → 앞모듈_v2_조립가이드.html  (cadquery 필요)

- ../cad/v2/front_module_v2.py 의 형상을 삼각형으로 나눠 HTML 안에 넣는다. 다른 위치의 CAD를 쓰려면 폴더를 인자로 준다.
- three.js r128(MIT)을 cdnjs에서 받아 같이 넣는다. 만들어진 HTML은 인터넷 없이도 열린다.
- 단계 설명과 화면은 같은 폴더의 앞모듈_v2_조립가이드_template.html 에 있다.
옴니휠·모터·나사·와셔·스토퍼는 단순하게 그린 확인용 형상이다.
"""
import sys, json, math, base64, pathlib, urllib.request
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else str(HERE.parent / "cad" / "v2"))
import front_module_v2 as F

THREE_URL = "https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"

def mesh(key, wp, tol=0.12, ang=0.4):
    V, T, n = [], [], 0
    for f in wp.faces().vals():                 # 면마다 꼭짓점을 따로 두어 모서리가 또렷하게 보이게 한다
        v, t = f.tessellate(tol, ang)
        V.append(np.array([p.toTuple() for p in v])); T.append(np.array(t) + n); n += len(v)
    assert n < 65536
    q = np.round(np.concatenate(V) * 100).astype("<i2"); t = np.concatenate(T).astype("<u2")   # 1/100 mm 정수
    return dict(k=key, p=base64.b64encode(q.tobytes()).decode(), i=base64.b64encode(t.tobytes()).decode())

def pair(f): return f(F.GUIDE_Z[0]).union(f(F.GUIDE_Z[1]))
def bearing(x): return F.cylx(4.5, x, x + 4, F.A0, 0).cut(F.cylx(2, x - 1, x + 5, F.A0, 0))
def screw(x): return F.cylz(1.5, -13.2, -8.2, x, F.MY).union(F.cylz(2.75, -8.2, -6.7, x, F.MY))

# 아래 나사는 위치와 길이를 보여 주는 단순 형상이다. 덮개 나사는 유닛 0 자리의 1개만 만들고 화면에서 120도씩 돌려 그린다.
def m2_radial(ang, r_out, length, z): return F.radial(1.0, r_out - length, r_out, ang, z).union(F.radial(1.9, r_out, r_out + 1.3, ang, z))
def m2_cap(ang, length):
    x, y = 5.75 * math.sin(math.radians(ang)), 5.75 * math.cos(math.radians(ang))
    return F.cylz(1.0, F.Z_FRONT - length, F.Z_FRONT, x, y).union(F.cylz(1.9, F.Z_FRONT, F.Z_FRONT + 1.3, x, y))
def on_axle(local, turn): return local.rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), turn).translate((F.MX, F.A0, 0))
def wheel_screw_local():
    g = math.radians(180.0 / F.WHEEL_Z); c, s = math.cos(g), math.sin(g)
    return F.cq.Workplane("XY").add(F.cq.Solid.makeCylinder(1.5, 3, F.cq.Vector(2 * c, 2 * s, 0), F.cq.Vector(c, s, 0)))
# 웜휠은 이 간격의 배수로 돌려도 맞물림이 같다. 멈춤나사가 위(창 쪽)에 가장 가까운 각도를 고른다.
WG_TURN = max((F.WHEEL_PHASE + 360.0 / F.WHEEL_Z * i for i in range(F.WHEEL_Z)), key=lambda t: on_axle(wheel_screw_local(), t).val().Center().y)

if __name__ == "__main__":
    P, B, sp = F.PRINT, F.bought_moving(), F.spacer()
    shapes = dict(base=P["base"](), cap=P["front_cap"](), cover=P["cover"](), slider=P["slider"](), hub=P["hub"](), wspacer=P["wheel_spacer"](), wheel=B["wheel"],
                  wormwheel=on_axle(F.wormwheel_local(), WG_TURN), worm=F.worm(), axle=B["axle"], brgB=bearing(F.PLATE_B[0]), brgC=bearing(F.PLATE_C[0]),
                  bush=B["bushing"], motor=B["motor"], rods=pair(lambda z: F.cyly(2, F.ROD_Y0, F.ROD_TOP, 0, z)),
                  stop=pair(lambda z: F.cyly(3.5, F.ROD_TOP - 2, F.ROD_TOP, 0, z).cut(F.cyly(2, F.ROD_TOP - 3, F.ROD_TOP + 1, 0, z))),
                  spacer=sp.union(sp.translate((0, 0, F.GUIDE_Z[1] - F.GUIDE_Z[0]))),
                  washer=F.cylz(5.25, -6.45, -5.45, F.MX, F.MY).cut(F.cylz(2.1, -7, -5, F.MX, F.MY)),
                  screws=screw(F.MX - 8.5).union(screw(F.MX + 8.5)),
                  setW=F.cylx(1.5, F.MX + 1.5, F.MX + 4.5, F.MY, -3), setG=on_axle(wheel_screw_local(), WG_TURN),
                  setH=F.cyly(1.5, F.A0 + 2, F.A0 + 5, -17, 0),
                  covR=m2_radial(F.SCREW_ANG[0], F.TRI_RV, 14, F.Z_REAR + 1.5), covA=m2_radial(F.SCREW_ANG[0], F.TRI_RV, 14, F.Z_FRONT - 1.5),
                  covB=m2_radial(F.SCREW_ANG[1], 45.0, 12, F.Z_FRONT - 1.5), capS=m2_cap(F.JOINT_ANG, 8).union(m2_cap(F.JOINT_ANG + 180, 8)))
    data = "[\n" + ",\n".join(json.dumps(mesh(k, s)) for k, s in shapes.items()) + "\n]"
    req = urllib.request.Request(THREE_URL, headers={"User-Agent": "Mozilla/5.0"})
    three = urllib.request.urlopen(req, timeout=30).read().decode("utf-8")
    html = (HERE / "앞모듈_v2_조립가이드_template.html").read_text(encoding="utf-8")
    assert html.count("/*__THREE__*/") == 1 and html.count("/*__DATA__*/null") == 1
    out = HERE / "앞모듈_v2_조립가이드.html"
    out.write_text(html.replace("/*__THREE__*/", three).replace("/*__DATA__*/null", data), encoding="utf-8", newline="\n")
    print(f"saved {out.name}: {out.stat().st_size / 1e6:.2f} MB")
