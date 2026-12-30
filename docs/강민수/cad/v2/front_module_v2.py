"""앞 모듈 v2 CAD — 내경 120 시연 기준(C202 + 스페이서 9), 내경 100~120 호환 구조. 단위 mm.
덮개: 2026-11-24부터 삼각 외피(cover). 이전 원통 덮개는 cover_round 로 남겨 두고 STL·STEP만 함께 낸다.

좌표: Z = 배관 길이 방향(앞이 +). 유닛 좌표 x = 접선, y = 반지름. 유닛 k 는 Z 축으로 120k 도 회전.
배치 근거: ../../2026-11-20-앞모듈_v2_호환_검토.md, 그림: ../../figures/2026-11-21-앞모듈_배치도_v2.png
실행: python front_module_v2.py            → stl/, step/, check_results.txt (cadquery 필요, 수 분)
      python front_module_v2.py --no-check → 출력만
"""
import sys, math, itertools, json, pathlib
import cadquery as cq

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- 치수 ----------------
R_PIPE = 60.0; WR = 19.05; WW = 23.0; A0 = R_PIPE - WR        # 바퀴 축 높이 40.95 (내경 120 접촉)
GEAR_M = 1.0; WORM_D1 = 12.0; WHEEL_Z = 16; WORM_STARTS = 2   # 출력 웜기어: 모듈 1.0, 두 줄 웜(피치원 Ø12), 웜휠 16T → 1:8
GEAR_RATIO = WHEEL_Z / WORM_STARTS                            # 감속비 8 (2026-12-21 한 줄 1:16 → 두 줄 1:8. WORM_STARTS = 1 이면 이전 형상)
WORM_LEAD = math.atan(WORM_STARTS * GEAR_M / WORM_D1)         # 웜 리드각 rad (두 줄 9.46°, 한 줄 4.76°)
WORM_L = 10.0; WHEEL_B = 5.5; GEAR_BL = 0.10                  # 웜 길이, 웜휠 폭, 이 두께를 줄여 만든 백래시
WORM_RA = WORM_D1 / 2 + GEAR_M; WHEEL_RA = GEAR_M * WHEEL_Z / 2 + GEAR_M   # 이끝 반지름 7, 9
WHEEL_PHASE = 10.0                                            # 맞물림 위상(deg): 겹침 0 인 구간(9.5~10.5)의 가운데 [계산]. 한 줄 웜일 때는 17.5
CD = (WORM_D1 + GEAR_M * WHEEL_Z) / 2; MX = 25.0              # 웜 축간 14, 모터 옆 오프셋
MY = A0 - CD                                                  # 모터 축 높이 26.95
M_FACE = -9.5                                                 # FIT0522 장착면. 웜(z -5~5)을 D축(장착면 +4.5~14.5)에 직접
Z_GB, Z_CAN, Z_ENC = M_FACE - 23, M_FACE - 54, M_FACE - 63    # FIT0522 [도면]
PLUG = 10.0                                                   # 엔코더 뒤 플러그·전선 공간 [가정]
Z_FRONT = 23.0; FC_T = 3.0                                    # 앞판 z 20~23 (바퀴 앞끝 19.05와 0.95 띄움)
Z_REAR = Z_ENC - PLUG - 3.0                                   # 뒷판 뒷면 -85.5
PLATE_R = 37.0; COV_RI, COV_RO = 37.0, 39.0                   # 앞·뒷판 Ø74, 이전 원통 덮개 Ø78 (두께 2)
GUIDE_Z = (-26.0, -41.0); SEAT_Y = 9.0; SPACER = 9.0          # 가이드봉 z, 스프링 받침, 스페이서(내경 120 설정)
ROD_Y0, ROD_TOP = 4.5, 47.0                                   # 가이드봉 Ø4 반지름 4.5~47 (길이 42.5), 끝 스토퍼 2
EAR_OFF, EAR_H = 10.95, 12.0                                  # 귀 아랫면 = 축 높이 - 10.95, 귀 높이 = LM4UU 길이 12
EAR_W = 6.0                                                   # 귀 반폭 (구멍 반지름 4.05 + 벽 1.95)
E0 = A0 - EAR_OFF                                             # 설치 상태 귀 아랫면 30
BRG_R, BRG_W, BUSH_R = 4.55, 4.0, 4.05                        # 684ZZ(4×9×4, 2026-12-15 구매) Ø9.1 구멍·폭, 리니어 볼부시 LM4UU(4×8×12 [판매]) Ø8 구멍
BRG_Y0, BRG_Y1 = A0 - 6.5, A0 + 6.0                           # 지지판 B·C 높이: 베어링 아래 벽 2.0, 위 벽 1.5 (684ZZ 전에는 A0-5 ~ A0+5.05)
PLATE_B, PLATE_C = (13.0, 21.5), (28.0, 28.0 + BRG_W)         # 지지판 B (바퀴 쪽, 베어링 자리 깊이 4.1), C (웜휠 바깥, 두께 = 베어링 폭)
M_SCREW = (16.0, 18.0)                                        # 모터 M3 2개 간격 범위 → 긴 구멍 [미확인]
C202_LMIN = 9.09
D_SOLID = (C202_LMIN + EAR_OFF + SEAT_Y + SPACER) - A0        # 스프링 한계 변위 -2.91
D_MIN, D_MAX = -12.0, 3.0                                     # 기구 행정 (내경 100 -2 ~ 이음부 +1)
D_JOINT = 61.9 - WR - A0                                      # 내경 123.8 이음부 1.9
D_CHECK = (D_MIN, -10.0, D_SOLID, 0.0, D_JOINT, D_MAX)
WHEEL_PLATE = 8.0                                             # 옴니휠 알루미늄 판 바깥면 (폭 가운데에서). 롤러(11.5)보다 3.5 안쪽 [제조사 STEP]
BOLT_PCD_R, BOLT_R, BOLT_H = 6.0, 1.9, 2.0                    # 바퀴에 원래 끼워져 있는 M2 렌치볼트 4개: 머리 Ø3.8 × 2 [일반 규격, 실측 전]
NUT_R, NUT_H = 2.31, 3.0                                      # 반대쪽 M2 너트: 모서리 지름 4.62, 높이 3 [제조사 STEP]
HUB_R, HUB_SLOT_R, HUB_SLOT_X = 7.5, 2.1, 11.6                # 허브 바퀴 쪽 반지름(롤러 안쪽에 들어감), 볼트 머리 홈 반폭, 홈 바닥 위치
WSP_R, WSP_R2, WSP_GAP = 3.5, 2.6, 0.1                        # 바퀴 스페이서 바깥 반지름, 베어링 안쪽 고리에 닿는 끝 반지름, 틈
AXLE_X1 = 32.0                                                # 바퀴 축 끝 = 지지판 C 바깥면 (x -19.5 ~ 32, 길이 51.5)
COV_RI_IN = 35.0                                              # 원통 덮개 안쪽 보강: 부품이 지나지 않는 곳은 반지름 35까지 채움 (두께 4)
TRI_PSI = 72.0                                                # 삼각 외피 평면의 법선 각 (deg). 유닛 0 바퀴 방향 = 90°, 그 모터 쪽 = 0° 방향
TRI_VTX = TRI_PSI - 60                                        # 꼭짓점 방향 12° = 유닛 사이 빈 자리 (레일이 서는 곳)
TRI_D, TRI_RV, TRI_T = 39.5, 47.0, 3.0                        # 평면까지 거리, 꼭짓점 둥근 부분 반지름, 벽 두께
TRI_EDGE = 1.5; WIN_R = 3.0                                   # 레일의 모터 쪽 가장자리 최소 두께, 창 모서리 둥글림
WIN_X0, WIN_X1 = -19.5 - 1.0, MX + 14.75 + 1.0                # 창 폭: 허브·축 끝 ~ 모터 받침(반지름 14.75), 여유 1씩 (-20.5 ~ 40.75)
WIN_ZR = Z_ENC - PLUG - 1.0                                   # 창 뒤끝 = 플러그 끝 + 여유 1 (-83.5)
WIN_ZE = GUIDE_Z[1] - EAR_W - 1.0                             # 가운데 창 뒤끝 = 뒤쪽 귀 + 여유 1 (-48)
WIN_ZG = 11.0                                                 # 가운데 창 앞끝 = 웜휠·허브(반지름 9) + 여유 1 + 모서리 둥글림 몫 1
WIN_XE = -EAR_W - 1.0 - 0.9                                   # 귀 구간 창의 허브 쪽 끝 = 귀 + 여유 1 + 모서리 둥글림 몫 0.9 (-7.9)
WIN_XG = MX + WORM_RA + 1.0                                   # 웜기어 구간 창의 모터 쪽 끝 = 웜 이끝 + 여유 1 (33)
WIN_ZW = -(WR + 1.0) - 0.95                                   # 바퀴·허브 구간 창 뒤끝 = 바퀴 뒤끝 + 여유 (-21)
WIN_ZM = -6.5 + 1.0                                           # 모터 구간 창 앞끝 = 모터 고정판 앞면 + 여유 1 (-5.5)
JOINT_ANG = 79.0                                              # 관절 연결 나사·앞판 나사 각 (유닛 사이, deg)
SCREW_ANG = (-25.0, 45.0)                                     # 덮개 고정 M2 각 (유닛마다 앞뒤 2개씩)
# 슬라이더 (2026-12-21 보강): 뒤끝(z -47)을 바닥에 놓고 세워서 출력한다. 위로 갈수록 단면이 줄기만 하도록 잡았다.
SAD_X0, SAD_X1 = 13.0, 33.0                                   # 안장 폭: 바퀴 옆면(11.5)에서 1.5 띄움 ~ 이전 모터 위 막대 끝
SAD_Y0, SAD_TOP = MY + 8.05, MY + 16.0                        # 안장 왼쪽 벽 아래끝 35 (그 아래는 벽이 2 mm보다 얇아짐), 윗면 42.95 (이전 막대 윗면)
SAD_Z0, PLATE_Z1 = GUIDE_Z[1] - EAR_W, -6.5                   # 안장·귀 뒤끝 -47, 모터 고정판 앞면
SEAT_RO, FIN_Z1 = 14.75, -13.0                                # 모터 옆 벽 바깥 반지름 (두께 2), 오른쪽 벽 앞끝 (창 앞 모서리 둥글림을 피함)
LEDGE = BRG_Y1 - SAD_TOP                                      # 지지판 B·C 가 안장 윗면보다 높은 만큼 (4.0) → 45° 받침으로 메움

# ---------------- 기본 형상 ----------------
def box(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def cylz(r, z0, z1, x=0, y=0): return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))
def cylx(r, x0, x1, y, z): return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))
def cyly(r, y0, y1, x, z): return cylz(r, 0, y1 - y0).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, y0, z))
def rotz(s, deg): return s.rotate((0, 0, 0), (0, 0, 1), deg)
def tube(ro, ri, z0, z1): return cylz(ro, z0, z1).cut(cylz(ri, z0 - 1, z1 + 1))
def radial(r, y0, y1, ang, z): return rotz(cyly(r, y0, y1, 0, z), -ang)       # 유닛 각 ang 방향 반지름 구멍
def prim(p):
    t = p[0]
    if t == "box": return box(*p[1:])
    if t == "cylz": return cylz(*p[1:])
    if t == "cylx": return cylx(*p[1:])
    if t == "cyly": return cyly(*p[1:])
def swept(p, d0, d1, c):
    """y 방향으로 d0~d1 움직일 때 지나는 공간 + 여유 c."""
    t = p[0]
    if t == "box":
        _, x0, x1, y0, y1, z0, z1 = p; return box(x0 - c, x1 + c, y0 + d0 - c, y1 + d1 + c, z0 - c, z1 + c)
    if t == "cylz":
        _, r, z0, z1, x, y = p; r += c
        return cylz(r, z0 - c, z1 + c, x, y + d0).union(cylz(r, z0 - c, z1 + c, x, y + d1)).union(box(x - r, x + r, y + d0, y + d1, z0 - c, z1 + c))
    if t == "cylx":
        _, r, x0, x1, y, z = p; r += c
        return cylx(r, x0 - c, x1 + c, y + d0, z).union(cylx(r, x0 - c, x1 + c, y + d1, z)).union(box(x0 - c, x1 + c, y + d0, y + d1, z - r, z + r))
    if t == "cyly":
        _, r, y0, y1, x, z = p; return cyly(r + c, y0 + d0 - c, y1 + d1 + c, x, z)

# ---------------- 슬라이더 (유닛마다 1개, 출력) ----------------
def slider_prims():
    """슬라이더가 차지하는 공간을 상자·원통으로 감싼 것 (덮개 창 검사용). 실제 형상은 slider()."""
    return [("box", *PLATE_B, BRG_Y0, BRG_Y1, -9.5 - LEDGE, 6),          # 지지판 B: 바퀴 쪽 베어링 (+ 뒤 받침)
            ("box", *PLATE_C, BRG_Y0, BRG_Y1, -9.5 - LEDGE, 6),          # 지지판 C: 웜휠 바깥 베어링 (베어링 중심 간격 15)
            ("box", SAD_X0, SAD_X1, MY + 3.5, SAD_TOP, SAD_Z0, PLATE_Z1), # 안장 (모터 위를 덮는 몸통) + 앞 격벽
            ("cylz", 12.6, M_FACE, PLATE_Z1, MX, MY),                     # 모터 고정판 (원판)
            ("cylz", SEAT_RO, SAD_Z0, FIN_Z1, MX, MY),                    # 모터 옆 벽
            ("box", -EAR_W, 14, E0, E0 + EAR_H, SAD_Z0, GUIDE_Z[0] + EAR_W)]   # 귀 블록 (LM4UU 2개)
def slider():
    """한 덩어리 슬라이더. 모터 위 안장이 뼈대이고, 귀 블록·앞 격벽(모터 고정판)·지지판 B·C 가 모두 안장에 넓게 붙는다.
    2026-12-21 이전 형상은 얇은 판과 반원 받침이 0.1~0.5 mm 살로 이어져 서포트를 뗄 때 부러졌다 (고정판 가운데 단면 3 mm2)."""
    upper = box(MX - 20, MX + 20, MY, MY + 20, SAD_Z0, PLATE_Z1)
    s = box(SAD_X0, SAD_X1, SAD_Y0, SAD_TOP, SAD_Z0, PLATE_Z1)                           # 안장
    s = s.union(cylz(SEAT_RO, SAD_Z0, FIN_Z1, MX, MY).intersect(upper).intersect(box(MX, MX + 20, 0, 60, SAD_Z0, FIN_Z1)))          # 오른쪽 벽
    s = s.union(cylz(SEAT_RO, SAD_Z0, GUIDE_Z[0] + EAR_W, MX, MY).intersect(upper).intersect(box(MX - 20, MX, 0, 60, SAD_Z0, 0)))   # 왼쪽 벽 (바퀴 뒤까지만)
    s = s.union(box(-EAR_W, 14, E0, E0 + EAR_H, SAD_Z0, GUIDE_Z[0] + EAR_W))             # 귀 블록
    s = s.cut(cylz(12.75, Z_ENC - 1, M_FACE, MX, MY))                                   # 모터 자리 (0.25 여유)
    s = s.union(cylz(12.6, M_FACE, PLATE_Z1, MX, MY)).union(box(13, 21.5, MY + 3.5, SAD_Y0 + 0.1, M_FACE, PLATE_Z1))   # 모터 고정판 (원판) + 왼쪽 메움
    for x0, x1 in (PLATE_B, PLATE_C):                                                   # 지지판 B, C + 뒤쪽 45° 받침
        s = s.union(box(x0, x1, BRG_Y0, BRG_Y1, M_FACE, 6))
        s = s.union(cq.Workplane("YZ").polyline([(SAD_TOP, M_FACE), (SAD_TOP + LEDGE, M_FACE), (SAD_TOP, M_FACE - LEDGE)]).close().extrude(x1 - x0).translate((x0, 0, 0)))
    s = s.cut(cylx(WHEEL_RA + 0.6, 21.5, 28, A0, 0))                                    # 웜휠 자리 (B 와 C 사이, 여유 0.6)
    s = s.cut(cylx(BRG_R, PLATE_B[0] - 0.1, PLATE_B[0] + BRG_W + 0.1, A0, 0))           # 684ZZ (B): 바퀴 쪽 면에서 깊이 4.1
    s = s.cut(cylx(BRG_R, PLATE_C[0] - 0.1, PLATE_C[1] + 0.1, A0, 0)).cut(cylx(2.5, 12, 33, A0, 0))   # 684ZZ (C): 관통, 축 구멍 Ø5
    s = s.cut(cylz(4.5, M_FACE - 1, -6, MX, MY))                                        # 돌출부 Ø7 + 축
    for sx in (-1, 1):                                                                  # M3 긴 구멍 + 머리 자리(깊이 1.7)
        x0, x1 = sorted((MX + sx * M_SCREW[0] / 2, MX + sx * M_SCREW[1] / 2))
        for r, za in ((1.65, M_FACE - 1), (3.1, PLATE_Z1 - 1.7)):
            s = s.cut(cylz(r, za, -6, x0, MY)).cut(cylz(r, za, -6, x1, MY)).cut(box(x0, x1, MY - r, MY + r, za, -6))
    for gz in GUIDE_Z: s = s.cut(cyly(BUSH_R, E0 - 1, E0 + EAR_H + 1, 0, gz))           # LM4UU Ø8
    return s

# ---------------- 출력 웜기어 (모듈 1.0, 시제품용) ----------------
def _inv(a): return math.tan(a) - a
def _gear_profile(z, m, thin, alpha=math.radians(20)):
    rp = m * z / 2; rb = rp * math.cos(alpha); ra = rp + m; rf = rp - 1.25 * m
    half = math.pi / (2 * z) + _inv(alpha) - thin / rp; pts = []
    for i in range(z):
        th0 = 2 * math.pi * i / z; right = []
        for r in [rf] + ([rb] if rb > rf else []) + [rb + (ra - rb) * k / 10 for k in range(1, 11)]:
            a = math.acos(min(1, rb / r)) if r > rb else 0.0
            right.append((r, half - _inv(a)))
        for r, ang in right: pts.append((r * math.cos(th0 - ang), r * math.sin(th0 - ang)))
        for r, ang in reversed(right): pts.append((r * math.cos(th0 + ang), r * math.sin(th0 + ang)))
    return pts
def worm_local():
    """웜: 축 = z, 중심 원점. WORM_STARTS 줄 오른나사, 축 방향 모듈 1.0 (리드 = 줄 수 × 피치). 구멍은 FIT0522 D축(Ø4, 평면 3.5)용 D자."""
    p = math.pi * GEAR_M; rr = WORM_D1 / 2 - 1.25 * GEAR_M; t = math.tan(math.radians(20))
    w = lambda r: p / 4 - (r - WORM_D1 / 2) * t - GEAR_BL / 2
    z0 = -WORM_L / 2 - 2 * p; r0 = rr - 0.4
    pts = [(r0, z0 - w(r0)), (WORM_RA, z0 - w(WORM_RA)), (WORM_RA, z0 + w(WORM_RA)), (r0, z0 + w(r0))]
    helix = cq.Wire.makeHelix(pitch=WORM_STARTS * p, height=WORM_L + 4 * p, radius=r0, center=cq.Vector(0, 0, z0))
    th = cq.Workplane("XZ").polyline(pts).close().sweep(cq.Workplane("XY").add(helix), isFrenet=True)
    s = cylz(rr, -WORM_L / 2, WORM_L / 2)
    for i in range(WORM_STARTS):                                  # 줄마다 360 / 줄 수 만큼 돌려 놓는다
        s = s.union(rotz(th, 360.0 * i / WORM_STARTS).intersect(cq.Workplane("XY").box(40, 40, WORM_L)))
    bore = cylz(2.1, -WORM_L / 2 - 1, WORM_L / 2 + 1).cut(box(1.6, 3, -3, 3, -WORM_L / 2 - 1, WORM_L / 2 + 1))   # D자 구멍 (평면까지 1.6)
    s = s.cut(bore)
    return s.cut(cq.Workplane("YZ").circle(1.25).extrude(8).translate((1.2, 0, -3.0)))      # M3 무두 멈춤나사 파일럿 Ø2.5 → D 평면
def wormwheel_local():
    """웜휠: 축 = z, 중심 원점. 16T 헬리컬(비틀림각 = 웜 리드각)로 근사. Ø4 축 구멍 + M3 멈춤나사 파일럿."""
    rp = GEAR_M * WHEEL_Z / 2; beta = WORM_LEAD
    tw = math.degrees(WHEEL_B * math.tan(beta) / rp)
    g = cq.Workplane("XY").polyline(_gear_profile(WHEEL_Z, GEAR_M, GEAR_BL / 2)).close().twistExtrude(WHEEL_B, tw).translate((0, 0, -WHEEL_B / 2))
    g = g.cut(cylz(2.05, -WHEEL_B, WHEEL_B))
    gap = math.radians(180.0 / WHEEL_Z)                                                   # 이 사이 골 방향으로 멈춤나사
    return g.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.25, 10, cq.Vector(0, 0, 0), cq.Vector(math.cos(gap), math.sin(gap), 0))))
def worm(): return worm_local().translate((MX, MY, 0))
def wormwheel(): return wormwheel_local().rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), WHEEL_PHASE).translate((MX, A0, 0))

def hub():
    """바퀴 판에 닿고, 홈 4개가 바퀴의 M2 볼트 머리에 걸려 회전을 전한다 (추가 나사 없음). 축에는 M3 멈춤나사.
    2026-12-30 이전 형상(Ø18 플랜지 + M2 4개)은 바퀴의 구멍에 이미 볼트가 있고 판이 3.5 안쪽에 있어서 고정할 수 없었다."""
    h = cylx(HUB_R, -14.5, -WHEEL_PLATE, A0, 0).union(cylx(5, -19.5, -14.5, A0, 0)).cut(cylx(2.05, -20, -7, A0, 0))
    slot = cylx(HUB_SLOT_R, -HUB_SLOT_X, -7, A0 + BOLT_PCD_R, 0).union(box(-HUB_SLOT_X, -7, A0 + BOLT_PCD_R, A0 + 12, -HUB_SLOT_R, HUB_SLOT_R))
    for i in range(4): h = h.cut(slot.rotate((0, A0, 0), (1, A0, 0), 90 * i))
    return h.cut(cyly(1.3, A0, A0 + 6, -17, 0))
def wheel_spacer():
    """바퀴 가운데(x 8)와 베어링 B 안쪽 고리(x 13) 사이 링. 바퀴가 허브에서 빠지지 않게 막는다. 너트에 닿지 않는 굵기."""
    x1 = PLATE_B[0] - WSP_GAP
    return cylx(WSP_R, WHEEL_PLATE, x1 - 0.7, A0, 0).union(cylx(WSP_R2, x1 - 0.7, x1, A0, 0)).cut(cylx(2.05, WHEEL_PLATE - 1, x1 + 1, A0, 0))
def spacer(): return cyly(3.25, SEAT_Y, SEAT_Y + SPACER, 0, GUIDE_Z[0]).cut(cyly(2.15, SEAT_Y - 1, SEAT_Y + SPACER + 1, 0, GUIDE_Z[0]))

# ---------------- 구매품 (움직이는 것) ----------------
def fit0522():
    m = cylz(12.5, Z_GB, M_FACE, MX, MY).union(cylz(12.2, Z_CAN, Z_GB, MX, MY)).union(cylz(7, Z_ENC, Z_CAN, MX, MY))
    m = m.union(cylz(3.5, M_FACE, M_FACE + 2.5, MX, MY)).union(cylz(2, M_FACE + 2.5, M_FACE + 14.5, MX, MY).cut(box(MX + 1.5, MX + 3, MY - 3, MY + 3, M_FACE + 4.5, M_FACE + 15)))
    return m
def omni_wheel():
    """옴니휠: 롤러는 원통 외형으로 두고, 양옆의 들어간 자리(반지름 8, 깊이 3.5)와 볼트 머리·너트를 넣는다."""
    w = cylx(WR, -WW / 2, WW / 2, A0, 0)
    for x0, x1 in ((-WW / 2 - 1, -WHEEL_PLATE), (WHEEL_PLATE, WW / 2 + 1)): w = w.cut(cylx(8.0, x0, x1, A0, 0))
    for i in range(4):
        y, z = A0 + BOLT_PCD_R * math.cos(math.pi / 2 * i), BOLT_PCD_R * math.sin(math.pi / 2 * i)
        w = w.union(cylx(BOLT_R, -WHEEL_PLATE - BOLT_H, -WHEEL_PLATE + 1, y, z)).union(cylx(NUT_R, WHEEL_PLATE - 1, WHEEL_PLATE + NUT_H, y, z))
    return w
def bought_moving():
    b = None
    for x0 in (PLATE_B[0], PLATE_C[0]):                                                  # 684ZZ ×2 (플랜지 없음)
        r = cylx(4.5, x0, x0 + BRG_W, A0, 0).cut(cylx(2, x0 - 1, x0 + BRG_W + 1, A0, 0)); b = r if b is None else b.union(r)
    bush = None
    for gz in GUIDE_Z:
        r = cyly(4.0, E0, E0 + EAR_H, 0, gz).cut(cyly(2, E0 - 1, E0 + EAR_H + 1, 0, gz)); bush = r if bush is None else bush.union(r)
    # 웜·웜휠은 간섭 검사에서 이끝 원통(외곽)으로 본다. 실제 이 형상은 worm(), wormwheel()
    return dict(wheel=omni_wheel(), wormwheel=cylx(WHEEL_RA, MX - WHEEL_B / 2, MX + WHEEL_B / 2, A0, 0),
                worm=cylz(WORM_RA, -WORM_L / 2, WORM_L / 2, MX, MY),
                axle=cylx(2, -19.5, AXLE_X1, A0, 0), bearing=b, bushing=bush, motor=fit0522(), plug=cylz(7, Z_ENC - PLUG, Z_ENC, MX, MY))
def cutter_prims():
    # 허브는 2026-12-30 이전 외형(Ø18)으로 둔다. 새 허브는 그 안에 들어가므로 덮개 창은 바뀌지 않는다.
    return slider_prims() + [("cylx", WR, -WW / 2, WW / 2, A0, 0), ("cylx", 9, -14.5, -11.5, A0, 0), ("cylx", 5, -19.5, -14.5, A0, 0),
            ("cylx", WHEEL_RA, MX - WHEEL_B / 2, MX + WHEEL_B / 2, A0, 0), ("cylz", WORM_RA, -WORM_L / 2, WORM_L / 2, MX, MY), ("cylx", 2, -19.5, AXLE_X1, A0, 0),
            ("cylz", 12.5, Z_GB, M_FACE, MX, MY), ("cylz", 12.2, Z_CAN, Z_GB, MX, MY), ("cylz", 7, Z_ENC - PLUG, Z_CAN, MX, MY)]

# ---------------- 고정부 (출력) ----------------
def rods_unit():
    r = None
    for gz in GUIDE_Z:
        q = cyly(2, ROD_Y0, ROD_TOP, 0, gz).union(cyly(3.5, ROD_TOP - 2, ROD_TOP, 0, gz)); r = q if r is None else r.union(q)
    return r
def base():
    """뒷판 + 가운데 기둥 + 스프링 받침 블록 (한 덩어리 출력)."""
    s = cylz(PLATE_R, Z_REAR, Z_REAR + 3).union(cylz(7.5, Z_REAR + 3, Z_FRONT - FC_T))
    blk = cylz(13, -45, -20)
    for k in range(3): blk = blk.cut(rotz(box(-30, 30, SEAT_Y, 40, -46, -19), 120 * k))
    s = s.union(blk)
    for k in range(3):
        for gz in GUIDE_Z: s = s.cut(rotz(cyly(1.95, ROD_Y0, SEAT_Y + 0.5, 0, gz), 120 * k))   # 봉 압입, 깊이 4.5
        s = s.cut(rotz(box(MX - 5, MX + 5, 9, 45, Z_REAR - 1, Z_REAR + 4), 120 * k))          # 모터선 홈 (행정 범위)
        x, y = 22 * math.sin(math.radians(JOINT_ANG)), 22 * math.cos(math.radians(JOINT_ANG))
        s = s.cut(rotz(cylz(1.65, Z_REAR - 1, Z_REAR + 4, x, y), 120 * k))                   # 관절 연결 M3 (관절 미정)
        for ang in SCREW_ANG: s = s.cut(rotz(radial(0.8, PLATE_R - 6, PLATE_R + 1, ang, Z_REAR + 1.5), 120 * k))   # 덮개 M2 파일럿
    s = s.cut(cylz(4, Z_REAR - 1, Z_FRONT))                                                   # 배선 구멍 Ø8
    for ang in (JOINT_ANG, JOINT_ANG + 180):                                               # 앞판 고정 M2 파일럿 (기둥 벽)
        a = math.radians(ang); s = s.cut(cylz(0.8, Z_FRONT - FC_T - 8, Z_FRONT - FC_T + 1, 5.75 * math.sin(a), 5.75 * math.cos(a)))
    return s
def front_cap():
    s = cylz(PLATE_R, Z_FRONT - FC_T, Z_FRONT).cut(cylz(4, Z_FRONT - FC_T - 1, Z_FRONT + 1))
    for ang in (JOINT_ANG, JOINT_ANG + 180):
        a = math.radians(ang); s = s.cut(cylz(1.1, Z_FRONT - FC_T - 1, Z_FRONT + 1, 5.75 * math.sin(a), 5.75 * math.cos(a)))
    for k in range(3):
        for ang in SCREW_ANG: s = s.cut(rotz(radial(0.8, PLATE_R - 6, PLATE_R + 1, ang, Z_FRONT - 1.5), 120 * k))
    return s
D_INSERT = 40.0                                               # 유닛을 덮개 바깥에서 반지름 방향으로 끼워 넣는 경로까지 창에 포함
def cover_cutter(c=1.0):
    u = None
    for p in cutter_prims():
        q = swept(p, D_MIN, D_INSERT, c); u = q if u is None else u.union(q)
    for gz in GUIDE_Z:
        u = u.union(cyly(2 + 0.6, ROD_Y0, ROD_TOP + 1, 0, gz)).union(cyly(3.5 + 0.6, ROD_TOP - 2.6, ROD_TOP + 1, 0, gz))
    return u
COVER_INFO = {}
def tri_prism(d, rv, z0, z1, psi=None):
    """둥근 삼각 기둥: 세 평면(중심에서 d, 법선 psi + 120k) ∩ 원(rv)."""
    psi = TRI_PSI if psi is None else psi
    pts = [(2 * d * math.cos(math.radians(psi + 60 + 120 * k)), 2 * d * math.sin(math.radians(psi + 60 + 120 * k))) for k in range(3)]
    return cylz(rv, z0, z1).intersect(cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0)))
def window():
    """유닛 좌표의 창 (반지름 방향으로 뚫음). 구간마다 부품이 실제로 지나는 폭만큼만 뚫는다 (여유 1).
    뒤부터: 모터 폭 → 귀 + 모터 폭 → 허브 + 모터 폭 → 허브 + 웜기어 폭 → 바퀴 폭."""
    wx = WW / 2 + 1.0; wz = WR + 1.0
    w = box(MX - 13.5, WIN_X1, 0, 70, WIN_ZR, WIN_ZE + 2).union(box(WIN_XE, WIN_X1, 0, 70, WIN_ZE - 0.9, WIN_ZW + 2)).union(
        box(WIN_X0, WIN_X1, 0, 70, WIN_ZW, WIN_ZM)).union(box(WIN_X0, WIN_XG, 0, 70, WIN_ZM - 2, WIN_ZG)).union(box(-wx, wx, 0, 70, WIN_ZG - 2.5, wz))
    return w.edges("|Y").fillet(WIN_R).union(box(-wx, wx, 0, 70, wz - WIN_R - 1, wz))      # 바퀴 창 앞 모서리는 각지게 (바퀴 여유 확보)
def cover():
    """삼각 외피 (한 덩어리). 바깥 = 세 평면(TRI_D) ∩ 원(TRI_RV), 벽 두께 TRI_T. 양 끝 고리가 앞·뒷판(Ø74)을 감싼다.
    꼭짓점(둥근 모서리)은 유닛 사이 빈 자리에, 평면은 바퀴 유닛 쪽에 둔다. 유닛은 평면의 창으로 드나든다.
    창은 유닛마다 하나(window). 유닛 사이에는 꼭짓점을 따라 레일 세 줄이 남고, 레일은 안쪽을 채워 두껍게 한다.
    창이 실제 부품 경로(cover_cutter: 행정 + 끼우는 경로, 여유 1)를 모두 포함하는지 COVER_INFO 에 남긴다."""
    z0, z1 = Z_REAR + 3, Z_FRONT - FC_T
    cov = tri_prism(TRI_D, TRI_RV, Z_REAR, Z_FRONT).cut(cylz(COV_RI, Z_REAR - 1, Z_FRONT + 1))  # 양 끝 고리
    cov = cov.cut(tri_prism(TRI_D - TRI_T, TRI_RV - TRI_T, z0, z1))                              # 가운데는 벽 두께만 남김
    phi_a = math.degrees(math.acos(WIN_X1 / (TRI_RV - TRI_EDGE)))                                # 레일의 모터 쪽 가장자리 각 (두께 TRI_EDGE 인 곳)
    fill = tri_prism(TRI_D, TRI_RV, z0, z1).cut(cylz(COV_RI + 0.5, z0 - 1, z1 + 1))
    rail = fill.intersect(box(WIN_X1, 60, -40, 40, z0, z1)).intersect(rotz(box(-60, WIN_X0, 0, 70, z0, z1), 240)).intersect(rotz(box(30, 60, -40, 0, z0, z1), phi_a))
    for k in range(3): cov = cov.union(rotz(rail, 120 * k))                                      # 레일 안쪽 채움 (유닛 0 창과 옆 유닛 창 사이)
    w = window(); trim = rotz(box(30, 60, 0, 22, WIN_ZR, WIN_ZM), phi_a)                         # trim: 창 가장자리의 얇은 날을 잘라 냄
    for k in range(3): cov = cov.cut(rotz(w, 120 * k)).cut(rotz(trim, 120 * k))
    sol = cov.solids().vals()
    COVER_INFO["dropped_mm3"] = round(sum(x.Volume() for x in sol) - max(x.Volume() for x in sol), 1)
    cov = cq.Workplane("XY").add(max(sol, key=lambda x: x.Volume()))
    cut = cover_cutter()
    COVER_INFO["path_overlap_mm3"] = round(sum(x.Volume() for k in range(3) for x in cov.intersect(rotz(cut, 120 * k)).solids().vals()), 2)
    for k in range(3):                                            # 앞·뒷판 M2
        for ang in SCREW_ANG:
            for z in (Z_REAR + 1.5, Z_FRONT - 1.5): cov = cov.cut(rotz(radial(1.1, COV_RI - 1, TRI_RV + 1, ang, z), 120 * k))
    return cov
def cover_round():
    """[이전 덮개, 대안으로 남김] 한 덩어리 원통 덮개. 바깥 Ø78. 앞뒤 판을 감싸는 양 끝은 두께 2, 그 사이는 안쪽 반지름 35까지 채운 뒤
    움직이는 부품이 행정 전체에서 지나는 공간(+여유 1)과 가이드봉 자리를 잘라 창을 낸다."""
    cov = tube(COV_RO, COV_RI, Z_REAR, Z_FRONT).union(tube(COV_RO, COV_RI_IN, Z_REAR + 3, Z_FRONT - FC_T))
    cut = cover_cutter()
    for k in range(3): cov = cov.cut(rotz(cut, 120 * k))
    sol = cov.solids().vals()                                     # 창 사이에 떨어진 작은 조각은 버림 (본체만)
    cov = cq.Workplane("XY").add(max(sol, key=lambda s: s.Volume()))
    for k in range(3):
        for ang in SCREW_ANG:
            for z in (Z_REAR + 1.5, Z_FRONT - 1.5): cov = cov.cut(rotz(radial(1.1, COV_RI - 1, COV_RO + 1, ang, z), 120 * k))
    return cov
def cover_parts(): return [cover()]        # 그림 스크립트용

PRINT = dict(slider=slider, hub=hub, wheel_spacer=wheel_spacer, spacer=spacer, base=base, front_cap=front_cap, cover=cover, worm=worm_local, wormwheel=wormwheel_local)
QTY = dict(slider=3, hub=3, wheel_spacer=3, spacer=6, base=1, front_cap=1, cover=1, worm=3, wormwheel=3)
def gear_mesh_overlap(n=12):
    """실제 이 형상끼리 겹치는 부피(mm3). 웜을 한 바퀴(n 등분) 돌리며 웜휠을 감속비만큼 같이 돌렸을 때의 최댓값과,
    웜휠을 반 피치 어긋나게 놓았을 때의 겹침(비교용: 이가 서로 사이에 들어가 있다는 확인)."""
    wl, gl = worm_local(), wormwheel_local()
    f = lambda a, b: sum(s.Volume() for s in a.intersect(b).solids().vals())
    g = lambda ph: gl.rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), ph).translate((MX, A0, 0))
    run = max(f(rotz(wl, 360.0 * i / n).translate((MX, MY, 0)), g(WHEEL_PHASE + 360.0 * i / n / GEAR_RATIO)) for i in range(n))
    return round(run, 3), round(f(worm(), g(WHEEL_PHASE + 180.0 / WHEEL_Z)), 3)

# ---------------- 간섭 검사 ----------------
def vol(a, b):
    A, B = a.val().BoundingBox(), b.val().BoundingBox()
    if A.xmax <= B.xmin or B.xmax <= A.xmin or A.ymax <= B.ymin or B.ymax <= A.ymin or A.zmax <= B.zmin or B.zmax <= A.zmin: return 0.0
    return sum(s.Volume() for s in a.intersect(b).solids().vals())
def unit_parts(P, mv):
    return dict(slider=P["slider"], hub=P["hub"], wheel_spacer=P["wheel_spacer"], **mv)
def place(parts, k, d): return {n: rotz(p.translate((0, d, 0)), 120 * k) for n, p in parts.items()}
OK_PAIRS = [{"axle", "wheel"}, {"axle", "hub"}, {"axle", "wormwheel"}, {"axle", "bearing"}, {"worm", "motor"}, {"worm", "wormwheel"},
            {"bushing", "slider"}, {"motor", "plug"}]
def check(P, log):
    mv = bought_moving(); U = unit_parts(P, mv); bad = []
    def rec(tag, a, b, v):
        if v > 0.01: bad.append(dict(check=tag, a=a, b=b, mm3=round(v, 3)))
    for a, b in itertools.combinations(U, 2):                       # 유닛 내부
        if {a, b} not in OK_PAIRS: rec("unit", a, b, vol(U[a], U[b]))
    log(f"유닛 내부 검사 완료, 문제 {len(bad)}")
    fixed = dict(base=P["base"], front_cap=P["front_cap"], cover=P["cover"])
    for k in range(3): fixed[f"rods{k}"] = rotz(rods_unit(), 120 * k)
    sp = None
    for k in range(3):
        for gz in GUIDE_Z:
            q = rotz(P["spacer"].translate((0, 0, gz - GUIDE_Z[0])), 120 * k); sp = q if sp is None else sp.union(q)
    for d in D_CHECK:                                                 # 유닛 0 ↔ 고정부
        u0 = place(U, 0, d); F = dict(fixed)
        if d >= D_SOLID - 1e-6: F["spacers"] = sp                     # 내경 120 설정에서만 스페이서
        for n, p in u0.items():
            for fn, fp in F.items():
                if (n == "bushing" and fn == "rods0"): continue
                rec(f"d={d:.2f} u0↔fixed", n, fn, vol(p, fp))
        log(f"d={d:.2f} 고정부 검사 완료, 누적 문제 {len(bad)}")
    for d0, d1 in itertools.product(D_CHECK, D_CHECK):               # 유닛 0 ↔ 유닛 1 (대칭으로 나머지 쌍 대표)
        u0, u1 = place(U, 0, d0), place(U, 1, d1)
        for n0, p0 in u0.items():
            for n1, p1 in u1.items(): rec(f"d0={d0:.2f} d1={d1:.2f} u0↔u1", n0, n1, vol(p0, p1))
    log(f"유닛 사이 검사 완료, 누적 문제 {len(bad)}")
    return bad

if __name__ == "__main__":
    do_check = "--no-check" not in sys.argv
    lines = []
    def log(s): print(s, flush=True); lines.append(s)
    log(f"CadQuery {cq.__version__}, Python {sys.version.split()[0]}")
    log(f"모듈 길이 {Z_FRONT - Z_REAR:.1f}, 행정 d {D_MIN}~{D_MAX}, 스프링 한계 d {D_SOLID:.2f}, 이음부 d {D_JOINT:.2f}")
    P = {n: f() for n, f in PRINT.items()}
    log(f"덮개(삼각 외피): 버린 떨어진 조각 {COVER_INFO['dropped_mm3']} mm3, 창과 부품 경로(행정 + 끼우는 경로, 여유 1)의 겹침 {COVER_INFO['path_overlap_mm3']} mm3 (0 이어야 함)")
    (OUT / "stl").mkdir(exist_ok=True); (OUT / "step").mkdir(exist_ok=True)
    for old in ("cover_petal.stl", "cover_petal.step", "cover_tri.stl", "cover_tri.step"):   # 이전 이름의 덮개 파일 정리
        f = OUT / ("stl" if old.endswith("stl") else "step") / old
        if f.exists(): f.unlink()
    for n, p in P.items():
        sol = p.solids().size(); ok = p.val().isValid(); bb = p.val().BoundingBox()
        log(f"{n} ×{QTY[n]}: 솔리드 {sol}, 유효 {ok}, {bb.xlen:.1f} × {bb.ylen:.1f} × {bb.zlen:.1f} mm, {sum(s.Volume() for s in p.solids().vals())/1000:.1f} cm3")
        cq.exporters.export(p, str(OUT / "stl" / f"{n}.stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(p, str(OUT / "step" / f"{n}.step"))
    cr = cover_round()                                                 # 이전 원통 덮개: 파일만 함께 냄 (조립·검사에는 넣지 않음)
    log(f"cover_round (대안, 검사 제외): 솔리드 {cr.solids().size()}, 유효 {cr.val().isValid()}, {sum(s.Volume() for s in cr.solids().vals())/1000:.1f} cm3")
    cq.exporters.export(cr, str(OUT / "stl" / "cover_round.stl"), tolerance=0.02, angularTolerance=0.15)
    cq.exporters.export(cr, str(OUT / "step" / "cover_round.step"))
    asm = cq.Assembly(name="front_module_v2")
    col = dict(slider="lightskyblue", hub="khaki", wheel_spacer="khaki", wheel="royalblue", wormwheel="goldenrod", worm="goldenrod", axle="gray40", bearing="gray50",
               bushing="gray60", motor="gray70", plug="green", base="slategray", front_cap="gray80", petal="gray85", rods="gray30", spacer="plum")
    asm.add(P["base"], name="base", color=cq.Color(col["base"])); asm.add(P["front_cap"], name="front_cap", color=cq.Color(col["front_cap"]))
    asm.add(P["cover"], name="cover", color=cq.Color(col["petal"]))
    U = unit_parts(P, bought_moving())
    # 조립 STEP에는 웜·웜휠을 이끝 원통으로 넣는다 (실제 이 형상 3세트를 넣으면 파일이 11 MB가 됨). 이 형상은 worm.step, wormwheel.step
    m0, m1 = gear_mesh_overlap()
    log(f"웜기어 맞물림: 웜 한 바퀴(12위치) 최대 겹침 {m0} mm3, 반 피치 어긋난 위상 겹침 {m1} mm3 "
        f"(웜 {WORM_STARTS}줄, 감속 1:{GEAR_RATIO:g}, 리드각 {math.degrees(WORM_LEAD):.2f}°, 축간 {CD:.1f})")
    for k in range(3):
        asm.add(rotz(rods_unit(), 120 * k), name=f"rods{k}", color=cq.Color(col["rods"]))
        for i, gz in enumerate(GUIDE_Z): asm.add(rotz(P["spacer"].translate((0, 0, gz - GUIDE_Z[0])), 120 * k), name=f"spacer{k}_{i}", color=cq.Color(col["spacer"]))
        for n, p in place(U, k, 0).items(): asm.add(p, name=f"u{k}_{n}", color=cq.Color(col[n]))
    asm.save(str(OUT / "step" / "front_module_v2_assembly.step"))
    log("STL·STEP 저장 완료")
    if do_check:
        bad = check(P, log)
        log("간섭: " + ("없음" if not bad else json.dumps(bad, ensure_ascii=False)))
        (OUT / "check_results.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
