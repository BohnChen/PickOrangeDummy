import re, numpy as np, sys
sys.path.insert(0, "/home/arduino/01_MyProject/PickOrangeDummy/scripts")
import instant_tap as it
import importlib.util
spec = importlib.util.spec_from_file_location("agx", "/home/arduino/01_MyProject/PickOrangeDummy/scripts/arm_goto_xyz.py")
agx = importlib.util.module_from_spec(spec); spec.loader.exec_module(agx)
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

pairs = []; joints_last = None
for line in open("/tmp/cal2.log", encoding="utf-8", errors="ignore"):
    m = re.search(r"关节=\[([^\]]+)\]", line)
    if m:
        try: joints_last = [float(x) for x in m.group(1).split(",")]
        except ValueError: joints_last = None
    m = re.search(r"第 (\d+) 点: base=\[([^\]]+)\] cam=\[([^\]]+)\]", line)
    if m and joints_last is not None:
        base = np.array([float(x) for x in m.group(2).split(",")])
        cam = np.array([float(x) for x in m.group(3).split(",")])
        pairs.append((np.array(joints_last), base, cam))

q = np.array([agx.fw_to_model_rad(p[0]) for p in pairs])
B = np.array([p[1] for p in pairs]); A = np.array([p[2] for p in pairs])

def fk_T(qq):
    T = np.eye(4)
    for M, ang in zip([it.T_BASE_J1, it.T_J1_J2, it.T_J2_J3, it.T_J3_J4, it.T_J4_J5, it.T_J5_J6], qq):
        T = T @ M @ it.get_rot_z(ang)
    return T
Rt = np.array([fk_T(qq)[:3, :3] for qq in q])

def fit(A, B, Rt, loss="linear", fscale=0.01):
    cA = A.mean(0); cB = B.mean(0)
    H = (A - cA).T @ (B - cB)
    U, S, Vt = np.linalg.svd(H); R0 = Vt.T @ U.T
    if np.linalg.det(R0) < 0: Vt[2, :] *= -1; R0 = Vt.T @ U.T
    t0 = cB - R0 @ cA
    def unpack(x): return R.from_rotvec(x[:3]), x[3:6], x[6:9]
    def resid(x):
        Rm, t, d = unpack(x)
        return ((Rm.apply(A) + t) - (B + Rt @ d)).ravel()
    x0 = np.concatenate([R.from_matrix(R0).as_rotvec(), t0, [0, 0, 0]])
    sol = least_squares(resid, x0, loss=loss, f_scale=fscale, max_nfev=3000)
    return sol.x, np.linalg.norm(resid(sol.x).reshape(-1, 3), axis=1)

x, res = fit(A, B, Rt, loss="soft_l1", fscale=0.05)
keep = res < 0.05
print("keep:", keep.sum(), "/", len(res), "| 剔除:", np.where(~keep)[0] + 1)
x, res = fit(A[keep], B[keep], Rt[keep])
Rm, t, d = R.from_rotvec(x[:3]), x[3:6], x[6:9]
print("t =", np.round(t, 4).tolist())
print("rpy =", np.round(Rm.as_euler("xyz"), 4).tolist())
print("d =", np.round(d, 4).tolist(), "|d|=", round(float(np.linalg.norm(d)), 3))
print("residuals mm:", np.round(res*1000, 1).tolist(), "max=", round(float(res.max()*1000), 1))

T_bf_bl = np.eye(4); T_bf_bl[:3, 3] = [0.600, 0.040, 0.202]
T_bf_bl[:3, :3] = R.from_euler("z", np.pi).as_matrix()
T_bl_opt = np.eye(4); T_bl_opt[:3, :3] = Rm.as_matrix(); T_bl_opt[:3, 3] = t
R_link_opt = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
T_link_opt_inv = np.eye(4); T_link_opt_inv[:3, :3] = R_link_opt.T
T_bf_link = T_bf_bl @ T_bl_opt @ T_link_opt_inv
print("=== d435i_link in base_footprint ===")
print("xyz:", np.round(T_bf_link[:3, 3], 4).tolist())
print("rpy:", np.round(R.from_matrix(T_bf_link[:3, :3]).as_euler("xyz"), 4).tolist())
