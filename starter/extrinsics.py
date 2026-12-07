"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    centers = scan_centers(log.lidar, calib["pole_radius"])
    scan_times = log.lidar["scan_stamp"][centers["scan_id"]]
    in_segment = (scan_times >= t0) & (scan_times <= t1)
    lidar_ids = np.unique(centers["pole_id"][in_segment]).astype(int)
    lidar_centers = np.array([
        centers["c_L"][in_segment & (centers["pole_id"] == pole_id)].mean(axis=0)
        for pole_id in lidar_ids
    ], dtype=float)

    cam = log.camera
    cam_mask = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    camera_ids = np.unique(cam["pole_id"][cam_mask]).astype(int)
    common_ids = np.intersect1d(lidar_ids, camera_ids)
    if common_ids.size == 0:
        return {"pole_id": common_ids, "Z": np.empty(0), "du": np.empty(0), "dv": np.empty(0),
                "c_L": np.empty((0, 3)), "uv_cam": np.empty((0, 2))}

    c_L = np.array([lidar_centers[np.flatnonzero(lidar_ids == pid)[0]] for pid in common_ids])
    uv_cam = np.array([
        np.column_stack((cam["u"][cam_mask & (cam["pole_id"] == pid)],
                         cam["v"][cam_mask & (cam["pole_id"] == pid)])).mean(axis=0)
        for pid in common_ids
    ])
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_C = frames.transform(T_C_L, c_L)
    uv_lidar, valid = camera.project(calib["K"], p_C)
    common_ids, c_L, uv_cam, p_C, uv_lidar = (
        arr[valid] for arr in (common_ids, c_L, uv_cam, p_C, uv_lidar)
    )
    return {"pole_id": common_ids, "Z": p_C[:, 2], "du": uv_lidar[:, 0] - uv_cam[:, 0],
            "dv": uv_lidar[:, 1] - uv_cam[:, 1], "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, dtype=float)
    du = np.asarray(du, dtype=float)
    if Z.size < 2 or np.unique(Z).size < 2:
        raise ValueError("classify_offset requires at least two distinct depths")
    A = np.column_stack((np.ones(Z.size), 1.0 / Z))
    a, b = np.linalg.lstsq(A, du, rcond=None)[0]
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    kind = "rotation" if abs(d_m) < 0.01 else "translation" if abs(a) < 1.0 else "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta_deg, "d_m": d_m, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    residuals = pole_residuals(log, calib)
    if residuals["pole_id"].size == 0:
        raise ValueError("no common LiDAR/camera poles in the static segment")
    if init is None:
        init = classify_offset(residuals["Z"], residuals["du"], calib["K"][0, 0])

    theta_init = float(init["theta_deg"])
    d_init = float(init["d_m"])
    theta_coarse = np.linspace(theta_init - span_deg, theta_init + span_deg, 31)
    d_coarse = np.linspace(d_init - span_m, d_init + span_m, 31)
    T_B_L_initial = np.asarray(calib["T_B_L"], dtype=float)

    def evaluate(theta_deg, d_m):
        candidate = dict(calib)
        candidate["T_B_L"] = frames.make_T(
            frames.rot_z(np.radians(theta_deg)) @ T_B_L_initial[:3, :3],
            T_B_L_initial[:3, 3] + np.array([0.0, d_m, 0.0]),
        )
        T_C_L = frames.lidar_to_camera_T(candidate["T_B_L"], candidate["T_B_C"])
        p_C = frames.transform(T_C_L, residuals["c_L"])
        uv_hat, valid = camera.project(candidate["K"], p_C)
        if not np.all(valid):
            return float("inf")
        return camera.reprojection_rmse(residuals["uv_cam"], uv_hat)

    best = (float("inf"), theta_init, d_init)
    for theta in theta_coarse:
        for d_m in d_coarse:
            rms = evaluate(theta, d_m)
            if rms < best[0]:
                best = (rms, float(theta), float(d_m))

    theta_step = (theta_coarse[1] - theta_coarse[0]) / 10.0
    d_step = (d_coarse[1] - d_coarse[0]) / 10.0
    theta_fine = np.linspace(best[1] - 15 * theta_step, best[1] + 15 * theta_step, 31)
    d_fine = np.linspace(best[2] - 15 * d_step, best[2] + 15 * d_step, 31)
    for theta in theta_fine:
        for d_m in d_fine:
            rms = evaluate(theta, d_m)
            if rms < best[0]:
                best = (rms, float(theta), float(d_m))

    corrected = dict(calib)
    corrected["T_B_L"] = frames.make_T(
        frames.rot_z(np.radians(best[1])) @ T_B_L_initial[:3, :3],
        T_B_L_initial[:3, 3] + np.array([0.0, best[2], 0.0]),
    )
    info = {"theta_deg": best[1], "d_m": best[2],
            "rms_before_px": evaluate(0.0, 0.0), "rms_after_px": best[0]}
    return corrected, info
