#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两视图缺陷定位节点（Gazebo 单目相机 + 双视图三角测量）

流程
----
1. 全景预拍（r=overview_r, 正对轴线）→ 残差检测 → 由像素质心反推出缺陷的粗略方位与高度
2. 在缺陷方位 ± sep/2 各拍一张近图（r=view_r，均瞄准缺陷所在高度）
3. 两张图各自做残差检测（椭圆拟合已停用）→ 掩码 / 轮廓，先发布轮廓叠加图
4. 立体校正 → 只在掩码内做块匹配 → 视差 → 三角测量
5. 输出轮廓点的 (X,Y,Z)、沿光轴深度、到相机距离；RViz 发布圆柱模型 + 缺陷轮廓

注意：三角测量不使用圆柱模型参数（不用射线-圆柱求交）；
      圆柱参数只在第 1 步把全景图里的缺陷像素“钉”到圆柱面上做粗对准。
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

from .defect_capture import detect_defect, draw_result, smooth_closed_contour


# ------------------------------------------------------------------ 几何工具
def look_at(pos, target, up=(0.0, 0.0, 1.0)):
    """OpenGL 约定 camera-to-world：相机看 -Z，+Y 向上。"""
    p = np.asarray(pos, dtype=np.float64)
    t = np.asarray(target, dtype=np.float64)
    f = t - p
    f /= np.linalg.norm(f)
    up = np.asarray(up, dtype=np.float64)
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-8:
        r = np.cross(f, np.array([0.0, 1.0, 0.0]))
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    m = np.eye(4)
    m[:3, 0] = r
    m[:3, 1] = u
    m[:3, 2] = -f
    m[:3, 3] = p
    return m


def pixel_ray(c2w, K, u, v):
    fx, fy, cx, cy = K
    d = np.array([(u - cx) / fx, -(v - cy) / fy, -1.0])
    d /= np.linalg.norm(d)
    d = c2w[:3, :3] @ d
    return c2w[:3, 3].copy(), d / np.linalg.norm(d)


def ray_cyl_hit(o, d, R, zmin, zmax):
    """射线与圆柱 x^2+y^2=R^2 的交点（取正面）。"""
    a = d[0] ** 2 + d[1] ** 2
    b = 2.0 * (o[0] * d[0] + o[1] * d[1])
    c = o[0] ** 2 + o[1] ** 2 - R * R
    if a < 1e-12:
        return None
    disc = b * b - 4.0 * a * c
    if disc < 0:
        return None
    sq = math.sqrt(disc)
    for t in ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)):
        if t <= 0:
            continue
        z = o[2] + t * d[2]
        if zmin - 1e-6 <= z <= zmax + 1e-6:
            return o + t * d
    return None


# ------------------------------------------------------------------ 节点
class TwoViewLocator(Node):
    def __init__(self, args):
        super().__init__("two_view_locator")
        self.args = args
        self.latest = None
        self.frames_seen = 0
        self.info = None
        self.prev_img = None
        self.cargs = {"R": args.cyl_r}
        self.create_subscription(Image, args.topic, self.on_image, 10)
        self.create_subscription(CameraInfo, args.info_topic, self.on_info, 10)

        # depth 要 >= 3 条（轮廓 / 网格 / 中心），否则后启动的 RViz 只能拿到最后一条
        qos = QoSProfile(depth=16,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.marker_pub = self.create_publisher(Marker, "/defect_marker", qos)
        self.image_pub = self.create_publisher(Image, "/defect/contour_image", qos)

    # ---------- 订阅 ----------
    def on_image(self, msg):
        w, h, step = msg.width, msg.height, msg.step
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        buf = buf[: h * step].reshape(h, step)
        self.latest = buf[:, : w * 3].reshape(h, w, 3).copy()
        self.frames_seen += 1

    def on_info(self, msg):
        self.info = msg

    def spin_until(self, cond, timeout):
        t0 = self.get_clock().now()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if cond():
                return True
            if (self.get_clock().now() - t0).nanoseconds / 1e9 > timeout:
                return False
        return False

    def teleport(self, pos, pitch, yaw):
        cmd = ["gz", "model", "-m", self.args.model,
               "--pose-x=%.5f" % pos[0], "--pose-y=%.5f" % pos[1],
               "--pose-z=%.5f" % pos[2],
               "--pose-R=0", "--pose-P=%.5f" % pitch, "--pose-Y=%.5f" % yaw]
        subprocess.run(cmd, check=False, capture_output=True)

    def capture(self, name, pos, target):
        """把相机移到 pos 瞄准 target，等新帧稳定后返回图像与 c2w。"""
        yaw = math.atan2(target[1] - pos[1], target[0] - pos[0])
        pitch = -math.atan2(target[2] - pos[2],
                            math.hypot(target[0] - pos[0], target[1] - pos[1]))
        self.teleport(pos, pitch, yaw)
        time.sleep(self.args.settle)
        before = self.frames_seen
        prev = None if self.prev_img is None else self.prev_img.copy()

        def changed():
            if self.latest is None or self.frames_seen < before + 3:
                return False
            if prev is None:
                return True
            d = float(np.abs(self.latest.astype(np.int16) - prev.astype(np.int16)).mean())
            return d > 0.8

        ok = self.spin_until(changed, self.args.timeout)
        img = self.latest.copy()
        self.prev_img = img
        return img, look_at(pos, target), ok

    # ---------- 主流程 ----------
    def run(self):
        if not self.spin_until(lambda: self.info is not None and self.latest is not None, 60.0):
            self.get_logger().error("等不到相机数据（%s）" % self.args.topic)
            return 1

        fx, fy, cx, cy = (self.info.k[0], self.info.k[4],
                          self.info.k[2], self.info.k[5])
        K = (fx, fy, cx, cy)
        Kmat = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        w, h = self.info.width, self.info.height
        self.log("内参 fx=%.2f fy=%.2f cx=%.2f cy=%.2f  %dx%d" % (fx, fy, cx, cy, w, h))

        # 清空输出目录
        if os.path.isdir(self.args.out):
            for nm in os.listdir(self.args.out):
                p = os.path.join(self.args.out, nm)
                try:
                    shutil.rmtree(p) if os.path.isdir(p) else os.remove(p)
                except OSError:
                    pass
        os.makedirs(self.args.out, exist_ok=True)

        R = self.cargs["R"]
        zmin = self.args.z_min
        zmax = self.args.z_max
        mid = 0.5 * (zmin + zmax)

        # ---------- 1. 全景预拍 ----------
        pos_ov = (self.args.overview_r, 0.0, mid)
        tgt_ov = (0.0, 0.0, mid)
        img_ov, c2w_ov, ok = self.capture("overview", pos_ov, tgt_ov)
        self.save("overview.png", img_ov)
        det_ov = detect_defect(img_ov, self.args.threshold, self.args.degree)
        if det_ov is None:
            self.get_logger().error("全景图未检出缺陷，无法确定拍摄方位")
            return 1
        self.save("overview_contour.png", draw_result(img_ov, det_ov))

        o, d = pixel_ray(c2w_ov, K, det_ov["cx"], det_ov["cy"])
        hit = ray_cyl_hit(o, d, R, zmin, zmax)
        if hit is not None:
            az = math.atan2(hit[1], hit[0])
            z_def = float(hit[2])
        else:
            # 兜底：直接按像素在画面中的偏移估计
            az = 0.0
            z_def = mid
            self.get_logger().warn("全景射线未命中圆柱，方位/高度用默认值")
        self.log("全景检出缺陷：像素(%.1f,%.1f) → 粗略方位 %.1f°，高度 %.3f m"
                 % (det_ov["cx"], det_ov["cy"], math.degrees(az), z_def))

        # ---------- 2. 两位姿近拍 ----------
        sep = math.radians(self.args.sep_deg)
        tgt = (0.0, 0.0, z_def)
        pos_a = (self.args.view_r * math.cos(az - sep / 2.0),
                 self.args.view_r * math.sin(az - sep / 2.0), z_def)
        pos_b = (self.args.view_r * math.cos(az + sep / 2.0),
                 self.args.view_r * math.sin(az + sep / 2.0), z_def)
        img_a, c2w_a, ok_a = self.capture("view_a", pos_a, tgt)
        img_b, c2w_b, ok_b = self.capture("view_b", pos_b, tgt)
        self.save("view_a.png", img_a)
        self.save("view_b.png", img_b)
        self.log("两位姿实拍：A=(%.3f,%.3f,%.3f) B=(%.3f,%.3f,%.3f) 基线 %.3f m"
                 % (pos_a + pos_b + (float(np.linalg.norm(np.array(pos_a) - np.array(pos_b))),)))

        # ---------- 3. 两图缺陷检测（椭圆拟合已停用）----------
        det_a = detect_defect(img_a, self.args.threshold, self.args.degree)
        det_b = detect_defect(img_b, self.args.threshold, self.args.degree)
        if det_a is None:
            self.get_logger().error("近拍 A 未检出缺陷")
            return 1
        smooth_a = smooth_closed_contour(det_a["contour"], n=240, sigma=3.0)
        vis_a = draw_result(img_a, det_a)
        cv2.drawContours(vis_a,
                         [np.rint(smooth_a[:-1]).astype(np.int32).reshape(-1, 1, 2)],
                         -1, (0, 255, 255), 2)
        self.save("view_a_contour.png", vis_a)
        self.publish_image(vis_a)
        if det_b is not None:
            self.save("view_b_contour.png", draw_result(img_b, det_b))
        else:
            self.get_logger().warn("近拍 B 未检出缺陷（只用于匹配）")
        self.log("检测：A 面积 %d px / 轮廓 %d 点；B %s"
                 % (int(det_a["area_px"]), len(det_a["contour"]),
                    "面积 %d px" % int(det_b["area_px"]) if det_b is not None else "未检出"))

        # ---------- 4. 立体校正 + 掩码内匹配 + 三角测量 ----------
        mask = (det_a["mask"] > 127)
        res = self.stereo(img_a, img_b, c2w_a, c2w_b, Kmat, (w, h))
        rect_w, rect_h, rect_a, rect_b, R1, Q, disp_full, best, unique, P1 = res
        cv2.imwrite(os.path.join(self.args.out, "rect_a.png"),
                    np.clip(rect_a, 0, 255).astype(np.uint8))
        cv2.imwrite(os.path.join(self.args.out, "rect_b.png"),
                    np.clip(rect_b, 0, 255).astype(np.uint8))

        # 掩码重映射到校正图，并稍微膨胀一点（轮廓正好压在掩码边界上）
        m1x, m1y = cv2.initUndistortRectifyMap(
            Kmat, None, R1, P1, (w, h), cv2.CV_32FC1)
        mask_rect = cv2.remap(mask.astype(np.uint8) * 255, m1x, m1y,
                              cv2.INTER_NEAREST) > 127
        mask_rect = cv2.dilate(mask_rect.astype(np.uint8),
                               np.ones((5, 5), np.uint8)) > 0

        # 置信度：唯一性 + 代价不超过掩码内中位数的 2.5 倍
        good = mask_rect & (disp_full > 0) & (unique > 1.12)
        if mask_rect.sum() > 50:
            med = float(np.median(best[mask_rect]))
            good &= (best < 2.5 * med)
        # 若缺陷区域纹理太弱导致严格置信度过滤后几乎没有点，
        # 退回较宽松的门限（保证轮廓还能算出来）
        if good.sum() < 200:
            good2 = mask_rect & (disp_full > 0) & (unique > 1.03)
            if mask_rect.sum() > 50:
                good2 &= (best < 4.0 * med)
            if good2.sum() > good.sum():
                good = good2
                self.log("严格置信度通过点太少(%d)，放宽到 %d 点"
                         % (int(mask_rect.sum()), int(good.sum())))
        self.log("匹配置信：掩码 %d px，通过 %d px（唯一性>1.12 且代价<2.5×中位数）"
                 % (int(mask_rect.sum()), int(good.sum())))
        # 连续视差场：在 good 区域内做归一化平滑（边缘不掺入无效值），
        # 供轮廓采样用，避免单点视差跳变导致三维轮廓毛刺
        _k = self.args.smooth_k
        _w = cv2.blur(good.astype(np.float32), (_k, _k))
        _d = cv2.blur((disp_full * good).astype(np.float32), (_k, _k))
        disp_s = np.where(_w > 1e-6, _d / np.maximum(_w, 1e-6), disp_full)

        # 平滑闭合轮廓（去掉重复的闭合点）
        contour = smooth_a[:-1].astype(np.float64)

        # 全部缺陷像素（仅用于统计/输出，不用于显示）
        yy, xx = np.nonzero(good)
        disp_all = disp_full[yy, xx]
        valid_all = disp_all > 0
        pts_all = self.unproject(disp_all, xx.astype(float), yy.astype(float),
                                 Q, valid_all)

        # 校正坐标系 → 相机 A 坐标系(OpenCV) → 世界
        RcvA = c2w_a[:3, :3] @ np.diag([1.0, -1.0, -1.0])
        C_A = c2w_a[:3, 3]
        fwd = RcvA[:, 2]

        def to_world(pts_rect):
            if len(pts_rect) == 0:
                return np.zeros((0, 3)), np.zeros(0), np.zeros(0)
            x_cv = (R1.T @ pts_rect.T).T
            P = (RcvA @ x_cv.T).T + C_A
            depth = x_cv[:, 2]
            dist = np.linalg.norm(P - C_A, axis=1)
            return P, depth, dist

        Pa, da, dista = to_world(pts_all[valid_all])
        det_a["contour"] = contour.copy()
        valid_c = np.ones(len(contour), dtype=bool)

        # ---------- 轮廓三维：用内部缺陷点拟合光滑二次曲面，轮廓射线与它求交 ----------
        Pc = np.zeros((0, 3))
        dc = np.zeros(0)
        distc = np.zeros(0)
        if len(Pa) >= 30:
            Xv = (RcvA.T @ (Pa - C_A).T).T
            x, y, z = Xv[:, 0], Xv[:, 1], Xv[:, 2]
            A = np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], axis=1)
            w = np.ones_like(z)
            coef = None
            for _ in range(4):
                coef, *_ = np.linalg.lstsq(A * w[:, None], z * w, rcond=None)
                res = z - A @ coef
                s_sig = np.median(np.abs(res)) * 1.4826 + 1e-6
                w = (np.abs(res) < 2.5 * s_sig).astype(float)
            c0, c1, c2, c3, c4, c5 = coef
            dx = (contour[:, 0] - cx) / fx
            dy = (contour[:, 1] - cy) / fy
            qa = c3 * dx * dx + c4 * dx * dy + c5 * dy * dy
            qb = c1 * dx + c2 * dy - 1.0
            qc = c0
            disc = qb * qb - 4.0 * qa * qc
            z_exp = float(np.median(z))
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (-qb + np.sqrt(np.maximum(disc, 0.0))) / (2.0 * qa)
                t2 = (-qb - np.sqrt(np.maximum(disc, 0.0))) / (2.0 * qa)
                tlin = -qc / qb
            t = np.where(np.abs(qa) > 1e-12,
                         np.where(np.abs(t1 - z_exp) <= np.abs(t2 - z_exp), t1, t2),
                         tlin)
            good_t = np.isfinite(t) & (t > 0.01) & (t < 5.0)
            t = np.where(good_t, t, z_exp)
            P_cv = np.stack([t * dx, t * dy, t], axis=1)
            Pc = (RcvA @ P_cv.T).T + C_A
            dc = P_cv[:, 2]
            distc = np.linalg.norm(P_cv, axis=1)

        self.log("轮廓：%d 点（二次曲面拟合 UV 求交）；全掩码有效点：%d 个（掩码 %d px）"
                 % (len(contour), int(valid_all.sum()), int(mask_rect.sum())))
        if len(Pa) > 0:
            rr_all = np.hypot(Pa[:, 0], Pa[:, 1])
            self.log("全部缺陷点：半径均值 %.1f mm（真值 %.1f），z 范围 %.3f~%.3f m"
                     % (rr_all.mean() * 1000.0, R * 1000.0,
                        Pa[:, 2].min(), Pa[:, 2].max()))

        if len(Pc) > 0:
            self.log("轮廓点统计：距离 %.3f~%.3f m（均值 %.3f），光轴深度 %.3f~%.3f m"
                     % (distc.min(), distc.max(), distc.mean(), dc.min(), dc.max()))
            rr = np.hypot(Pc[:, 0], Pc[:, 1])
            self.log("校验（仅参考）：3D 点到轴线半径均值 %.1f mm（真值 %.1f mm）"
                     % (rr.mean() * 1000.0, R * 1000.0))

        # ---------- 5. 发布可视化 ----------
        self.publish_markers(Pc, valid_c, contour)
        self.write_result(K, w, h, pos_ov, c2w_ov, pos_a, pos_b, c2w_a, c2w_b,
                          az, z_def, det_a, Pc, dc, distc, Pa)

        # 留出时间让 RViz 收到 latched 消息
        hold = self.args.hold
        if hold > 0:
            t0 = self.get_clock().now()
            while rclpy.ok() and (self.get_clock().now() - t0).nanoseconds / 1e9 < hold:
                rclpy.spin_once(self, timeout_sec=0.2)
        return 0

    # ---------- 立体 ----------
    def stereo(self, img_a, img_b, c2w_a, c2w_b, Kmat, size):
        M = np.diag([1.0, -1.0, -1.0])
        RcvA = c2w_a[:3, :3] @ M
        RcvB = c2w_b[:3, :3] @ M
        C_A, C_B = c2w_a[:3, 3], c2w_b[:3, 3]
        R_rel = RcvB.T @ RcvA
        T_rel = RcvB.T @ (C_A - C_B)
        w, h = size
        zero = np.zeros((1, 4), dtype=np.float64)
        _rect = cv2.stereoRectify(Kmat, zero, Kmat, zero, (w, h), R_rel, T_rel,
                                  flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        R1, R2, P1, P2, Q = _rect[0], _rect[1], _rect[2], _rect[3], _rect[4]
        m1x, m1y = cv2.initUndistortRectifyMap(Kmat, None, R1, P1, (w, h), cv2.CV_32FC1)
        m2x, m2y = cv2.initUndistortRectifyMap(Kmat, None, R2, P2, (w, h), cv2.CV_32FC1)
        ga = cv2.cvtColor(img_a, cv2.COLOR_RGB2GRAY).astype(np.float32)
        gb = cv2.cvtColor(img_b, cv2.COLOR_RGB2GRAY).astype(np.float32)
        rect_a = cv2.remap(ga, m1x, m1y, cv2.INTER_LINEAR)
        rect_b = cv2.remap(gb, m2x, m2y, cv2.INTER_LINEAR)
        f_rect = float(P1[0, 0])
        b = float(np.linalg.norm(T_rel))
        dmax = int(min(w - 1, max(16, f_rect * b / 0.15)))
        dmin = max(1, int(f_rect * b / 0.60))
        self.log("立体：基线 %.3f m，f_rect %.1f，视差搜索 [%d, %d]"
                 % (b, f_rect, dmin, dmax))

        win = self.args.win
        a0 = rect_a - cv2.blur(rect_a, (win, win))
        b0 = rect_b - cv2.blur(rect_b, (win, win))
        best = np.full(rect_a.shape, np.inf, dtype=np.float32)
        best2 = np.full(rect_a.shape, np.inf, dtype=np.float32)
        disp = np.zeros(rect_a.shape, dtype=np.float32)
        for d in range(dmin, dmax):
            shifted = np.zeros_like(b0)
            shifted[:, d:] = b0[:, :rect_b.shape[1] - d]
            cost = cv2.blur(np.abs(a0 - shifted), (win, win))
            better = cost < best
            best2 = np.where(better, best, np.minimum(best2, cost))
            best = np.where(better, cost, best)
            disp[better] = d
        unique = best2 / (best + 1e-6)
        return w, h, rect_a, rect_b, R1, Q, disp, best, unique, P1

    def unproject(self, disp, u, v, Q, valid):
        """视差+像素 → 校正相机坐标系 3D 点（OpenCV 约定）。"""
        n = len(disp)
        pts = np.zeros((n, 3), dtype=np.float64)
        if n == 0:
            return pts
        X = np.stack([u, v, disp, np.ones(n)], axis=1)
        P = (Q @ X.T).T
        with np.errstate(divide="ignore", invalid="ignore"):
            P[:, :3] /= P[:, 3:4]
        pts[valid] = P[valid, :3]
        return pts

    # ---------- 输出 ----------
    def log(self, s):
        self.get_logger().info(s)

    def save(self, name, rgb):
        cv2.imwrite(os.path.join(self.args.out, name),
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))

    def publish_image(self, rgb):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        msg.height, msg.width = rgb.shape[:2]
        msg.encoding = "bgr8"
        msg.step = msg.width * 3
        msg.data = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).tobytes()
        self.image_pub.publish(msg)

    def publish_markers(self, Pc, valid_c, contour):
        now = self.get_clock().now().to_msg()

        # 1) 缺陷轮廓（3D 折线）
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = now
        m.ns, m.id, m.type, m.action = "defect", 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.0016
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.15, 1.0
        m.pose.orientation.w = 1.0
        # 末尾补首点，使折线闭合
        if len(Pc) > 0:
            Pc = np.vstack([Pc, Pc[:1]])
        # 显示时沿径向外移 8 mm，避免贴在网格表面被遮挡（只影响显示）
        disp_pts = []
        for p in Pc:
            rr = math.hypot(p[0], p[1])
            if rr > 1e-9:
                disp_pts.append((p[0] + 0.008 * p[0] / rr,
                                 p[1] + 0.008 * p[1] / rr, p[2]))
            else:
                disp_pts.append((p[0], p[1], p[2]))
        m.points = [Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
                    for q in disp_pts]
        self.marker_pub.publish(m)

        # 2) 圆柱模型（网格）
        mesh = Marker()
        mesh.header.frame_id = "world"
        mesh.header.stamp = now
        mesh.ns, mesh.id, mesh.type, mesh.action = "cylinder", 1, \
            Marker.MESH_RESOURCE, Marker.ADD
        mesh.mesh_resource = self.args.mesh
        mesh.pose.position.z = self.args.cyl_z0 + 0.0
        mesh.pose.orientation.w = 1.0
        mesh.scale.x = mesh.scale.y = mesh.scale.z = 1.0
        mesh.color.r, mesh.color.g, mesh.color.b, mesh.color.a = 0.72, 0.76, 0.82, 1.0
        self.marker_pub.publish(mesh)

    def write_result(self, K, w, h, pos_ov, c2w_ov, pos_a, pos_b, c2w_a, c2w_b,
                     az, z_def, det, Pc, dc, distc, Pa):
        out = {
            "image_size": [w, h],
            "K": [float(x) for x in K],
            "overview": {"pos": [float(x) for x in pos_ov],
                         "c2w": c2w_ov.tolist()},
            "views": {
                "a": {"pos": [float(x) for x in pos_a], "c2w": c2w_a.tolist()},
                "b": {"pos": [float(x) for x in pos_b], "c2w": c2w_b.tolist()}},
            "defect": {"azimuth_deg": math.degrees(az), "z_m": float(z_def),
                       "area_px": float(det["area_px"]),
                       "centroid_px": [float(det["cx"]), float(det["cy"])]},
            "contour_points": [
                {"u": float(u), "v": float(v), "x": float(P[0]), "y": float(P[1]),
                 "z": float(P[2]), "depth_z": float(dz), "distance": float(ds)}
                for (u, v), P, dz, ds in zip(det["contour"].reshape(-1, 2), Pc, dc, distc)
            ],
            "all_points": Pa.tolist(),
        }
        with open(os.path.join(self.args.out, "result.json"), "w") as f:
            json.dump(out, f, indent=2, ensure_ascii=False,
                      default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="orbit_camera")
    ap.add_argument("--topic", default="/orbit/camera/image_raw")
    ap.add_argument("--info-topic", default="/orbit/camera/camera_info")
    ap.add_argument("--out", default=os.path.expanduser("~/captures/two_view"))
    ap.add_argument("--overview-r", type=float, default=0.50)
    ap.add_argument("--view-r", type=float, default=0.28)
    ap.add_argument("--sep-deg", type=float, default=20.0)
    ap.add_argument("--cyl-r", type=float, default=0.05)
    ap.add_argument("--mesh",
                    default="package://defect_new_localizer/models/"
                            "defect_cylinder/meshes/irregular_visual.stl",
                    help="RViz 中显示的圆柱网格（与 Gazebo 用的一致）")
    ap.add_argument("--z-min", type=float, default=0.02)
    ap.add_argument("--z-max", type=float, default=0.22)
    ap.add_argument("--cyl-z0", type=float, default=0.02)
    ap.add_argument("--threshold", type=float, default=6.0)
    ap.add_argument("--degree", type=int, default=3)
    ap.add_argument("--win", type=int, default=7)
    ap.add_argument("--smooth-k", type=int, default=25,
                    help="视差连续场的归一化平滑核大小（奇数）")
    ap.add_argument("--settle", type=float, default=1.5)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--hold", type=float, default=60.0)
    args, _ = ap.parse_known_args(argv)
    args.cargs = {"R": args.cyl_r}

    rclpy.init(args=None)
    node = TwoViewLocator(args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
