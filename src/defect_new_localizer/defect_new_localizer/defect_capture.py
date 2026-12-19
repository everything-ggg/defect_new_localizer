"""缺陷检测节点（OpenCV）：稳健多项式照明拟合 + 残差 + 形态学 + 轮廓椭圆。

原理
----
理想圆柱表面的明暗是平滑的低阶函数。用 3 次多项式在圆柱内部拟合整体照明，
迭代剔除损伤点（残差大者），得到"无缺陷时应有的亮度"；残差即为损伤响应。
损伤在残差图上呈"上暗下亮"的双瓣结构，形态学闭运算合成整体后取最大连通域，
再用 cv2.fitEllipse 拟合椭圆。

订阅  <topic>            sensor_msgs/Image
发布  /defect/params     std_msgs/Float32MultiArray  [cx, cy, 长轴, 短轴, 角度]
      /defect/mask       sensor_msgs/Image           （可视化，可选）
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

try:
    import matplotlib
    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    _HAS_PLT = True
except Exception:
    _HAS_PLT = False


# ---------------------------------------------------------------- 算法
def segment_foreground(gray, margin=90, thr=6):
    """用左右边距估计逐行背景，差值分割出圆柱。"""
    left = np.median(gray[:, :margin], axis=1)
    right = np.median(gray[:, -margin:], axis=1)
    bg = (left + right) / 2.0
    m = (np.abs(gray - bg[:, None]) > thr).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = np.zeros_like(m)
    if cnts:
        cv2.drawContours(out, [max(cnts, key=cv2.contourArea)], -1, 255, -1)
    return out


def poly_residual(gray, valid, deg=3, iters=6):
    """稳健多项式拟合照明，返回残差图与噪声尺度。"""
    ys, xs = np.nonzero(valid)
    x = (xs - xs.mean()) / 200.0
    y = (ys - ys.mean()) / 200.0
    A = np.stack([(x ** i) * (y ** j)
                  for i in range(deg + 1) for j in range(deg + 1 - i)], axis=1)
    z = gray[ys, xs]
    w = np.ones_like(z)
    s = 1.0
    for _ in range(iters):
        coef, *_ = np.linalg.lstsq(A * w[:, None], z * w, rcond=None)
        res = z - A @ coef
        s = float(np.median(np.abs(res)) * 1.4826 + 1e-6)
        w = (np.abs(res) < 2.5 * s).astype(float)
    full = np.zeros_like(gray, dtype=np.float32)
    full[ys, xs] = res
    return full, s


def detect_defect(rgb, thresh=6.0, deg=3, close=13, min_area=100, erode=40):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    fg = segment_foreground(gray)
    # 腐蚀掉轮廓附近：圆柱边缘的明暗梯度会被误判为损伤（斜视角尤其明显）
    kk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (erode, erode))
    valid = cv2.erode(fg, kk) > 0
    if valid.sum() < 1000:
        return None
    res, sigma = poly_residual(gray, valid, deg=deg)
    m = ((np.abs(res) > thresh) & valid).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close, close))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cnts = [c for c in cnts if cv2.contourArea(c) > min_area]
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    # ================= [已停用] 椭圆拟合（缺陷形状改为任意轮廓） =================
    # (cx, cy), (w, h), ang = cv2.fitEllipse(c)
    # if w >= h:
    #     major, minor, ang_major = w, h, ang
    # else:
    #     major, minor, ang_major = h, w, (ang + 90.0) % 180.0
    # ============================ [/已停用] ================================
    # 改为保留任意形状轮廓 + 填充掩码
    filled = np.zeros_like(m)
    cv2.drawContours(filled, [c], -1, 255, -1)
    mom = cv2.moments(c)
    cx = mom["m10"] / max(mom["m00"], 1e-6)
    cy = mom["m01"] / max(mom["m00"], 1e-6)
    return dict(cx=float(cx), cy=float(cy), area_px=float(cv2.contourArea(c)),
                sigma=sigma, mask=filled, contour=c, residual=res,
                contours=cnts)


def smooth_closed_contour(pts, n=240, sigma=3.0):
    """把二维轮廓处理成平滑、连续、闭合的轮廓。

    输入 pts: (N,2) 边界点（任意起点/方向）
    输出 (n+1,2): 等弧长采样后的闭合轮廓，最后一个点 = 第一个点
    """
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if len(pts) < 8:
        return np.vstack([pts, pts[:1]]) if len(pts) else pts
    closed = np.vstack([pts, pts[:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    s_cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = s_cum[-1]
    if total <= 1e-9:
        return np.vstack([pts[:1], pts[:1]])
    t = np.linspace(0.0, total, n, endpoint=False)
    xs = np.interp(t, s_cum, closed[:, 0])
    ys = np.interp(t, s_cum, closed[:, 1])
    # 周期高斯平滑（首尾相接）
    k = int(max(1, round(3.0 * sigma)))
    w = np.exp(-0.5 * (np.arange(-k, k + 1) / sigma) ** 2)
    w /= w.sum()
    xs = np.convolve(np.concatenate([xs[-k:], xs, xs[:k]]), w, mode="same")[k:-k]
    ys = np.convolve(np.concatenate([ys[-k:], ys, ys[:k]]), w, mode="same")[k:-k]
    out = np.stack([xs, ys], axis=1)
    return np.vstack([out, out[:1]])


def draw_result(rgb, info):
    vis = rgb.copy()
    if info is None:
        return vis
    # ===== [已停用] 椭圆绘制 =====
    # cv2.ellipse(vis, ((info["cx"], info["cy"]),
    #                   (info["major"], info["minor"]), info["angle_deg"]),
    #             (255, 60, 60), 2)
    # ===== [/已停用] =====
    cv2.drawContours(vis, [info["contour"]], -1, (60, 220, 60), 1)
    cv2.drawMarker(vis, (int(round(info["cx"])), int(round(info["cy"]))),
                   (255, 0, 0), cv2.MARKER_CROSS, 14, 2)
    return vis


# ---------------------------------------------------------------- 节点
class DefectCapture(Node):
    def __init__(self, args):
        super().__init__("defect_capture")
        self.args = args
        self.saved = 0
        self.last = None
        self.last_rgb = None
        self.last_msg = None
        self.create_subscription(Image, args.topic, self.on_image, 10)
        self.pub = self.create_publisher(Float32MultiArray, "/defect/params", 10)
        # 周期重发最近一次结果：下游节点可能晚于本节点启动
        self.create_timer(0.5, self.republish)

    def republish(self):
        if self.last_msg is not None and self.args.republish:
            self.pub.publish(self.last_msg)

    def on_image(self, msg):
        if self.saved >= self.args.count:
            return
        w, h, step = msg.width, msg.height, msg.step
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        buf = buf[: h * step].reshape(h, step)
        rgb = buf[:, : w * 3].reshape(h, w, 3).copy()

        info = detect_defect(rgb, self.args.threshold, self.args.degree)
        os.makedirs(self.args.out, exist_ok=True)
        raw_path = os.path.join(self.args.out, "raw_%04d.png" % self.saved)
        cv2.imwrite(raw_path, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))

        if info is None:
            self.get_logger().warn("第 %d 帧未检出缺陷：%s" % (self.saved, raw_path))
            self.saved += 1
            return

        vis = draw_result(rgb, info)
        annot = os.path.join(self.args.out, "annot_%04d.png" % self.saved)
        cv2.imwrite(annot, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))

        msg_out = Float32MultiArray()
        # 椭圆参数已停用，改为 [cx, cy, area]
        msg_out.data = [info["cx"], info["cy"], info["area_px"]]
        self.last_msg = msg_out
        self.pub.publish(msg_out)

        rec = {k: info[k] for k in ("cx", "cy", "area_px", "sigma")}
        rec.update(index=self.saved, raw=os.path.basename(raw_path),
                   annotated=os.path.basename(annot))
        with open(os.path.join(self.args.out, "defects.jsonl"), "a") as f:
            f.write(json.dumps(rec) + "\n")

        self.get_logger().info(
            "缺陷 %d: 中心=(%.1f,%.1f) 面积=%d 轮廓点数=%d"
            % (self.saved, info["cx"], info["cy"], int(info["area_px"]),
               len(info["contour"])))
        self.last = info
        self.last_rgb = vis
        self.saved += 1


def show_result(vis, info):
    fig, ax = plt.subplots(figsize=(6.4, 5.2))
    ax.imshow(vis)
    ax.set_title("defect  center=(%.0f,%.0f)  area=%d px"
                 % (info["cx"], info["cy"], int(info["area_px"])),
                 fontsize=9)
    ax.axis("off")
    fig.tight_layout()
    try:
        fig.canvas.manager.window.wm_geometry("+60+50")
    except Exception:
        pass
    plt.show()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/camera/camera/image_raw")
    ap.add_argument("--out", default=os.path.expanduser("~/captures/defect"))
    ap.add_argument("--count", type=int, default=1)
    ap.add_argument("--threshold", type=float, default=6.0,
                    help="残差阈值（灰度级），噪声 sigma 约 0.7")
    ap.add_argument("--degree", type=int, default=3, help="照明拟合多项式阶数")
    ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--no-republish", dest="republish", action="store_false",
                    help="只发布一次，不周期重发")
    ap.add_argument("--stay", action="store_true",
                    help="采集完成后继续驻留并周期重发结果（供 launch 使用）")
    args, _ = ap.parse_known_args(argv)

    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    node = DefectCapture(args)
    node.get_logger().info("等待 %s ..." % args.topic)

    t0 = time.time()
    while rclpy.ok() and node.saved < args.count and time.time() - t0 < 120:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.get_logger().info("共保存 %d 帧 -> %s" % (node.saved, args.out))
    if args.stay:
        node.get_logger().info("驻留中，持续发布 /defect/params（Ctrl+C 退出）")
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)

    vis, info = node.last_rgb, node.last
    node.destroy_node()
    rclpy.try_shutdown()

    if vis is not None and not args.no_show:
        show_result(vis, info)
    return 0 if node.saved else 1


if __name__ == "__main__":
    sys.exit(main())
