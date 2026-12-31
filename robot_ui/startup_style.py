"""Startup-only visual language; shared screens/dialog styles stay independent."""
from PyQt6.QtWidgets import QWidget

# IUH brand handbook colour specification:
# Dark Blue RGB(33, 64, 154), Yellow RGB(253, 185, 36), White RGB(255, 255, 255).
PALETTE = dict(bg="#f5f7fc", surface="#ffffff", ink="#21409a", muted="#526580",
               line="#d7e0ec", sidebar="#ffffff", blue="#21409a", yellow="#fdb924",
               blue_hover="#19327b", blue_tint="#f3f6ff", yellow_tint="#fff5db",
               red="#b42332", amber="#865d10")

STARTUP_STYLESHEET = """
QWidget#startup-root, QWidget#content-panel { background: %(bg)s; }
QWidget#startup-root { color: %(ink)s; font-family: "Noto Sans", "DejaVu Sans", sans-serif; font-size: 14px; }
QWidget#startup-root QLabel { background: transparent; color: %(ink)s; }
QWidget#left-panel { background: %(sidebar)s; border-right: 1px solid %(line)s; }
QWidget#left-panel QLabel#wordmark { color: %(blue)s; font-size: 22px; font-weight: 700; padding: 4px 8px 12px 8px; }
QWidget#left-panel QLabel#section-label { color: %(muted)s; font-size: 11px; padding: 8px 10px; }
QWidget#startup-root QPushButton { min-height: 44px; border: 1px solid %(line)s; border-radius: 8px; padding: 0 12px; background: white; color: %(ink)s; font-size: 14px; }
QWidget#startup-root QPushButton:hover { background: #eaf0fc; border-color: %(blue)s; }
QWidget#startup-root QPushButton:pressed { background: #dce7fc; }
QWidget#startup-root QPushButton:focus { border: 2px solid %(blue)s; }
QWidget#startup-root QPushButton:disabled { background: #e8edf4; color: #63738a; border-color: %(line)s; }
QWidget#left-panel QPushButton#mode-btn { background: transparent; color: %(muted)s; border: 2px solid transparent; text-align: left; padding: 0 12px; }
QWidget#left-panel QPushButton#mode-btn:hover { background: %(yellow_tint)s; color: %(blue)s; }
QWidget#left-panel QPushButton#mode-btn:focus { border-color: %(yellow)s; }
QWidget#left-panel QPushButton#mode-btn:pressed { background: #ffe293; color: %(blue)s; }
QWidget#left-panel QPushButton#mode-btn:disabled { color: #91a2ba; }
QWidget#startup-root QLabel#header-title { font-size: 26px; font-weight: 700; }
QWidget#startup-root QLabel#panel-title { font-size: 18px; font-weight: 700; }
QWidget#startup-root QLabel#muted, QWidget#startup-root QLabel#clock { color: %(muted)s; font-size: 13px; }
QWidget#startup-root QWidget#control-panel, QWidget#startup-root QWidget#log-panel,
QWidget#startup-root QWidget#status-card { background: %(surface)s; border: 1px solid %(line)s; border-radius: 16px; }
QWidget#startup-root QLabel#device-name { color: %(muted)s; font-size: 13px; }
QWidget#startup-root QLabel#device-state { font-size: 13px; font-weight: 600; padding: 5px 8px; border-radius: 6px; background: %(blue_tint)s; }
QWidget#startup-root QWidget#status-card[state="checking"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="checking"] QLabel#status-dot { color: %(amber)s; }
QWidget#startup-root QWidget#status-card[state="online"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="online"] QLabel#status-dot { color: %(blue)s; }
QWidget#startup-root QWidget#status-card[state="offline"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="offline"] QLabel#status-dot { color: %(red)s; }
QWidget#startup-root QWidget#control-panel { background: %(blue)s; border: 1px solid %(blue)s; }
QWidget#startup-root QWidget#control-panel QLabel { color: white; }
QWidget#startup-root QWidget#control-panel QLabel#panel-title { color: white; }
QWidget#startup-root QWidget#control-panel QLabel#muted { color: #e2e9fc; }
QWidget#startup-root QLabel#nav-status-label { background: #19327b; color: white; border: 1px solid #3c5bb3; border-radius: 10px; padding: 12px; font-size: 15px; font-weight: 600; }
QWidget#startup-root QPushButton#interrupt-btn { background: %(red)s; color: white; border: 2px solid %(red)s; min-height: 64px; font-size: 24px; font-weight: 700; border-radius: 12px; }
QWidget#startup-root QPushButton#interrupt-btn:hover { background: #941a28; }
QWidget#startup-root QPushButton#interrupt-btn:pressed { background: #711320; border-color: #ffb8c0; }
QWidget#startup-root QPushButton#interrupt-btn:focus { border-color: %(yellow)s; }
QWidget#startup-root QTextEdit#log-box { background: white; color: %(ink)s; border: 1px solid %(line)s; border-radius: 8px; padding: 8px; font-size: 14px; }
QWidget#startup-root QScrollBar:vertical { background: #edf1f6; width: 10px; }
QWidget#startup-root QScrollBar::handle:vertical { background: #a8b8cc; min-height: 28px; border-radius: 4px; }
QWidget#startup-root QScrollBar::add-line:vertical, QWidget#startup-root QScrollBar::sub-line:vertical { height: 0; }
QWidget#left-panel QLabel#overview-label { background: %(blue)s; color: white; border-left: 4px solid %(yellow)s; border-radius: 10px; padding: 0 14px; font-weight: 600; }
QWidget#startup-root QLabel#device-icon { background: %(yellow_tint)s; border-radius: 12px; }
QWidget#startup-root QLabel#clock { background: white; border: 1px solid %(line)s; border-radius: 8px; padding: 12px; }
""" % PALETTE

TEXT = dict(
    title="Bảng điều khiển robot",
    subtitle="Giám sát kết nối và điều hướng",
    overview="Tổng quan",
    operations="VẬN HÀNH",
    waypoints="Điểm đến",
    load_map="Tải bản đồ",
    new_map="Bản đồ mới",
    nav2="Bật Nav2",
    stop_nav2="Tắt Nav2",
    STM32="STM32",
    lidar="LiDAR",
    checking="Đang kiểm tra",
    online="Hoạt động",
    offline="Mất kết nối",
    diagnostics="Chẩn đoán STM32",
    control_title="Điều khiển vận hành",
    map_prefix="Bản đồ hiện tại",
    status_idle="Sẵn sàng",
    stop="■  DỪNG",
    stop_hint="Dừng điều hướng và hủy lộ trình đang chạy.",
    stop_pending="Đang chờ kết quả hủy điều hướng. Có thể nhấn Dừng để thử lại.",
    log_title="Nhật ký hệ thống",
    clear_log="Xóa nhật ký",
)


def repolish(widget):
    for child in [widget, *widget.findChildren(QWidget)]:
        child.style().unpolish(child)
        child.style().polish(child)
        child.update()
