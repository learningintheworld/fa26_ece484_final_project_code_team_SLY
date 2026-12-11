"""Local GEM07 key events. Only the vehicle adapter can publish PACMod commands."""
import math
import os
import signal
import socket
import sys
import time

from sly_lane_following.terminal_permit import TIMEOUT, operator_address, packet


class OperatorClient:
    def __init__(self, address=None):
        self.address = operator_address() if address is None else address
        self.peer = None
        self.pending = False
        self.resume_pending = False
        self.braked = False
        self.clearing = False
        self.since = 0.
        self.message = '未许可。请在驾驶位确认后按 E。'

    def withdraw(self, message):
        if self.peer is not None:
            try:
                self.peer.send(b'STOP')
            except OSError:
                pass
            self.peer.close()
        self.peer = None
        self.braked = self.pending = self.resume_pending = self.clearing = False
        self.message = message

    def send(self, action):
        if self.peer is None:
            return
        try:
            self.peer.send(packet(action))
        except OSError:
            self.withdraw('许可连接中断。核对 stack 状态后再按 E。')

    def clear_override(self):
        if self.peer is not None:
            self.message = '请先按 U 撤权并等车辆停稳、空挡、失能'
            return
        self.connect('CLEAR_OVERRIDE')

    def enable(self):
        if self.clearing:
            return
        if self.peer is not None:
            if not self.pending and not self.resume_pending:
                self.resume_pending = True
                self.send('RESUME')
            return
        self.connect('START')

    def connect(self, action):
        self.peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.peer.setblocking(False)
        try:
            self.peer.connect(self.address)
        except OSError as exc:
            self.withdraw(f'连接失败 ({exc.errno})。请核对本次 stack，准备好后按 E。')
            return
        self.since = time.monotonic()
        self.pending = True
        self.clearing = action == 'CLEAR_OVERRIDE'
        self.message = '正在请求清除接管' if self.clearing else '正在请求许可'
        self.send(action)

    def brake(self):
        if self.pending:
            self.withdraw('已取消本次许可请求。')
        elif self.peer is not None:
            self.resume_pending = False
            self.braked = True
            self.send('BRAKE')
            self.message = '已请求保持制动。松开操作键后按 E 恢复。'

    def tick(self, keys):
        if self.peer is None:
            return
        try:
            reply = self.peer.recv(256)
        except BlockingIOError:
            reply = None
        except OSError:
            reply = b''
        if reply is not None:
            if self.clearing:
                self.peer.close()
                self.peer = None
                self.pending = self.clearing = False
                self.message = reply.decode(errors='replace') or '清除连接已关闭'
                return
            if self.pending and reply.startswith(b'OK '):
                self.pending = False
                self.message = '许可已接受'
            elif reply == b'RESUMED' or reply.startswith(b'RESUME_REFUSED '):
                if self.resume_pending:
                    self.resume_pending = False
                    if reply == b'RESUMED':
                        self.braked = False
                        self.message = '恢复请求已接受'
                    else:
                        self.message = reply.decode(errors='replace')
            else:
                reason = reply.decode(errors='replace') or '连接已关闭'
                self.withdraw(f'许可已结束：{reason}')
                return
        if self.pending:
            if time.monotonic() - self.since >= TIMEOUT:
                self.withdraw('许可请求超时。')
            return
        self.send('KEYS:' + ''.join(sorted(keys & set('WASD'))))


def make_window(client, read_status):
    from PyQt5 import QtCore, QtWidgets

    class OperatorWindow(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.keys = set()
            self.setWindowTitle('GEM07 · 操作员')
            self.setFocusPolicy(QtCore.Qt.StrongFocus)
            layout = QtWidgets.QVBoxLayout(self)
            layout.addWidget(QtWidgets.QLabel('E 许可 / 恢复　 U 停车撤权　 S 保持制动'))
            layout.addWidget(QtWidgets.QLabel('按 W 时 A/D 增减转角，松 A/D 保持；松开全部驾驶键交回自动'))
            self.status = QtWidgets.QLabel()
            self.status.setWordWrap(True)
            layout.addWidget(self.status)
            layout.addWidget(QtWidgets.QLabel('C 清除接管 · 先停稳、空挡、失能、拉驻车制动，结束人工输入'))
            self.resize(620, 210)
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.update_operator)
            self.timer.start(65)

        def release_control(self, message):
            self.keys.clear()
            client.withdraw(message)

        def update_operator(self):
            if self.isActiveWindow():
                client.tick(self.keys)
            elif client.peer is not None:
                self.release_control('窗口失焦，已请求停车撤权。')
            self.status.setText(client.message + '\n' + read_status())

        def event(self, event):
            if event.type() in (QtCore.QEvent.WindowDeactivate, QtCore.QEvent.FocusOut):
                if hasattr(self, 'keys'):
                    self.release_control('窗口失焦，已请求停车撤权。')
            return super().event(event)

        def keyPressEvent(self, event):
            if event.isAutoRepeat() or not self.isActiveWindow():
                return
            key = event.text().upper()
            if event.key() == QtCore.Qt.Key_C and event.modifiers() & QtCore.Qt.ControlModifier:
                self.close()
                return
            if key not in ('W','A','S','D','E','U','C') or key in self.keys:
                return
            self.keys.add(key)
            if key == 'U':
                self.release_control('已请求停车撤权。请观察空挡和失能回报。')
            elif key == 'C' and self.keys == {'C'}:
                client.clear_override()
            elif key == 'S':
                client.brake()
            elif key == 'E' and self.keys == {'E'}:
                client.enable()
            elif key in 'WAD' and not client.pending:
                client.tick(self.keys)

        def keyReleaseEvent(self, event):
            if not event.isAutoRepeat():
                self.keys.discard(event.text().upper())
                if self.isActiveWindow() and not client.pending:
                    client.tick(self.keys)

        def closeEvent(self, event):
            self.release_control('窗口已关闭，已请求停车撤权。')
            event.accept()

    return OperatorWindow()


def release_notice(phase, failure):
    if failure:
        reasons = {
            'BRAKE_RELEASE_TIMEOUT': '等待制动释放回报超时',
            'GEAR_CHANGED': '前进挡回报已改变',
            'FORWARD_REQUEST_WITHDRAWN': '前进请求已撤销',
            'MANUAL_OVERRIDE': '驾驶员已接管',
            'STALE_PACMOD_FEEDBACK': '线控反馈已过期',
        }
        detail = f'{reasons[failure]} ({failure})' if failure in reasons else failure
        return '起步已中止 · ' + detail
    if phase == 'STARTING':
        return '首次起步补偿中，正在等待有效车速'
    if phase == 'RELEASING_BRAKE':
        return '等待两条制动释放回报，油门保持为零'
    return ''


def main():
    if any(os.getenv(k) for k in ('SSH_CONNECTION','SSH_TTY','TMUX','STY')) or not (
            os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise SystemExit('请在 GEM07 本地图形桌面打开操作员窗口。')
    try:
        from PyQt5 import QtWidgets
    except ImportError as exc:
        raise SystemExit('车载系统 Python 缺少 PyQt5（Ubuntu 软件包 python3-pyqt5）。') from exc
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    app = QtWidgets.QApplication(sys.argv[:1])
    rclpy.init()
    node = rclpy.create_node('sly_e4_operator_display')
    status = {}
    updated = 0.
    last_release_notice = ''

    def on_status(msg):
        nonlocal status, updated, last_release_notice
        age = node.get_clock().now().nanoseconds * 1e-9 - (
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        if not -.05 <= age <= .5:
            return
        for row in msg.status:
            if row.name == 'sly/control' and row.hardware_id == 'e4':
                status = {entry.key: entry.value for entry in row.values}
                updated = time.monotonic()
                last_release_notice = release_notice('', status.get('brake_release_failure'))

    node.create_subscription(DiagnosticArray, '/sly/control/status', on_status, 1)

    def read_status():
        rclpy.spin_once(node, timeout_sec=0.)
        if time.monotonic() - updated > .5:
            return '等候当前车辆状态' + ('\n上次反馈 · ' + last_release_notice if last_release_notice else '')
        line = ' · '.join(str(status[k]) for k in (
            'state', 'e4_state', 'command_source', 'readiness_reason', 'reason') if status.get(k))
        now = node.get_clock().now().nanoseconds * 1e-9
        try:
            camera_age = now - float(status['stop_observation_stamp_s'])
            vision = 'STOP 视觉在线' if -.05 <= camera_age <= .5 else '等待 STOP 视觉结果'
        except (KeyError, ValueError):
            vision = '等待 STOP 视觉结果'
        if status.get('stop_sign') != 'True':
            traffic = '仅巡线'
        elif status.get('event_station_m') not in (None, '', 'None'):
            traffic = '已确认停车事件'
        elif status.get('range_available') == 'True':
            traffic = '测距点云在线，等待有效牌距'
        else:
            traffic = '缺测距点云，无法触发新停车'
        notice = release_notice(status.get('e4_state'), status.get('brake_release_failure'))
        if notice:
            line += '\n' + notice
        detail = ' · '.join(status.get(k, '') for k in ('curve_entry_status','override_clear_status') if status.get(k))
        if status.get('entry_target_rad') not in (None, '', 'None'):
            try:
                target = math.degrees(float(status['entry_target_rad']))
                actual = math.degrees(float(status['entry_front_rad']))
                detail += f' · 前轮目标 {target:+.1f}°，实测 {actual:+.1f}°'
            except (ValueError, KeyError):
                detail += ' · 等待有效轮角'
        return line + '\n' + vision + ' · ' + traffic + ('\n' + detail if detail else '')

    client = OperatorClient()
    window = make_window(client, read_status)
    app.aboutToQuit.connect(lambda: client.withdraw('退出'))
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: app.quit())
    try:
        window.show()
        app.exec_()
    finally:
        client.withdraw('退出')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
