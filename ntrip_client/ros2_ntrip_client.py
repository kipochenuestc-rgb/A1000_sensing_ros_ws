#!/usr/bin/env python3
"""从驱动接收原始 GGA，连接 NTRIP，将校验后的 RTCM3 帧交给原驱动写入接收机。"""

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "capture/src"))
from topic_names import SENSING_NAMESPACE, topic as sensor_topic

import argparse
import base64
from collections import Counter
import getpass
import json
import math
import os
import re
import socket
import threading
import time


def parse_gga(sentence):
    sentence = sentence.strip()
    if len(sentence) > 256 or not re.fullmatch(r"\$[A-Z]{2}GGA,[^\r\n]*\*[0-9a-fA-F]{2}", sentence):
        raise ValueError("不是完整 GGA")
    body, checksum = sentence[1:].split("*")
    calculated = 0
    for byte in body.encode("ascii"):
        calculated ^= byte
    if calculated != int(checksum, 16):
        raise ValueError("GGA 校验不通过")
    f = body.split(",")
    if len(f) < 15:
        raise ValueError("GGA 字段不足")

    def coordinate(value, hemisphere, maximum):
        number = float(value)
        degrees = int(number // 100)
        minutes = number - degrees * 100
        if number < 0 or not 0 <= minutes < 60 or degrees > maximum:
            raise ValueError("GGA 坐标格式错误")
        result = degrees + minutes / 60
        if not math.isfinite(result) or result > maximum:
            raise ValueError("GGA 坐标越界")
        hemispheres = ("N", "S") if maximum == 90 else ("E", "W")
        if hemisphere not in hemispheres:
            raise ValueError("GGA 半球错误")
        return -result if hemisphere in ("S", "W") else result

    quality = int(f[6] or 0)
    result = {"sentence": sentence + "\r\n", "utc": f[1], "quality": quality,
              "satellites": int(f[7] or 0), "valid": False}
    if f[2] and f[4]:
        result["latitude"] = coordinate(f[2], f[3], 90)
        result["longitude"] = coordinate(f[4], f[5], 180)
        utc_valid = bool(re.fullmatch(r"\d{6}(?:\.\d+)?", f[1]))
        if utc_valid:
            utc_valid = int(f[1][:2]) < 24 and int(f[1][2:4]) < 60 and float(f[1][4:]) <= 60
        result["valid"] = quality in (1, 2, 4, 5) and result["satellites"] > 0 and utc_valid
    for key, index in (("hdop", 8), ("altitude_msl", 9), ("geoid_separation", 11), ("differential_age", 13)):
        if f[index]:
            value = float(f[index])
            if math.isfinite(value):
                result[key] = value
    return result


class FixedFixGate:
    """只接受新 UTC 的有效固定解，不用定时器重发旧坐标。"""

    def __init__(self):
        self.last_utc = None

    def accept(self, gga):
        utc = gga.get("utc")
        if not utc or utc == self.last_utc:
            return None
        self.last_utc = utc
        if gga.get("quality") != 4 or not gga.get("valid"):
            return None
        # NavSatFix 的高度为椭球高；缺少任一高程分量时不伪造高度。
        altitude = (gga["altitude_msl"] + gga["geoid_separation"]
                    if "altitude_msl" in gga and "geoid_separation" in gga else math.nan)
        return {"latitude": gga["latitude"], "longitude": gga["longitude"],
                "altitude": altitude}


def crc24q(data):
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


class RtcmFrames:
    """从任意 TCP 分包中提取完整帧，损坏后重新查找帧头。"""
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            start = self.buffer.find(0xD3)
            if start < 0:
                self.buffer.clear()
                break
            del self.buffer[:start]
            if len(self.buffer) < 3:
                break
            if self.buffer[1] & 0xFC:
                del self.buffer[0]
                continue
            length = ((self.buffer[1] & 3) << 8) | self.buffer[2]
            if length < 2:
                del self.buffer[0]
                continue
            size = length + 6
            if len(self.buffer) < size:
                break
            frame = bytes(self.buffer[:size])
            if crc24q(frame[:-3]) != int.from_bytes(frame[-3:], "big"):
                self.bad_crc += 1
                del self.buffer[0]
                continue
            frames.append(frame)
            del self.buffer[:size]
        return frames


class HttpChunks:
    """解码 NTRIP 2 响应可能使用的 HTTP 分块传输。"""
    def __init__(self):
        self.buffer = bytearray()
        self.size = None

    def feed(self, data):
        self.buffer.extend(data)
        result = bytearray()
        while True:
            if self.size is None:
                end = self.buffer.find(b"\r\n")
                if end < 0:
                    if len(self.buffer) > 128:
                        raise ValueError("HTTP 分块头无效")
                    break
                self.size = int(self.buffer[:end].split(b";", 1)[0], 16)
                del self.buffer[:end + 2]
                if not 0 < self.size <= 1_048_576:
                    raise ConnectionError("差分流结束或分块过大")
            if len(self.buffer) < self.size + 2:
                break
            if self.buffer[self.size:self.size + 2] != b"\r\n":
                raise ValueError("HTTP 分块长度不匹配")
            result.extend(self.buffer[:self.size])
            del self.buffer[:self.size + 2]
            self.size = None
        return result


def response_header(conn):
    data = bytearray()
    while True:
        block = conn.recv(4096)
        if not block:
            raise ConnectionError("服务器未返回差分流")
        data.extend(block)
        # NTRIP 1 的 ICY 响应常常仅有一行，之后直接跟 RTCM 二进制。
        if data.startswith(b"ICY 200 OK\r\n"):
            return False, bytes(data[len(b"ICY 200 OK\r\n"):])
        end = data.find(b"\r\n\r\n")
        if end >= 0:
            lines = bytes(data[:end]).split(b"\r\n")
            if not re.match(rb"HTTP/1\.[01] 200(?: |$)", lines[0]):
                code = re.search(rb"\b([1-5][0-9]{2})\b", lines[0])
                raise ConnectionError("NTRIP 拒绝连接，状态码 " + (code[1].decode() if code else "未知"))
            chunked = any(re.match(rb"transfer-encoding:\s*chunked", x, re.I) for x in lines[1:])
            return chunked, bytes(data[end + 4:])
        if data.startswith(b"SOURCETABLE") or len(data) > 16384:
            raise ConnectionError("服务器返回源列表或无效响应，请核对挂载点")


class NtripStream:
    def __init__(self, config, gga_provider, publish):
        self.config, self.gga_provider, self.publish = config, gga_provider, publish
        self.stop = threading.Event()
        self.state = "等待有效 GGA"
        self.error = ""
        self.frames, self.bytes, self.reconnects = 0, 0, 0
        self.types = Counter()
        self.last_rtcm = 0.0

    def run(self):
        while not self.stop.is_set():
            if not self.gga_provider():
                self.state = "等待有效 GGA"
                self.stop.wait(.5)
                continue
            try:
                self._session()
            except (OSError, ValueError, ConnectionError):
                # 不记录服务器正文或异常详情，避免认证信息进入日志。
                self.error = "连接、鉴权或差分数据异常；核对网络、账号、挂载点及 GGA"
                self.state = "等待重连"
                self.reconnects += 1
                self.stop.wait(5)

    def _session(self):
        c = self.config
        self.state = "连接差分服务器"
        initial = self.gga_provider()
        if not initial:
            return
        auth = base64.b64encode((c["username"] + ":" + c["password"]).encode()).decode()
        request = (f"GET /{c['mountpoint']} HTTP/1.1\r\nHost: {c['host']}:{c['port']}\r\n"
                   "User-Agent: NTRIP HascoGNSS/1.0\r\nNtrip-Version: Ntrip/2.0\r\n"
                   f"Authorization: Basic {auth}\r\nNtrip-GGA: {initial.strip()}\r\nConnection: close\r\n\r\n")
        with socket.create_connection((c["host"], c["port"]), timeout=6) as conn:
            conn.settimeout(2)
            conn.sendall(request.encode("ascii"))
            conn.sendall(initial.encode("ascii"))
            chunked, pending = response_header(conn)
            conn.settimeout(.5)
            chunks = HttpChunks() if chunked else None
            parser = RtcmFrames()
            last_gga, started = time.monotonic(), time.monotonic()
            last_data = started
            self.state, self.error = "已连接，等待 RTCM", ""
            while not self.stop.is_set():
                gga = self.gga_provider()
                if not gga:
                    raise ConnectionError("有效 GGA 已过期")
                now = time.monotonic()
                if now - last_gga >= 1:
                    conn.sendall(gga.encode("ascii"))
                    last_gga = now
                if pending:
                    block, pending = pending, b""
                else:
                    try:
                        block = conn.recv(16384)
                    except socket.timeout:
                        if now - last_data > 15:
                            raise ConnectionError("差分流超时")
                        continue
                    if not block:
                        raise ConnectionError("差分连接已断开")
                payload = chunks.feed(block) if chunks else block
                for frame in parser.feed(payload):
                    self.publish(frame)
                    self.frames += 1
                    self.bytes += len(frame)
                    self.types[(frame[3] << 4) | (frame[4] >> 4)] += 1
                    self.last_rtcm = last_data = time.monotonic()
                    self.state = "RTCM 正在回传"


def validate_config(c):
    for key in ("host", "mountpoint", "username", "password"):
        if not isinstance(c.get(key), str) or not c[key] or any(x in c[key] for x in "\r\n"):
            raise ValueError("配置字段缺失或无效：" + key)
    if not re.fullmatch(r"[A-Za-z0-9._-]+", c["host"]):
        raise ValueError("服务器地址无效")
    if not re.fullmatch(r"[A-Za-z0-9._-]+", c["mountpoint"]):
        raise ValueError("挂载点无效")
    if not isinstance(c.get("port"), int) or not 1 <= c["port"] <= 65535:
        raise ValueError("端口无效")
    (c["username"] + c["password"]).encode("ascii")
    if ":" in c["username"]:
        raise ValueError("NTRIP 账号不能包含冒号")


def configure(path, args):
    if path.exists():
        raise ValueError("配置已存在，请在本机编辑；不会覆盖现有密码")
    config = {"host": args.host, "port": args.port, "mountpoint": args.mountpoint,
              "username": args.username or input("移动 NTRIP 账号：").strip(),
              "password": getpass.getpass("移动 NTRIP 密码（输入不回显）："),
              "coordinate_reference": "待账号提供方确认（当前端口 8001）"}
    validate_config(config)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(config, f, ensure_ascii=False, indent=2)
    print("已保存本机私有配置：", path)


def run_ros(config):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String, UInt8MultiArray
    rclpy.init()
    node = rclpy.create_node("hasco_ntrip_client", namespace=SENSING_NAMESPACE)
    latest = {"gga": None, "time": 0.0, "utc_progress": 0.0}
    lock = threading.Lock()
    publisher = node.create_publisher(UInt8MultiArray, sensor_topic("/gnss/rtcm"), 20)
    status_publisher = node.create_publisher(String, sensor_topic("/gnss/ntrip/status"), 10)
    # Volatile 不向新订阅者回送旧固定解；降级或停止输入时不发布。
    fixed_publisher = node.create_publisher(NavSatFix, sensor_topic("/gnss/fix_fixed"),
        QoSProfile(depth=1, durability=QoSDurabilityPolicy.VOLATILE))
    fixed_gate = FixedFixGate()

    def receive(message):
        try:
            gga = parse_gga(message.data)
        except (ValueError, UnicodeError, OverflowError):
            return
        with lock:
            if latest["gga"] is None or latest["gga"]["utc"] != gga["utc"]:
                latest["utc_progress"] = time.monotonic()
            latest.update(gga=gga, time=time.monotonic())
        coordinates = fixed_gate.accept(gga)
        if coordinates is not None:
            fix = NavSatFix()
            # GGA 不含日期；此处明确使用接收时刻，不假称 GNSS 测量时刻。
            fix.header.stamp = node.get_clock().now().to_msg()
            fix.header.frame_id = "gps_qx"
            fix.status.status = NavSatStatus.STATUS_GBAS_FIX
            fix.latitude = coordinates["latitude"]
            fix.longitude = coordinates["longitude"]
            fix.altitude = coordinates["altitude"]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            fixed_publisher.publish(fix)

    def provider():
        with lock:
            gga = latest["gga"]
            if (gga and gga["valid"] and time.monotonic() - latest["time"] < 5
                    and time.monotonic() - latest["utc_progress"] < 5):
                return gga["sentence"]

    def publish(frame):
        message = UInt8MultiArray()
        message.data = list(frame)
        publisher.publish(message)

    stream = NtripStream(config, provider, publish)
    subscription = node.create_subscription(String, sensor_topic("/gnss/nmea_gga"), receive, qos_profile_sensor_data)

    def report():
        now = time.monotonic()
        with lock:
            gga = dict(latest["gga"] or {})
            age = now - latest["time"] if latest["time"] else None
        gga.pop("sentence", None)
        status = {"state": stream.state, "error": stream.error, "gga_age_s": age, "gga": gga,
                  "client_host": socket.gethostname(), "client_pid": os.getpid(),
                  "server": config["host"], "port": config["port"], "mountpoint": config["mountpoint"],
                  "rtcm_frames": stream.frames, "rtcm_bytes": stream.bytes,
                  "rtcm_age_s": now - stream.last_rtcm if stream.last_rtcm else None,
                  "rtcm_message_types": dict(stream.types.copy()), "reconnects": stream.reconnects,
                  "coordinate_reference": config.get("coordinate_reference", "未确认")}
        message = String()
        message.data = json.dumps(status, ensure_ascii=False, allow_nan=False)
        status_publisher.publish(message)
        node.get_logger().info(f"{stream.state}；GGA 状态={gga.get('quality', '无')}，卫星={gga.get('satellites', '无')}，RTCM={stream.frames} 帧")

    timer = node.create_timer(2.0, report)
    thread = threading.Thread(target=stream.run, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stream.stop.set()
        thread.join(timeout=8)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("configure", "run"))
    p.add_argument("--config", type=Path, required=True)
    p.add_argument("--host", default="120.253.239.161")
    p.add_argument("--port", type=int, default=8001)
    p.add_argument("--mountpoint", default="RTCM33_GRCE")
    p.add_argument("--username", default="")
    args = p.parse_args()
    try:
        if args.mode == "configure":
            configure(args.config, args)
        else:
            config = json.loads(args.config.read_text())
            validate_config(config)
            if args.config.stat().st_mode & 0o077:
                raise ValueError("私有配置权限过宽，请执行 chmod 600 配置文件路径")
            run_ros(config)
    except (OSError, ValueError, UnicodeError) as error:
        raise SystemExit("未启动差分客户端：" + str(error)) from None


if __name__ == "__main__":
    main()
