#!/usr/bin/env python3
"""
talos_bridge_probe.py —— 冒充一个 talos_ipc_bridge，用来定位跨机链路"到底谁没发数据"。

用途
----
在还没接真实的桥、或者怀疑链路某一环出问题（尤其是"图像正常但云台不动"）时，
先跑这个脚本。它会：

  1. 监听 UDP 9571，打印收到的每种包的计数，并显示**仿真端的源端口**；
  2. 监听 TCP 9572，接收 JPEG 图像流，打印每帧的 seq、体积、实时帧率、JPEG 合法性；
  3. 可选 `--send-gimbal-cmd`：向仿真回发云台指令，验证回程是否通。

最关键的第 1 点：仿真端收云台指令的 socket 绑的是**系统随机端口**，不是 9571。
本脚本会把它实际用的端口号打出来 —— 如果你的桥写死了发往 9571，那就是这里不匹配。

用法
----
    # 只观测（最常用）
    python3 talos_bridge_probe.py

    # 观测 + 每 0.5 秒回发一条云台指令（验证回程）
    python3 talos_bridge_probe.py --send-gimbal-cmd

然后 Windows 端：
    $env:TALOS_IPC_REMOTE = "<跑本脚本的机器 IP>"
    cargo run --release

按 Ctrl+C 退出，退出前会打印汇总。
"""

import argparse
import socket
import struct
import sys
import threading
import time

NET_MAGIC = 0x5441_4C06
NET_VERSION = 1
NET_UDP_PORT = 9571
NET_TCP_PORT = 9572

UDP_HDR_SIZE = 32
TCP_HDR_SIZE = 40

PKT_NAMES = {
    1: "POSE",
    2: "CHASSIS_OBS",
    3: "GROUND_TRUTH",
    4: "CAMERA_INFO",
    5: "RUNTIME_STATE",
    6: "HEARTBEAT",
    7: "GIMBAL_CMD",
    8: "IMAGE",
    9: "IMAGE_SYNC",
}


def parse_udp_header(buf):
    """解 32 字节 UDP 包头：magic u32 / version u16 / payload_len u16 /
    pkt_type u8 / index u8 / pad / seq u64 / timestamp_ns u64。"""
    magic, version, payload_len = struct.unpack_from("<IHH", buf, 0)
    pkt_type = buf[8]
    index = buf[9]
    seq, ts = struct.unpack_from("<QQ", buf, 16)
    return {
        "magic": magic,
        "version": version,
        "payload_len": payload_len,
        "pkt_type": pkt_type,
        "index": index,
        "seq": seq,
        "ts": ts,
    }


def parse_image_header(buf):
    """解 40 字节 TCP 帧头：magic u32 / pkt_type u8 / pad / width u32 /
    height u32 / jpeg_len u32 / pad / seq u64 / timestamp_ns u64。"""
    magic = struct.unpack_from("<I", buf, 0)[0]
    pkt_type = buf[4]
    width, height, jpeg_len = struct.unpack_from("<III", buf, 8)
    seq, ts = struct.unpack_from("<QQ", buf, 24)
    return {
        "magic": magic,
        "pkt_type": pkt_type,
        "width": width,
        "height": height,
        "jpeg_len": jpeg_len,
        "seq": seq,
        "ts": ts,
    }


class Stats:
    """跨线程共享的计数器（用 lock 保护，量很小不必上原子）。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.pkt_counts = {}
        self.bad_magic = 0
        self.short_pkt = 0
        self.frames = 0
        self.bad_frames = 0
        self.bytes_total = 0
        self.last_seq = None
        self.seq_gaps = 0
        self.first_frame_at = None
        self.last_frame_at = None
        # 仿真端两个 socket 的源地址：publisher（收云台指令该回它）与 image-sync。
        self.publisher_addr = None
        self.sync_addr = None

    def note_addr(self, pkt_type, addr):
        with self.lock:
            # 位姿/心跳等来自 publisher 的 UDP socket；sync 包来自 TCP 线程的独立 socket。
            if pkt_type == 9:
                self.sync_addr = addr
            else:
                self.publisher_addr = addr


def udp_listener(sock, stats, stop):
    while not stop.is_set():
        try:
            data, addr = sock.recvfrom(65535)
        except OSError:
            if stop.is_set():
                break
            continue
        if len(data) < UDP_HDR_SIZE:
            with stats.lock:
                stats.short_pkt += 1
            continue
        h = parse_udp_header(data)
        if h["magic"] != NET_MAGIC:
            with stats.lock:
                stats.bad_magic += 1
            continue
        if h["version"] != NET_VERSION:
            continue
        stats.note_addr(h["pkt_type"], addr)
        with stats.lock:
            stats.pkt_counts[h["pkt_type"]] = stats.pkt_counts.get(h["pkt_type"], 0) + 1
        # sync 包单独打印：它是"图像-位姿配对"的关键，值得盯一眼。
        if h["pkt_type"] == 9 and len(data) >= UDP_HDR_SIZE + 16:
            img_seq, img_ts = struct.unpack_from("<QQ", data, UDP_HDR_SIZE)
            print(f"  [sync] 图像 seq={img_seq} ts={img_ts} (来自 {addr[0]}:{addr[1]})")


def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def tcp_server(sock, stats, stop):
    sock.settimeout(0.5)
    while not stop.is_set():
        try:
            conn, addr = sock.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        print(f"[TCP] 仿真已连上：{addr[0]}:{addr[1]}")
        conn.settimeout(1.0)
        try:
            while not stop.is_set():
                head = recv_exact(conn, TCP_HDR_SIZE)
                if head is None:
                    break
                h = parse_image_header(head)
                if h["magic"] != NET_MAGIC or h["pkt_type"] != 8:
                    print(f"  [TCP] 帧头非法，断开重来 (magic=0x{h['magic']:08X} type={h['pkt_type']})")
                    break
                body = recv_exact(conn, h["jpeg_len"])
                if body is None:
                    break
                ok_jpeg = body[:2] == b"\xff\xd8"
                now = time.time()
                with stats.lock:
                    stats.frames += 1
                    stats.bytes_total += h["jpeg_len"]
                    if not ok_jpeg:
                        stats.bad_frames += 1
                    if stats.first_frame_at is None:
                        stats.first_frame_at = now
                    stats.last_frame_at = now
                    if stats.last_seq is not None and h["seq"] > stats.last_seq + 1:
                        stats.seq_gaps += h["seq"] - stats.last_seq - 1
                    stats.last_seq = h["seq"]
                print(
                    f"  [图像] seq={h['seq']} {h['width']}x{h['height']} "
                    f"{h['jpeg_len']/1024:.1f} KB {'OK' if ok_jpeg else '非法JPEG!'}"
                )
        except socket.timeout:
            pass
        finally:
            conn.close()
            print("[TCP] 连接断开，等待重连...")


def gimbal_cmd_sender(sock, stats, stop, period):
    """周期性回发云台指令。目标地址取"最近收到过位姿包的源地址"——
    这正是仿真端真正监听的那个随机端口，绝不能写死 9571。"""
    seq = 0
    while not stop.is_set():
        with stats.lock:
            target = stats.publisher_addr
        if target is None:
            time.sleep(0.2)
            continue
        ts = int(time.time() * 1e9)
        # 让 yaw 缓慢摆动，方便观察云台是否真的跟着动。
        yaw = 20.0 * (1.0 if (seq // 10) % 2 == 0 else -1.0)
        # GimbalCmd 载荷 32 字节：timestamp_ns u64 / yaw f32 / pitch f32 / dist f32 / fire u8 / pad[11]
        payload = struct.pack("<Qfff", ts, yaw, 0.0, 3.0) + bytes([1]) + bytes(11)
        # UDP 包头 32 字节：magic u32 / version u16 / payload_len u16 / pkt_type u8 /
        # index u8 / pad u8 / pad2 u8 / [4 字节对齐填充] / seq u64 / timestamp_ns u64
        hdr = struct.pack("<IHHBBBB", NET_MAGIC, NET_VERSION, len(payload), 7, 0, 0, 0)
        hdr += bytes(4)  # 12..16 的对齐填充，seq 是 u64 必须 8 字节对齐
        hdr += struct.pack("<QQ", seq, ts)
        assert len(hdr) == UDP_HDR_SIZE
        try:
            sock.sendto(hdr + payload, target)
        except OSError as e:
            print(f"  [回发] 失败: {e}")
        seq += 1
        time.sleep(period)


def main():
    ap = argparse.ArgumentParser(description="冒充 talos_ipc_bridge，探测仿真→NUC 的跨机链路")
    ap.add_argument("--udp-port", type=int, default=NET_UDP_PORT)
    ap.add_argument("--tcp-port", type=int, default=NET_TCP_PORT)
    ap.add_argument("--host", default="0.0.0.0",
                    help="绑定到哪个本地地址。多网卡机器（同时有以太网/WiFi/VirtualBox 网卡）"
                         "建议显式指定，否则 0.0.0.0 可能被另一块网卡上占用同端口的程序抢走连接")
    ap.add_argument("--send-gimbal-cmd", action="store_true",
                    help="周期性回发云台指令，验证 NUC→仿真 的回程是否通")
    ap.add_argument("--period", type=float, default=0.5, help="回发云台指令的间隔（秒）")
    ap.add_argument("--duration", type=float, default=0,
                    help="跑 N 秒后自动退出并打印汇总（0 = 一直跑到 Ctrl+C），"
                         "适合脚本化采样")
    args = ap.parse_args()

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp_sock.bind((args.host, args.udp_port))

    tcp_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tcp_sock.bind((args.host, args.tcp_port))
    tcp_sock.listen(1)

    stats = Stats()
    stop = threading.Event()

    threads = [
        threading.Thread(target=udp_listener, args=(udp_sock, stats, stop), daemon=True),
        threading.Thread(target=tcp_server, args=(tcp_sock, stats, stop), daemon=True),
    ]
    if args.send_gimbal_cmd:
        threads.append(
            threading.Thread(target=gimbal_cmd_sender,
                             args=(udp_sock, stats, stop, args.period), daemon=True)
        )
    for t in threads:
        t.start()

    print(f"监听中：UDP {args.host}:{args.udp_port} / TCP {args.host}:{args.tcp_port}")
    print(f"Windows 端请设：$env:TALOS_IPC_REMOTE = \"{args.host}\"")
    print("然后 cargo run --release。Ctrl+C 退出。\n")

    deadline = time.time() + args.duration if args.duration > 0 else None
    try:
        while True:
            if deadline is not None and time.time() >= deadline:
                print("\n到达 --duration 指定时长，退出。")
                break
            time.sleep(2.0)
            with stats.lock:
                frames = stats.frames
                pub = stats.publisher_addr
                sync = stats.sync_addr
                counts = dict(stats.pkt_counts)
                gaps = stats.seq_gaps
                bad = stats.bad_frames
                mb = stats.bytes_total / 1e6
                span = (time.time() - stats.first_frame_at) if stats.first_frame_at else 0
            fps = frames / span if span > 0.5 else 0.0
            print(f"--- 帧 {frames} 帧（{fps:.1f} fps，共 {mb:.1f} MB，跳号 {gaps}，坏帧 {bad}）---")
            if counts:
                named = ", ".join(
                    f"{PKT_NAMES.get(k, k)}={v}" for k, v in sorted(counts.items())
                )
                print(f"    UDP 包：{named}")
            else:
                print("    UDP 包：（还没收到 —— 检查 TALOS_IPC_REMOTE 是否指向本机）")
            if pub:
                print(f"    仿真 publisher 源地址：{pub[0]}:{pub[1]}  ← 云台指令必须回这里")
            if sync:
                print(f"    仿真 sync 源地址：{sync[0]}:{sync[1]}")
    except KeyboardInterrupt:
        print("\n退出中...")
    finally:
        stop.set()
        udp_sock.close()
        tcp_sock.close()
        with stats.lock:
            print(f"\n汇总：图像 {stats.frames} 帧，坏帧 {stats.bad_frames}，"
                  f"跳号 {stats.seq_gaps}，UDP 包 {sum(stats.pkt_counts.values())} 个")
        sys.exit(0)


if __name__ == "__main__":
    main()
