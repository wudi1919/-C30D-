#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""回放 VOFA 命令组：原始曲线值缩小后，按大端 AA 55 帧发送。

协议（与 BlueTooth_MACCar1.0 / MAC_WheelTec 固件一致，帧格式不改）：
    AA 55 | Vx int16 大端 (mm/s) | Vy int16 大端 (mm/s) | omega int16 大端 (车轮 RPM)

VOFA 的 .cmds.json 里，Vx/Vy/omega 是按“小端 int16”记录的原始曲线值。
本脚本：
    1) 从帧里按小端解出原始值；
    2) Vx/Vy 乘以 --scale（默认 0.04）并限幅到 ±1400 mm/s（固件 1.4 m/s 上限）；
    3) 按大端重新打包成 8 字节 AA 55 帧；
    4) 按每条命令的 loop_ms（默认 100ms）节奏发送。

用法：
    py tools\\send_cmds.py --dry-run
    py tools\\send_cmds.py --port COM7
    py tools\\send_cmds.py --port COM7 --scale 0.03 --repeat 3
    py tools\\send_cmds.py --port COM7 "d:\\Vofa(buff)\\命令组2.cmds.json"

依赖：pyserial（--dry-run 不需要）
    py -m pip install pyserial
"""

import argparse
import json
import os
import struct
import sys
import time

# 与固件 Chassis_Control.c / Chassis_Control.h 对应
CMD_LIMIT_MM_S = 1400      # CMD_VXY_MAX(1.40 m/s) * CMD_SCALE(1000)
OMEGA_LIMIT_RPM = 200      # CHASSIS_SPIN_RPM_MAX

DEFAULT_FILES = [
    r"d:\Vofa(buff)\命令组0.cmds.json",
    r"d:\Vofa(buff)\命令组1.cmds.json",
    r"d:\Vofa(buff)\命令组2.cmds.json",
]


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def parse_hex_bytes(raw):
    """把 "AA 55 CF C7 ..." 解析成 bytes；非法返回 None。"""
    try:
        return bytes(int(tok, 16) for tok in raw.split())
    except (ValueError, TypeError):
        return None


def load_group(path, scale):
    """读取一个 .cmds.json，返回 [(命令名, 原值, 发送帧, 间隔秒), ...]。"""
    with open(path, "r", encoding="utf-8") as f:
        doc = json.load(f)

    ctx = doc.get("ctx", {})
    group_name = ctx.get("name") or os.path.basename(path)
    items = []

    for sub in ctx.get("subCmds", []):
        name = sub.get("name", "?")
        data = parse_hex_bytes((sub.get("cmd_hex") or "").strip())

        # 兼容命令组里 hex 开关误关的帧：cmd_hex 实际存的是 ASCII "AA 55 30 75 ..."
        if data and not (len(data) >= 2 and data[0] == 0xAA and data[1] == 0x55):
            try:
                text = data.decode("ascii").strip()
                if text.upper().startswith("AA 55"):
                    data = parse_hex_bytes(text)
            except UnicodeDecodeError:
                pass

        if data is None or len(data) < 8 or data[0] != 0xAA or data[1] != 0x55:
            print("[跳过] %s / %s：不是合法 AA 55 帧" % (group_name, name))
            continue

        # VOFA 文件里是小端 int16
        vx0, vy0, om0 = struct.unpack("<hhh", data[2:8])

        # 缩放到车体能力内，再按大端打包
        vx = clamp(int(round(vx0 * scale)), -CMD_LIMIT_MM_S, CMD_LIMIT_MM_S)
        vy = clamp(int(round(vy0 * scale)), -CMD_LIMIT_MM_S, CMD_LIMIT_MM_S)
        om = clamp(int(om0), -OMEGA_LIMIT_RPM, OMEGA_LIMIT_RPM)
        frame = b"\xAA\x55" + struct.pack(">hhh", vx, vy, om)

        delay_ms = sub.get("loop_ms", 100)
        items.append((name, vx0, frame, max(delay_ms, 1) / 1000.0))

    return group_name, items


def frame_str(frame):
    return " ".join("%02X" % b for b in frame)


def send_bytes(ser, data):
    ser.write(data)
    ser.flush()


def pump(ser):
    """把 MCU 回传的 RX 回显 / T:A:D 遥测打印出来（非阻塞）。"""
    try:
        n = ser.in_waiting
        if n:
            text = ser.read(n).decode("ascii", errors="replace")
            for line in text.splitlines():
                line = line.strip()
                if line:
                    print("   << %s" % line)
    except Exception:
        pass


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    ap = argparse.ArgumentParser(description="VOFA 命令组 -> 缩放 -> 大端 AA 55 帧发送")
    ap.add_argument("files", nargs="*", help=".cmds.json 路径（默认使用 Vofa(buff) 三组）")
    ap.add_argument("--port", help="串口，例如 COM7")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--scale", type=float, default=0.04, help="原始值缩放系数（默认 0.04）")
    ap.add_argument("--gap-ms", type=int, default=None, help="覆盖每条命令的发送间隔(ms)")
    ap.add_argument("--repeat", type=int, default=1, help="整组重复次数（默认 1）")
    ap.add_argument("--stop-frames", type=int, default=1, help="每组结束后补发的 0 帧数量")
    ap.add_argument("--monitor", action="store_true", help="打印 MCU 回传的 RX 回显和 T/A/D 遥测")
    ap.add_argument("--const", type=float, default=None,
                    help="诊断用：直接发一个恒定速度，例 --const 500")
    ap.add_argument("--axis", choices=("vx", "vy", "omega"), default="vx",
                    help="--const 作用的轴（默认 vx；vy 单位 mm/s，omega 单位车轮 RPM）")
    ap.add_argument("--seconds", type=float, default=3.0, help="--const 持续秒数（默认 3）")
    ap.add_argument("--list-ports", action="store_true", help="列出本机串口后退出")
    ap.add_argument("--pid", nargs=3, type=int, metavar=("KP100", "KI100", "KD100"),
                    help="在线设置四轮速度环 PID（BB 66 05 帧，参数×100），例 --pid 25 1 0")
    ap.add_argument("--no-clamp", action="store_true",
                    help="--const 不做主机侧 ±1400 限幅，用于测固件最大能力")
    ap.add_argument("--dry-run", action="store_true", help="只打印不发串口")
    args = ap.parse_args()

    if args.list_ports:
        import serial.tools.list_ports as list_ports
        for p in list_ports.comports():
            print("%-8s | %s | %s" % (p.device, p.description, p.hwid))
        return

    groups = []
    if args.const is None:
        files = args.files if args.files else DEFAULT_FILES
        for path in files:
            if not os.path.isfile(path):
                ap.error("文件不存在: %s" % path)
            groups.append(load_group(path, args.scale))

    if args.dry_run:
        print("=== DRY RUN（不打开串口）scale=%g ===" % args.scale)
    else:
        if not args.port:
            ap.error("发送模式需要 --port COMx；只看数据请加 --dry-run")
        try:
            import serial  # noqa: F401
        except ImportError:
            ap.error("缺少 pyserial，请先执行: py -m pip install pyserial")

    # 打印换算表
    for name, items in groups:
        print("--- %s ---" % name)
        for cmd, orig, frame, delay in items:
            print("  %-6s 原值=%7d  ->  %5d mm/s  | %s | %.0f ms"
                  % (cmd, orig, struct.unpack(">h", frame[2:4])[0],
                     frame_str(frame), delay * 1000.0))

    ser = None
    zero = b"\xAA\x55" + struct.pack(">hhh", 0, 0, 0)
    try:
        if not args.dry_run:
            import serial
            ser = serial.Serial(args.port, args.baud, timeout=0.2)
            print("已打开 %s @ %d" % (args.port, args.baud))
            if args.monitor:
                print("监听中：正常应看到 << RX(8):AA 55 ... 和周期性 << T:... A:... D:...")
            if args.pid:
                kp100, ki100, kd100 = args.pid
                bb = bytes([0xBB, 0x66, 0x05,
                            kp100 & 0xFF, ki100 & 0xFF, kd100 & 0xFF])
                send_bytes(ser, bb)
                print(">> 在线设置四轮 PID：Kp=%.2f Ki=%.2f Kd=%.2f | %s"
                      % (kp100 / 100.0, ki100 / 100.0, kd100 / 100.0, frame_str(bb)))
                if args.monitor:
                    time.sleep(0.05)
                    pump(ser)

        if args.const is not None:
            v = int(round(args.const))
            if not args.no_clamp:
                lim = OMEGA_LIMIT_RPM if args.axis == "omega" else CMD_LIMIT_MM_S
                v = clamp(v, -lim, lim)
            v = int(clamp(v, -32767, 32767))
            frame = b"\xAA\x55" + struct.pack(
                ">hhh",
                v if args.axis == "vx" else 0,
                v if args.axis == "vy" else 0,
                v if args.axis == "omega" else 0)
            print(">> 恒定测试：%s=%d，持续 %.1f s | %s" % (args.axis, v, args.seconds, frame_str(frame)))
            t_end = time.time() + max(args.seconds, 0.1)
            while time.time() < t_end:
                if ser is not None:
                    send_bytes(ser, frame)
                    if args.monitor:
                        pump(ser)
                else:
                    print("   %s" % frame_str(frame))
                time.sleep(0.1)

            # 停车段监视：持续发 0，观察 A 是否收敛、D 是否归零且不来回跳
            if ser is not None and args.monitor:
                print(">> 停车监视 2s（观察 A→0、D→0）")
                t_end = time.time() + 2.0
                while time.time() < t_end:
                    send_bytes(ser, zero)
                    pump(ser)
                    time.sleep(0.1)
        else:
            for r in range(max(args.repeat, 1)):
                if args.repeat > 1:
                    print("=== 第 %d/%d 轮 ===" % (r + 1, args.repeat))
                for name, items in groups:
                    print(">> 发送 %s（%d 条）" % (name, len(items)))
                    for cmd, orig, frame, delay in items:
                        gap = args.gap_ms / 1000.0 if args.gap_ms is not None else delay
                        if ser is not None:
                            send_bytes(ser, frame)
                            if args.monitor:
                                pump(ser)
                        else:
                            print("   %s" % frame_str(frame))
                        time.sleep(gap)
                    # 每组结束后补发 0，确保停稳
                    for _ in range(max(args.stop_frames, 0)):
                        if ser is not None:
                            send_bytes(ser, zero)
                        time.sleep(0.1)
                    time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n中断，发送停车帧...")
    finally:
        if ser is not None:
            try:
                for _ in range(3):
                    send_bytes(ser, zero)
                    time.sleep(0.1)
            except Exception:
                pass
            ser.close()
            print("串口已关闭，已发送停车帧")
        else:
            print("DRY RUN 结束（未访问串口）")


if __name__ == "__main__":
    main()
