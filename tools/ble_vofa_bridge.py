#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BLE -> VOFA+ 桥接工具
================================================================================

板子上的蓝牙模块是 **BLE**，不会在 Windows 上生成 SPP 串口，所以 VOFA+
（只认 COM 口）直接连不上。这个脚本做两件事：

    BLE 模块 --notify--> 本脚本 --虚拟串口--> VOFA+（FireWater 协议照旧）

用法
--------------------------------------------------------------------------------
1) 先扫一下有哪些设备（找名字）：

       python ble_vofa_bridge.py --list

2) 探一下模块的 service / characteristic，并直接把收到的文本打到控制台
   （这一步用来确认"固件 -> UART -> BLE notify"这条链路是通的）：

       python ble_vofa_bridge.py --probe --name BM16

3) 确认能收到 -0.012,0.004,... 这种行之后，把数据喂给虚拟串口给 VOFA+ 用：

       python ble_vofa_bridge.py --name BM16 --port COM10 --baud 9600

   其中 COM10 是 com0com 造出来的虚拟串口对里"给 VOFA+ 用"的那一端，
   VOFA+ 连 COM11（配对的另一端），协议选 FireWater。

依赖
--------------------------------------------------------------------------------
    pip install bleak
    pip install pyserial          （只有 --port 模式需要）

    com0com（Windows 虚拟串口对）：http://com0com.sourceforge.net/

说明
--------------------------------------------------------------------------------
* BLE 的 notify 一包最多 20 字节，一行 40 字节的 FireWater 会被拆成 2~3 包。
  所以这里**只做字节流的原样转发**，不要按行重组 —— 虚拟串口和 VOFA+ 都是按
  字节流处理的，重组反而会把换行弄丢。
* 模块的 UART 波特率由模块自己决定（本工程默认 9600），BLE 这边不需要关心；
  --baud 只影响喂给虚拟串口的速度，一般 9600 / 115200 都行。
* 有些模块需要先往写特征值发一条"开始上报"的命令，用 --write-hex 传，
  例如 --write-hex 01 或者 --write-hex 0100。
"""

import argparse
import asyncio
import sys
import time

try:
    from bleak import BleakClient, BleakScanner
except ImportError:  # pragma: no cover
    sys.stderr.write("缺少依赖 bleak：pip install bleak\n")
    raise SystemExit(2)


# ------------------------------------------------------------------------------
# 设备扫描
# ------------------------------------------------------------------------------

async def cmd_list(timeout: float) -> int:
    """列出附近的 BLE 设备。"""
    print(f"扫描中（{timeout:.0f}s）……\n")
    devices = await BleakScanner.discover(timeout=timeout, return_adv=True)

    rows = []
    for _, (dev, adv) in devices.items():
        name = dev.name or adv.local_name or "(无名)"
        rows.append((name, dev.address, adv.rssi))

    rows.sort(key=lambda r: (-(r[2] if r[2] is not None else -999)))

    print(f"{'名称':<24} {'地址':<20} RSSI")
    print("-" * 56)
    for name, addr, rssi in rows:
        print(f"{name:<24} {addr:<20} {rssi}")

    print(f"\n共 {len(rows)} 个设备。")
    print("如果没看到你的模块：确认手机/电脑都没连着它，模块断电重开，并贴近到 1m 内。")
    return 0


async def find_device(name_filter, address, timeout: float):
    """按名字子串或地址找设备。"""
    print(f"寻找设备（{timeout:.0f}s）：name~{name_filter!r} addr={address!r}")
    devices = await BleakScanner.discover(timeout=timeout, return_adv=True)

    for _, (dev, adv) in devices.items():
        cand = " ".join(x for x in (dev.name, adv.local_name) if x) or ""
        if address and dev.address.upper() == address.upper():
            return dev
        if name_filter and name_filter.lower() in cand.lower():
            print(f"找到：{cand or dev.address}  [{dev.address}]")
            return dev

    return None


# ------------------------------------------------------------------------------
# 连上之后：列出特征值 / 订阅 / 转发
# ------------------------------------------------------------------------------

def describe_services(client: BleakClient):
    """打印所有 service / characteristic，并返回可通知的特征值列表。"""
    notifiable = []

    print("\n服务与特征值：")
    for service in client.services:
        print(f"  [service] {service.uuid}  {service.description}")
        for ch in service.characteristics:
            props = ",".join(ch.properties)
            print(f"    [char ] {ch.uuid}  ({props})  {ch.description}")
            if ("notify" in ch.properties) or ("indicate" in ch.properties):
                notifiable.append(ch)
    print()

    return notifiable


async def run(name_filter, address, timeout, char_uuid, write_hex,
              out_port, baud, raw, duration):
    dev = await find_device(name_filter, address, timeout)
    if dev is None:
        print("没找到设备。先用 --list 看看名字，再用 --name 传名字的一部分。", file=sys.stderr)
        return 1

    ser = None
    if out_port:
        try:
            import serial  # pyserial
        except ImportError:
            sys.stderr.write("缺少依赖 pyserial：pip install pyserial\n")
            return 2
        ser = serial.Serial(out_port, baud, timeout=0)
        print(f"已打开虚拟串口 {out_port} @ {baud}")

    # ---- 收到的数据处理 ----
    state = {"bytes": 0, "lines": 0, "chunks": 0, "t0": time.time()}
    tail = {"text": ""}

    def on_notify(_sender, data: bytearray):
        state["chunks"] += 1
        state["bytes"] += len(data)

        if raw:
            print(" ".join(f"{b:02X}" for b in data))
        else:
            text = data.decode("utf-8", errors="replace")
            tail["text"] += text
            while "\n" in tail["text"]:
                line, tail["text"] = tail["text"].split("\n", 1)
                state["lines"] += 1
                line = line.rstrip("\r")
                stamp = time.strftime("%H:%M:%S")
                print(f"[{stamp}] {line}")

        # 往虚拟串口喂原始字节（不重组，见文件头说明）
        if ser is not None:
            ser.write(bytes(data))

    print(f"\n连接 {dev.name or dev.address} ...")
    async with BleakClient(dev) as client:
        print(f"已连接（MTU={client.mtu_size}）")

        notifiable = describe_services(client)

        if char_uuid:
            targets = [c for c in notifiable if c.uuid.lower().startswith(char_uuid.lower())]
            if not targets:
                print(f"指定的特征值 {char_uuid} 不支持 notify，先看上面列出来的清单。",
                      file=sys.stderr)
                return 1
        else:
            targets = notifiable

        if not targets:
            print("没有任何可 notify 的特征值 —— 说明这个模块的数据不是靠 notify 发的，"
                  "或者需要先写一条命令。把上面的清单发我。", file=sys.stderr)
            return 1

        for ch in targets:
            print(f"订阅 {ch.uuid} ...")
            await client.start_notify(ch, on_notify)

        if write_hex:
            payload = bytes.fromhex(write_hex.replace(" ", ""))
            wchars = [c for s in client.services for c in s.characteristics
                      if "write" in c.properties or "write-without-response" in c.properties]
            if wchars:
                print(f"写 {payload.hex()} -> {wchars[0].uuid}")
                await client.write_gatt_char(wchars[0], payload, response=False)
            else:
                print("没有可写的特征值，跳过 --write-hex", file=sys.stderr)

        print("\n等待数据……（Ctrl+C 结束）\n")
        try:
            t0 = time.time()
            while True:
                await asyncio.sleep(0.5)
                if duration and (time.time() - t0) >= duration:
                    break
        except KeyboardInterrupt:
            print("\n手动停止。")
        finally:
            for ch in targets:
                try:
                    await client.stop_notify(ch)
                except Exception:
                    pass

    dt = max(time.time() - state["t0"], 1e-6)
    print(f"\n统计：{state['chunks']} 包 / {state['bytes']} 字节 / "
          f"{state['lines']} 行，平均 {state['bytes'] / dt:.0f} B/s")

    if ser is not None:
        ser.close()

    if state["bytes"] == 0:
        print("\n一包都没收到。依次确认：")
        print("  1. 板子上 BT -> Send 已经打开（Status 显示 SEND 10Hz）；")
        print("  2. 订阅的特征值对不对（有些模块收数据是另一个 UUID，看上面的清单）；")
        print("  3. 模块的 UART 波特率和固件里 APP_BT_BAUD 是否一致；")
        print("  4. 模块是不是需要先写一条'开始上报'命令，试试 --write-hex。")

    return 0


# ------------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(
        description="把 BLE 模块 notify 出来的 FireWater 文本转发给虚拟串口 / VOFA+",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="示例：\n"
               "  python ble_vofa_bridge.py --list\n"
               "  python ble_vofa_bridge.py --probe --name BM16\n"
               "  python ble_vofa_bridge.py --name BM16 --port COM10 --baud 9600\n")

    ap.add_argument("--list", action="store_true", help="只扫描并列出设备")
    ap.add_argument("--probe", action="store_true",
                    help="连上后列出服务/特征值，并把收到的文本打到控制台（不转发串口）")
    ap.add_argument("--name", default=None, help="设备名的一部分（不区分大小写）")
    ap.add_argument("--address", default=None, help="直接用 MAC/UUID 指定设备")
    ap.add_argument("--timeout", type=float, default=8.0, help="扫描超时秒数（默认 8）")
    ap.add_argument("--uuid", default=None,
                    help="只订阅这个特征值（UUID 前缀即可，默认订阅全部可通知的）")
    ap.add_argument("--write-hex", default=None,
                    help="连接后先往第一个可写特征值发一串 hex，例如 01 或 0100")
    ap.add_argument("--port", default=None,
                    help="转发到哪个串口（com0com 虚拟串口，如 COM10）")
    ap.add_argument("--baud", type=int, default=9600, help="虚拟串口波特率（默认 9600）")
    ap.add_argument("--raw", action="store_true", help="打印原始 hex，不按文本解析")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="跑多少秒后自动退出（0 = 一直跑）")

    args = ap.parse_args()

    if args.list:
        return asyncio.run(cmd_list(args.timeout))

    if not (args.name or args.address):
        ap.print_help()
        print("\n需要 --name 或 --address（先用 --list 看一眼）。", file=sys.stderr)
        return 2

    out_port = None if args.probe else args.port

    return asyncio.run(run(args.name, args.address, args.timeout, args.uuid,
                          args.write_hex, out_port, args.baud, args.raw,
                          args.duration))


if __name__ == "__main__":
    raise SystemExit(main())
