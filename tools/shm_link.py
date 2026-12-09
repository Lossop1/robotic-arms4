# -*- coding: utf-8 -*-
"""IPC v1 共享内存客户端（POSIX /dev/shm）。

布局与 rt/src/shm.hpp、docs/ipc-v1.md §10.1 一致：
控制块 + 命令 seqlock 槽 + 遥测 SPSC 环 + 事件环。
UDP 路径保留；本模块只在 Linux/POSIX 可用。
"""
from __future__ import annotations

import mmap
import os
import struct
import time
from pathlib import Path

import ipc_v1
from robot_link import LinkError, UdpRobotLink

MAGIC = b"RCIPSHM1"
VERSION = 1

OFF_VERSION = 8
OFF_SCHEMA = 12
OFF_MAX_AXES = 16
OFF_RT_STATE = 20
OFF_READY = 28
OFF_HB_RT = 32
OFF_HB_PY = 40
OFF_CMD_SEQ = 48
OFF_CMD_LEN = 56
OFF_CMD_BUF = 64
CMD_BUF_SIZE = 512

OFF_TELEM_HEAD = 576
OFF_TELEM_TAIL = 584
OFF_TELEM_DROPS = 592
OFF_TELEM_SLOT = 600
OFF_TELEM_CAP = 604
OFF_EVENT_HEAD = 608
OFF_EVENT_TAIL = 616
OFF_EVENT_DROPS = 624
OFF_EVENT_SLOT = 632
OFF_EVENT_CAP = 636

TELEM_RING = 4096
TELEM_SLOT_SIZE = 512
TELEM_CAP = 1024
EVENT_RING = TELEM_RING + TELEM_SLOT_SIZE * TELEM_CAP
EVENT_SLOT_SIZE = 64
EVENT_CAP = 256
SIZE = EVENT_RING + EVENT_SLOT_SIZE * EVENT_CAP


class ShmRobotLink(UdpRobotLink):
    def __init__(self, profile, name="rt", timeout=5.0):
        super().__init__(profile, cmd_port=0, host="127.0.0.1",
                         timeout=timeout)
        self.name = name
        self.fd = None
        self.mm = None

    # ------------------------------------------------------------ 连接
    def connect(self):
        path = f"/dev/shm/robotctl-{self.name}"
        deadline = time.monotonic() + self.timeout
        while not Path(path).exists():
            if time.monotonic() >= deadline:
                raise LinkError(f"共享内存不存在：{path}（仅 Linux/POSIX）")
            time.sleep(0.02)
        self.fd = os.open(path, os.O_RDWR)
        self.mm = mmap.mmap(self.fd, SIZE)
        if bytes(self.mm[0:8]) != MAGIC:
            raise LinkError("共享内存 magic 不匹配")
        if self._u32(OFF_VERSION) != VERSION:
            raise LinkError("共享内存版本不匹配")
        if self._u32(OFF_SCHEMA) != ipc_v1.schema_hash():
            raise LinkError("共享内存 schema_hash 不匹配")
        if self._u32(OFF_MAX_AXES) < self.n:
            raise LinkError("共享内存轴数不足")
        while self._u32(OFF_READY) != 1:
            if time.monotonic() >= deadline:
                raise LinkError("实时层未 ready")
            time.sleep(0.01)

        self._send(ipc_v1.CMD_HEARTBEAT, q=[0] * self.n)
        while time.monotonic() < deadline:
            self._drain(0.02)
            if len(self.state.pos_counts) == self.n:
                self._target = list(self.state.pos_counts)
                return
        raise LinkError("未收到共享内存遥测")

    # ------------------------------------------------------------ 读写
    def _u32(self, off):
        return struct.unpack_from("<I", self.mm, off)[0]

    def _u64(self, off):
        return struct.unpack_from("<Q", self.mm, off)[0]

    def _put32(self, off, v):
        struct.pack_into("<I", self.mm, off, int(v) & 0xFFFFFFFF)

    def _put64(self, off, v):
        struct.pack_into("<Q", self.mm, off, int(v) & 0xFFFFFFFFFFFFFFFF)

    def _send(self, flags, q=None):
        if self.mm is None:
            raise LinkError("未连接")
        if q is None:
            q = self._target if self._target is not None else [0] * self.n
        msg = dict(type="command", seq=self.seq,
                   t_mono_ns=time.monotonic_ns(), flags=int(flags),
                   axes=[dict(q_cmd_counts=int(round(c)), mode=8) for c in q])
        raw = ipc_v1.encode(msg)
        if len(raw) > CMD_BUF_SIZE:
            raise LinkError("command 超过共享内存槽")
        seq = self._u64(OFF_CMD_SEQ)
        odd = (seq + 1) | 1
        self._put64(OFF_CMD_SEQ, odd)
        self._put32(OFF_CMD_LEN, len(raw))
        self.mm[OFF_CMD_BUF:OFF_CMD_BUF + len(raw)] = raw
        self._put64(OFF_CMD_SEQ, odd + 1)
        self._put64(OFF_HB_PY, time.monotonic_ns())
        self.seq = (self.seq + 1) & 0xFFFFFFFF

    def _drain_ring(self, ring, head_off, tail_off, cap, slot_size, handle):
        tail = self._u64(tail_off)
        head = self._u64(head_off)
        while tail < head:
            base = ring + (tail % cap) * slot_size
            hdr = bytes(self.mm[base:base + 32])
            if len(hdr) < 32:
                break
            payload_bytes = struct.unpack_from("<I", hdr, 24)[0]
            total = 32 + payload_bytes
            if total > slot_size:
                tail += 1
                continue
            raw = bytes(self.mm[base:base + total])
            try:
                handle(ipc_v1.decode(raw))
            except ipc_v1.IpcError:
                self.decode_errors += 1
            tail += 1
            self._put64(tail_off, tail)
            head = self._u64(head_off)

    def _drain(self, seconds):
        if self.mm is None:
            return
        deadline = time.monotonic() + seconds
        while True:
            before = self._u64(OFF_TELEM_TAIL)
            self._drain_ring(TELEM_RING, OFF_TELEM_HEAD, OFF_TELEM_TAIL,
                             TELEM_CAP, TELEM_SLOT_SIZE, self._handle)
            self._drain_ring(EVENT_RING, OFF_EVENT_HEAD, OFF_EVENT_TAIL,
                             EVENT_CAP, EVENT_SLOT_SIZE, self._handle)
            if time.monotonic() >= deadline:
                return
            if self._u64(OFF_TELEM_TAIL) == before:
                time.sleep(0.001)

    def close(self):
        if self.mm is not None:
            try:
                self.mm.close()
            finally:
                self.mm = None
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None
