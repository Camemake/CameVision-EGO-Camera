#!/usr/bin/env python3
"""Create a mountable ext2 image and copy a directory into it."""
from __future__ import annotations

import os
import struct
from pathlib import Path

BLOCK = 4096
INODE_SIZE = 128
DIRECT = 12
PTRS = BLOCK // 4


def _u16(v: int) -> bytes:
    return struct.pack("<H", v)


def _u32(v: int) -> bytes:
    return struct.pack("<I", v)


class Ext2:
    def __init__(self, size: int):
        groups = (size + 32768 * BLOCK - 1) // (32768 * BLOCK)
        self.blocks = size // BLOCK
        self.blocks_per_group = min(32768, self.blocks)
        self.group_count = (self.blocks + self.blocks_per_group - 1) // self.blocks_per_group
        self.inodes_per_group = 2048
        self.inodes = self.inodes_per_group * self.group_count
        self.inode_blocks = (self.inodes_per_group * INODE_SIZE + BLOCK - 1) // BLOCK
        self.img = bytearray(self.blocks * BLOCK)
        self.next_inode = 11
        self._init_meta()
        self._write_dir(2, 2, [])

    def _gdesc(self, g: int) -> int:
        return BLOCK + g * 32

    def _group_base(self, g: int) -> int:
        return g * self.blocks_per_group

    def _bitmap_blocks(self, g: int) -> tuple[int, int, int]:
        base = self._group_base(g)
        bb = base + (1 if g == 0 else 0)
        if g == 0:
            bb = 2
        ib = bb + 1
        it = ib + 1
        return bb, ib, it

    def _init_meta(self) -> None:
        used_in_g0 = 2 + 1 + 1 + 1 + self.inode_blocks
        sb = bytearray(1024)
        sb[0:4] = _u32(self.inodes)
        sb[4:8] = _u32(self.blocks)
        sb[8:12] = _u32(0)
        free_blocks = self.blocks - used_in_g0 - (self.group_count - 1) * (2 + 1 + self.inode_blocks)
        sb[12:16] = _u32(max(free_blocks, 0))
        sb[16:20] = _u32(self.inodes - 10)
        sb[20:24] = _u32(0)
        sb[24:28] = _u32(2)
        sb[32:36] = _u32(self.blocks_per_group)
        sb[36:40] = _u32(self.blocks_per_group)
        sb[40:44] = _u32(self.inodes_per_group)
        sb[56:58] = _u16(0xEF53)
        sb[58:60] = _u16(1)
        sb[76:80] = _u32(1)
        sb[84:88] = _u32(11)
        sb[88:90] = _u16(INODE_SIZE)
        sb[92:96] = _u32(0)
        sb[96:100] = _u32(0x2)
        self.img[1024:2048] = sb
        for g in range(self.group_count):
            bb, ib, it = self._bitmap_blocks(g)
            off = self._gdesc(g)
            self.img[off : off + 32] = (
                _u32(bb) + _u32(ib) + _u32(it) + _u16(0) + _u16(0) + _u16(0) + b"\x00" * 14
            )
            self._mark_block(bb)
            self._mark_block(ib)
            for i in range(self.inode_blocks):
                self._mark_block(it + i)
            if g == 0:
                self._mark_block(0)
                self._mark_block(1)
            self.img[ib * BLOCK] = 0xFF
            self.img[ib * BLOCK + 1] = 0x03
        self._recount()
        self._put_inode(2, mode=0x41ED, links=2, blocks=[], size=0)

    def _mark_block(self, blk: int) -> None:
        g = blk // self.blocks_per_group
        local = blk % self.blocks_per_group
        bb, _, _ = self._bitmap_blocks(g)
        self.img[bb * BLOCK + (local // 8)] |= 1 << (local % 8)

    def _alloc_block(self) -> int:
        for g in range(self.group_count):
            bb, _, _ = self._bitmap_blocks(g)
            base = self._group_base(g)
            for local in range(self.blocks_per_group):
                blk = base + local
                if blk >= self.blocks:
                    break
                bit = self.img[bb * BLOCK + (local // 8)]
                if (bit >> (local % 8)) & 1:
                    continue
                self._mark_block(blk)
                self.img[blk * BLOCK : (blk + 1) * BLOCK] = b"\x00" * BLOCK
                self._recount()
                return blk
        raise SystemExit("ext2 image full")

    def _recount(self) -> None:
        free_b = 0
        for g in range(self.group_count):
            bb, _, _ = self._bitmap_blocks(g)
            used = 0
            for local in range(self.blocks_per_group):
                blk = self._group_base(g) + local
                if blk >= self.blocks:
                    break
                if (self.img[bb * BLOCK + (local // 8)] >> (local % 8)) & 1:
                    used += 1
                else:
                    free_b += 1
            off = self._gdesc(g)
            self.img[off + 12 : off + 14] = _u16(self.blocks_per_group - used if g < self.group_count else 0)
        self.img[1024 + 12 : 1024 + 16] = _u32(free_b)

    def _inode_off(self, ino: int) -> int:
        idx = ino - 1
        g = idx // self.inodes_per_group
        local = idx % self.inodes_per_group
        _, _, it = self._bitmap_blocks(g)
        return it * BLOCK + local * INODE_SIZE

    def _put_inode(self, ino: int, mode: int, links: int, blocks: list[int], size: int) -> None:
        raw = bytearray(INODE_SIZE)
        raw[0:2] = _u16(mode)
        raw[4:8] = _u32(size)
        raw[26:28] = _u16(links)
        raw[28:32] = _u32(((size + BLOCK - 1) // BLOCK) * (BLOCK // 512))
        ptrs = blocks[:15] + [0] * (15 - len(blocks[:15]))
        for i, p in enumerate(ptrs):
            raw[40 + 4 * i : 44 + 4 * i] = _u32(p)
        off = self._inode_off(ino)
        self.img[off : off + INODE_SIZE] = raw

    def _read_inode_blocks(self, ino: int) -> list[int]:
        raw = self.img[self._inode_off(ino) : self._inode_off(ino) + INODE_SIZE]
        return [struct.unpack_from("<I", raw, 40 + 4 * i)[0] for i in range(15)]

    def _write_dir(self, ino: int, parent: int, entries: list[tuple[str, int, int]]) -> None:
        items = [(".", ino, 2), ("..", parent, 2)] + entries
        blob = bytearray()
        for i, (name, nino, ftype) in enumerate(items):
            nb = name.encode("ascii")
            rec = 8 + ((len(nb) + 3) & ~3)
            if i == len(items) - 1:
                rec = BLOCK - (len(blob) % BLOCK)
                if rec < 8 + len(nb):
                    rec = 8 + ((len(nb) + 3) & ~3)
            blob += _u32(nino) + _u16(rec) + bytes([len(nb), ftype]) + nb
            blob += b"\x00" * (rec - 8 - len(nb))
        if len(blob) % BLOCK:
            need = BLOCK - (len(blob) % BLOCK)
            if need and len(blob) >= 8:
                last = len(blob) - 8
        self._write_inode_data(ino, 0x41ED, 2 + sum(1 for e in entries if e[2] == 2), bytes(blob))

    def _alloc_data_tree(self, data: bytes) -> list[int]:
        n = (len(data) + BLOCK - 1) // BLOCK or 1
        data_blocks = [self._alloc_block() for _ in range(n)]
        for i, blk in enumerate(data_blocks):
            chunk = data[i * BLOCK : (i + 1) * BLOCK]
            self.img[blk * BLOCK : blk * BLOCK + len(chunk)] = chunk
        ptrs = [0] * 15
        for i in range(min(DIRECT, n)):
            ptrs[i] = data_blocks[i]
        if n > DIRECT:
            sib = self._alloc_block()
            ptrs[12] = sib
            extra = data_blocks[DIRECT : DIRECT + PTRS]
            raw = b"".join(_u32(x) for x in extra) + b"\x00" * (BLOCK - 4 * len(extra))
            self.img[sib * BLOCK : sib * BLOCK + BLOCK] = raw[:BLOCK]
        if n > DIRECT + PTRS:
            dib = self._alloc_block()
            ptrs[13] = dib
            rest = data_blocks[DIRECT + PTRS :]
            sibs = []
            for i in range(0, len(rest), PTRS):
                sib = self._alloc_block()
                chunk = rest[i : i + PTRS]
                raw = b"".join(_u32(x) for x in chunk) + b"\x00" * (BLOCK - 4 * len(chunk))
                self.img[sib * BLOCK : sib * BLOCK + BLOCK] = raw[:BLOCK]
                sibs.append(sib)
            raw = b"".join(_u32(x) for x in sibs) + b"\x00" * (BLOCK - 4 * len(sibs))
            self.img[dib * BLOCK : dib * BLOCK + BLOCK] = raw[:BLOCK]
        return ptrs

    def _write_inode_data(self, ino: int, mode: int, links: int, data: bytes) -> None:
        ptrs = self._alloc_data_tree(data)
        self._put_inode(ino, mode=mode, links=links, blocks=ptrs, size=len(data))

    def mkdir(self, parent: int, name: str) -> int:
        ino = self.next_inode
        self.next_inode += 1
        self._write_dir(ino, parent, [])
        self._add_dirent(parent, name, ino, 2)
        return ino

    def add_file(self, parent: int, name: str, data: bytes, mode: int = 0x81A4) -> int:
        ino = self.next_inode
        self.next_inode += 1
        self._write_inode_data(ino, mode, 1, data)
        self._add_dirent(parent, name, ino, 1)
        return ino

    def _add_dirent(self, parent: int, name: str, ino: int, ftype: int) -> None:
        raw = self.img[self._inode_off(parent) : self._inode_off(parent) + INODE_SIZE]
        size = struct.unpack_from("<I", raw, 4)[0]
        blk0 = struct.unpack_from("<I", raw, 40)[0]
        data = bytearray(self.img[blk0 * BLOCK : blk0 * BLOCK + max(size, BLOCK)])
        nb = name.encode("ascii")
        need = 8 + ((len(nb) + 3) & ~3)
        pos = 0
        last = 0
        while pos + 8 <= len(data):
            rec = struct.unpack_from("<H", data, pos + 4)[0]
            nlen = data[pos + 6]
            used = 8 + ((nlen + 3) & ~3)
            last = pos
            if rec == 0:
                break
            pos += rec
        rec = struct.unpack_from("<H", data, last + 4)[0]
        nlen = data[last + 6]
        used = 8 + ((nlen + 3) & ~3)
        if rec - used >= need:
            data[last + 4 : last + 6] = _u16(used)
            ins = last + used
            remain = rec - used
            data[ins : ins + 8] = _u32(ino) + _u16(remain) + bytes([len(nb), ftype])
            data[ins + 8 : ins + 8 + len(nb)] = nb
        else:
            raise SystemExit(f"directory block full for {name}")
        self.img[blk0 * BLOCK : blk0 * BLOCK + BLOCK] = bytes(data[:BLOCK]) + bytes(max(0, BLOCK - len(data[:BLOCK])))
        new_size = max(size, BLOCK)
        self._put_inode(
            parent,
            mode=0x41ED,
            links=struct.unpack_from("<H", raw, 26)[0] + (1 if ftype == 2 else 0),
            blocks=[blk0] + [0] * 14,
            size=new_size,
        )

    def add_tree(self, src: Path, parent: int = 2) -> None:
        for p in sorted(src.iterdir(), key=lambda x: x.name):
            if p.name.startswith("."):
                continue
            if p.is_dir():
                child = self.mkdir(parent, p.name)
                self.add_tree(p, child)
            elif p.is_file():
                mode = 0x81ED if os.access(p, os.X_OK) or p.suffix in {".sh"} else 0x81A4
                print(f"  + {p.relative_to(src)} {p.stat().st_size}", flush=True)
                self.add_file(parent, p.name, p.read_bytes(), mode)

    def write(self, dest: Path) -> None:
        dest.write_bytes(self.img)


def make_ext2(src: Path, dest: Path, size_mb: int = 96) -> None:
    fs = Ext2(size_mb * 1024 * 1024)
    fs.add_tree(src)
    dest.parent.mkdir(parents=True, exist_ok=True)
    fs.write(dest)
    print(f"wrote {dest} {dest.stat().st_size}", flush=True)


if __name__ == "__main__":
    import sys

    make_ext2(Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 96)
