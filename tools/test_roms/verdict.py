#!/usr/bin/env python3
"""Verdict readers of the test-ROM suite (standard library only).

  verdict.py check ENTRY.json OUTDIR [--cache DIR] [--refs DIR]   one run's verdict as a JSON line on stdout
  verdict.py selftest-png FILE.png                                 print the size of a PNG (decoder check)

An entry is one manifest record. OUTDIR holds the runner's dump set: wram_N.bin, sram_N.bin, vram_N.bin, cgram_N.bin,
oam_N.bin, aram_N.bin, frame_N.png (N = host frame, six digits). The result is {"status": "pass"|"fail"|"error",
"detail": "...", "ref": "match"|"differ"|"none", "refdetail": "..."}.

Verdict kinds (entry["verdict"]["kind"]):
  text       tile-map text in VRAM (one character per tile-map word, low byte): "pass" and "fail" are lists of strings,
             matched without regard to case; any "fail" string fails, else a "pass" string passes, else fail.
  cgram      CGRAM colour 0 as a 15-bit word: "pass" and "fail" values ("0x7C00"); anything else fails.
  bytes      "checks": [{"mem": "wram"|"sram", "addr": "0x62", "len": 18, "equals": "0xFF"} | {"mem", "addr", "len",
             "equal_to": {"addr": "0x03", "len": 2}} | {"mem", "addr", "len", "in": ["0x01"]}]; all must hold.
  sram_ref   the first "len" bytes of SRAM equal the BizHawk dump's (--refs, needs sram_N.bin there) at every listed frame
             (ROMs that store their results in cartridge RAM; the rest of the RAM is power-on fill, which differs).
  picture    the frame against the expected PNG at "expected" (relative to the ROM's source tree) at 5 bits per channel;
             "max_px" (default 0) differing pixels allowed.
  reference  against the locally generated BizHawk dumps (--refs): WRAM except $0000-$000F and the stack page, and the
             picture at 5 bits per channel (a 512x448 reference sampled to 256x224), at every listed frame. No reference
             -> status "error" ("no reference").
Every entry with a reference also reports "ref" (reference result) informationally.
"""
import json
import os
import re
import struct
import sys
import zlib

Q5 = bytes((v * 31 + 127) // 255 for v in range(256))   # 8 -> 5 bits per channel, rounded


def read_png(path):
    """(width, height, rows) with rows as bytes of RGB triples. 8-bit gray/RGB/RGBA/indexed and 1/2/4-bit indexed."""
    data = open(path, "rb").read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG: " + path)
    pos, idat, plte, trns = 8, [], None, None
    while pos < len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        pos += 12 + n
        if typ == b"IHDR":
            w, h, depth, ctype, _, _, interlace = struct.unpack(">IIBBBBB", body)
        elif typ == b"PLTE":
            plte = body
        elif typ == b"IDAT":
            idat.append(body)
        elif typ == b"IEND":
            break
    if interlace:
        raise ValueError("interlaced PNG")
    chans = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ctype]
    bpp = max(1, chans * depth // 8)
    stride = (w * chans * depth + 7) // 8
    raw = zlib.decompress(b"".join(idat))
    rows, prev = [], bytearray(stride)
    p = 0
    for _ in range(h):
        f = raw[p]
        cur = bytearray(raw[p + 1:p + 1 + stride])
        p += 1 + stride
        if f == 1:
            for i in range(bpp, stride):
                cur[i] = (cur[i] + cur[i - bpp]) & 255
        elif f == 2:
            for i in range(stride):
                cur[i] = (cur[i] + prev[i]) & 255
        elif f == 3:
            for i in range(stride):
                cur[i] = (cur[i] + ((cur[i - bpp] if i >= bpp else 0) + prev[i]) // 2) & 255
        elif f == 4:
            for i in range(stride):
                a = cur[i - bpp] if i >= bpp else 0
                b = prev[i]
                c = prev[i - bpp] if i >= bpp else 0
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                pr = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
                cur[i] = (cur[i] + pr) & 255
        prev = cur
        rows.append(bytes(cur))
    out = []
    for r in rows:
        if ctype == 2 and depth == 8:
            out.append(r)
        elif ctype == 6 and depth == 8:
            o = bytearray(w * 3)
            o[0::3], o[1::3], o[2::3] = r[0::4], r[1::4], r[2::4]
            out.append(bytes(o))
        elif ctype == 0 and depth == 8:
            o = bytearray(w * 3)
            o[0::3] = o[1::3] = o[2::3] = r
            out.append(bytes(o))
        elif ctype == 4 and depth == 8:
            o = bytearray(w * 3)
            o[0::3] = o[1::3] = o[2::3] = r[0::2]
            out.append(bytes(o))
        elif ctype == 3 and plte:
            if depth == 8:
                idx = r
            else:
                per = 8 // depth
                mask = (1 << depth) - 1
                idx = bytes((r[i // per] >> (8 - depth * (i % per + 1))) & mask for i in range(w))
            o = bytearray(w * 3)
            for i in range(w):
                o[3 * i:3 * i + 3] = plte[3 * idx[i]:3 * idx[i] + 3]
            out.append(bytes(o))
        else:
            raise ValueError("unsupported PNG type %d depth %d" % (ctype, depth))
    return w, h, out


def q5(row):
    return row.translate(Q5)


def picture_diff(a, b):
    """Differing pixels between two (w, h, rows) pictures at 5 bits/channel. A 2x-size `a` is sampled down (best of the
    four phases). Different sizes otherwise: -1."""
    aw, ah, ar = a
    bw, bh, br = b
    if (aw, ah) == (2 * bw, 2 * bh):
        best = None
        qb = [q5(r) for r in br]
        for oy in (0, 1):
            for ox in (0, 1):
                d = 0
                for y in range(bh):
                    src = ar[2 * y + oy]
                    row = bytearray(bw * 3)
                    for c in range(3):
                        row[c::3] = src[3 * ox + c::6][:bw]
                    qa = q5(bytes(row))
                    if qa != qb[y]:
                        d += sum(1 for x in range(bw) if qa[3 * x:3 * x + 3] != qb[y][3 * x:3 * x + 3])
                if best is None or d < best:
                    best = d
        return best
    if (aw, ah) != (bw, bh):
        return -1
    d = 0
    for ra, rb in zip(ar, br):
        qa, qb = q5(ra), q5(rb)
        if qa != qb:
            d += sum(1 for x in range(aw) if qa[3 * x:3 * x + 3] != qb[3 * x:3 * x + 3])
    return d


def rd(path):
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError:
        return None


def num(v):
    return int(v, 0) if isinstance(v, str) else int(v)


def vram_text(vram):
    """The low bytes of the VRAM words (the tile-map characters of the text ROMs), as one string."""
    return vram[0::2].decode("latin-1")


def check_text(v, out, n):
    vram = rd("%s/vram_%06d.bin" % (out, n))
    if vram is None:
        return "error", "no VRAM dump"
    text = vram_text(vram).lower()
    for s in v.get("fail", []):
        if s.lower() in text:
            return "fail", "text '%s'" % s
    for s in v.get("pass", []):
        if s.lower() in text:
            return "pass", "text '%s'" % s
    return "fail", "no pass text"


def check_cgram(v, out, n):
    cg = rd("%s/cgram_%06d.bin" % (out, n))
    if cg is None:
        return "error", "no CGRAM dump"
    w = cg[0] | cg[1] << 8
    return ("pass" if w == num(v["pass"]) else "fail"), "CGRAM[0]=$%04X" % w


def check_bytes(v, out, n):
    for c in v["checks"]:
        mem = rd("%s/%s_%06d.bin" % (out, c["mem"], n))
        if mem is None:
            return "error", "no %s dump" % c["mem"]
        a, ln = num(c["addr"]), c.get("len", 1)
        got = mem[a:a + ln]
        if "equals" in c:
            ok = got == bytes([num(c["equals"])]) * ln
        elif "equal_to" in c:
            b = num(c["equal_to"]["addr"])
            ok = got == mem[b:b + ln]
        elif "in" in c:
            ok = got[0] in [num(x) for x in c["in"]]
        else:
            return "error", "bad check"
        if not ok:
            return "fail", "%s[$%X..+%d]=%s" % (c["mem"], a, ln, got.hex())
    return "pass", "%d byte rule(s) hold" % len(v["checks"])


def check_picture(v, out, n, tree):
    exp = os.path.join(tree, v["expected"])
    if not os.path.exists(exp):
        return "error", "expected picture missing: " + v["expected"]
    f = "%s/frame_%06d.png" % (out, n)
    if not os.path.exists(f):
        return "error", "no frame dump"
    d = picture_diff(read_png(f), read_png(exp))
    return ("pass" if 0 <= d <= v.get("max_px", 0) else "fail"), "%d px differ from the expected picture" % d


def check_sram_ref(entry, v, out, refs):
    n = entry["frames"][-1]
    rdir = os.path.join(refs or "", entry["id"])
    r, o = rd("%s/sram_%06d.bin" % (rdir, n)), rd("%s/sram_%06d.bin" % (out, n))
    if r is None:
        return "error", "no SRAM reference"
    if o is None:
        return "error", "no SRAM dump"
    ln = num(v["len"])
    if o[:ln] == r[:ln]:
        return "pass", "SRAM[0..%d) equals the reference" % ln
    first = next(i for i in range(ln) if o[i] != r[i])
    return "fail", "SRAM differs from the reference at $%X" % first


def wram_sig(a, b):
    n = 0
    first = None
    for i in range(len(a)):
        if a[i] != b[i] and not (i < 0x10 or 0x100 <= i < 0x200):
            n += 1
            if first is None:
                first = i
    return n, first


def check_reference(entry, out, refs, frames):
    if not refs or not os.path.isdir(os.path.join(refs, entry["id"])):
        return "none", "no reference"
    rd_ = os.path.join(refs, entry["id"])
    bad = []
    for n in frames:
        rw, ow = rd("%s/wram_%06d.bin" % (rd_, n)), rd("%s/wram_%06d.bin" % (out, n))
        if rw is None:
            return "none", "no reference for frame %d" % n
        if ow is None:
            return "error", "no dump for frame %d" % n
        cnt, first = wram_sig(rw, ow) if len(rw) == len(ow) else (-1, None)
        if cnt:
            bad.append("f%d WRAM %d byte(s) from $%04X" % (n, cnt, first or 0))
        rf, of = "%s/frame_%06d.png" % (rd_, n), "%s/frame_%06d.png" % (out, n)
        if os.path.exists(rf) and os.path.exists(of):
            px = picture_diff(read_png(rf), read_png(of))
            if px:
                bad.append("f%d picture %d px" % (n, px))
    return ("differ" if bad else "match"), "; ".join(bad) or "identical"


def check(entry, out, cache=None, refs=None, tree=None):
    v = entry["verdict"]
    frames = entry["frames"]
    last = frames[-1]
    kind = v["kind"]
    ref, refdetail = check_reference(entry, out, refs, frames)
    if kind == "text":
        status, detail = check_text(v, out, last)
    elif kind == "cgram":
        status, detail = check_cgram(v, out, last)
    elif kind == "bytes":
        status, detail = check_bytes(v, out, last)
    elif kind == "sram_ref":
        status, detail = check_sram_ref(entry, v, out, refs)
    elif kind == "picture":
        status, detail = check_picture(v, out, last, tree or "")
    elif kind == "reference":
        if ref == "none":
            status, detail = "error", refdetail
        elif ref == "error":
            status, detail = "error", refdetail
        else:
            status, detail = ("pass" if ref == "match" else "fail"), refdetail
    else:
        status, detail = "error", "unknown verdict kind " + kind
    return {"status": status, "detail": detail, "ref": ref, "refdetail": refdetail}


def main(argv):
    if len(argv) >= 2 and argv[0] == "selftest-png":
        w, h, rows = read_png(argv[1])
        print(w, h)
        return 0
    if len(argv) >= 3 and argv[0] == "check":
        entry = json.load(open(argv[1]))
        opts = dict(zip(argv[3::2], argv[4::2]))
        print(json.dumps(check(entry, argv[2], opts.get("--cache"), opts.get("--refs"), opts.get("--tree"))))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
