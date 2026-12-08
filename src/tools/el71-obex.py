#!/usr/bin/env python3
"""el71-obex.py — OBEX file transfer with EL71 over its data cable (USART0 of el71run as a TCP stream).

The runner serves the EL71 cable connector on tcp 127.0.0.1:2771 inside the phone (EL71_CABLE, runner/src/dev/cable.c);
tools/el71-obex.sh does `adb forward` and calls this script.  Protocol as Siemens data-cable tools: AT, AT^SQWE=3
(port -> OBEX), OBEX CONNECT with the Folder-Browsing target, then SETPATH/GET/PUT; at the end OBEX DISCONNECT and
"+++" (back to AT mode).

Usage: el71-obex.py [-a HOST:PORT] [-v] CMD ARGS...   (several commands: separate with ';' as its own argument)
  ls [PATH]                 list a folder (default 0:\\)
  get REMOTE [LOCAL]        copy a file from EL71
  put LOCAL [REMOTE]        copy a file to EL71 (REMOTE = folder ending in \\ or full name; default 0:\\)
  putdir LOCAL REMOTE       copy a directory tree (folders are created, files with the same size are skipped)
  mkdir PATH | rm PATH      create a folder / delete a file or an empty folder
  rmtree PATH               delete a folder with everything below it (not a drive root)
  verify LOCAL REMOTE       compare a local tree with EL71 (every file present with the same size); rc 1 if not
  df                        the drives as the OBEX root lists them (all attributes, e.g. free space if given)
  at CMD                    one AT command (e.g. at ATI)
  info                      ATI / AT+CGMI / AT+CGMM / AT+CGMR
  du [PATH]                 number of files and bytes below PATH (default 0:\\)
Paths: EL71 style 0:\\Folder\\file (also 0:/Folder/file).  The OBEX root ('ls /') lists the drives as folders:
Data = 0:, Cache = 1:, Config = 2:, MMCard = 4: (memory card); 'Data\\ZBin' works as well.
"""
import os
import socket
import struct
import sys
import time

FTP_UUID = bytes.fromhex("F9EC7BC4953C11D2984E525400DC9E09")
VERBOSE = False


def log(*a):
    if VERBOSE:
        print(*a, file=sys.stderr)


class Err(Exception):
    pass


class Link:
    def __init__(self, addr):
        host, port = addr.rsplit(":", 1)
        self.s = socket.create_connection((host, int(port)), timeout=10)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b""

    def send(self, b):
        self.s.sendall(b)

    def recv_some(self, timeout):
        self.s.settimeout(timeout)
        try:
            d = self.s.recv(65536)
        except socket.timeout:
            return b""
        if not d:
            raise Err("connection closed by the runner")
        return d

    def drain(self, t=0.3):
        end = time.time() + t
        out = self.buf
        self.buf = b""
        while time.time() < end:
            out += self.recv_some(max(0.01, end - time.time()))
        return out

    def at(self, cmd, timeout=5.0):
        time.sleep(0.15)         # the firmware re-arms its autobaud detector after each answer
        self.buf += self.drain(0.05)
        self.buf = b""
        self.send(cmd.encode() + b"\r")
        out = b""
        end = time.time() + timeout
        while time.time() < end:
            out += self.recv_some(0.2)
            if b"\r\nOK\r\n" in out or b"ERROR" in out:
                break
        log("AT", cmd, "->", out)
        return out.decode("latin-1")

    def read_exact(self, n, timeout):
        end = time.time() + timeout
        while len(self.buf) < n:
            left = end - time.time()
            if left <= 0:
                raise Err("timeout waiting for the phone")
            self.buf += self.recv_some(min(left, 1.0))
        d, self.buf = self.buf[:n], self.buf[n:]
        return d


# ---------------------------------------------------------------- OBEX
def h_unicode(hi, s):
    b = (s.encode("utf-16-be") + b"\0\0") if s is not None else b""
    return struct.pack(">BH", hi, 3 + len(b)) + b


def h_bytes(hi, b):
    return struct.pack(">BH", hi, 3 + len(b)) + b


def h_u32(hi, v):
    return struct.pack(">BI", hi, v)


def parse_headers(b):
    hs = []
    i = 0
    while i < len(b):
        hi = b[i]
        kind = hi & 0xC0
        if kind in (0x00, 0x40):
            ln = struct.unpack(">H", b[i + 1:i + 3])[0]
            hs.append((hi, b[i + 3:i + ln]))
            i += ln
        elif kind == 0x80:
            hs.append((hi, b[i + 1]))
            i += 2
        else:
            hs.append((hi, struct.unpack(">I", b[i + 1:i + 5])[0]))
            i += 5
    return hs


class Obex:
    def __init__(self, link):
        self.l = link
        self.cid = None
        self.mtu = 255

    def req(self, op, data=b"", timeout=60):
        pkt = struct.pack(">BH", op, 3 + len(data)) + data
        log("> %02x len %d" % (op, len(pkt)))
        self.l.send(pkt)
        hdr = self.l.read_exact(3, timeout)
        code, ln = hdr[0], struct.unpack(">H", hdr[1:3])[0]
        body = self.l.read_exact(ln - 3, timeout)
        log("< %02x len %d" % (code, ln))
        return code, body

    def connect(self):
        data = struct.pack(">BBH", 0x10, 0, 0x2000) + h_bytes(0x46, FTP_UUID)
        code, body = self.req(0x80, data, timeout=15)
        if code != 0xA0:
            raise Err("OBEX CONNECT refused: 0x%02x" % code)
        self.mtu = min(struct.unpack(">H", body[2:4])[0], 0x2000)
        for hi, v in parse_headers(body[4:]):
            if hi == 0xCB:
                self.cid = v
        log("connected, mtu", self.mtu, "cid", self.cid)

    def cidh(self):
        return h_u32(0xCB, self.cid) if self.cid is not None else b""

    def disconnect(self):
        try:
            self.req(0x81, self.cidh(), timeout=5)
        except Err:
            pass

    def setpath(self, name, up=False, create=False):
        flags = (1 if up else 0) | (0 if create else 2)
        data = struct.pack(">BB", flags, 0) + self.cidh()
        if not up:
            data += h_unicode(0x01, name) if name else struct.pack(">BH", 0x01, 3)
        code, _ = self.req(0x85, data)
        return code == 0xA0

    def root(self):
        if not self.setpath(None):
            raise Err("cannot go to the OBEX root")

    def cd(self, parts, create=False):
        self.root()
        for p in parts:
            if not self.setpath(p, create=create):
                raise Err("no folder %s" % p)

    def get(self, name=None, typ=None):
        data = self.cidh()
        if name is not None:
            data += h_unicode(0x01, name)
        if typ:
            data += h_bytes(0x42, typ.encode() + b"\0")
        out = b""
        while True:
            code, body = self.req(0x83, data)
            for hi, v in parse_headers(body):
                if hi in (0x48, 0x49):
                    out += v
            if code == 0x90:
                data = self.cidh()
                continue
            if code == 0xA0:
                return out
            raise Err("GET failed: 0x%02x" % code)

    def put(self, name, content, progress=None):
        first = self.cidh() + h_unicode(0x01, name) + h_u32(0xC3, len(content))
        room = self.mtu - 3 - 3 - len(first) - 16
        off = 0
        hdrs = first
        while True:
            chunk = content[off:off + max(64, room)]
            off += len(chunk)
            last = off >= len(content)
            if last:
                code, _ = self.req(0x82, hdrs + h_bytes(0x49, chunk))
                if code != 0xA0:
                    raise Err("PUT %s failed: 0x%02x" % (name, code))
                return
            code, _ = self.req(0x02, hdrs + h_bytes(0x48, chunk))
            if code != 0x90:
                raise Err("PUT %s failed: 0x%02x" % (name, code))
            if progress:
                progress(off)
            hdrs = self.cidh()
            room = self.mtu - 3 - 3 - len(hdrs) - 16

    def delete(self, name):
        code, _ = self.req(0x82, self.cidh() + h_unicode(0x01, name))
        if code != 0xA0:
            raise Err("delete %s failed: 0x%02x" % (name, code))


# ---------------------------------------------------------------- folder listing
def parse_listing(xml):
    """x-obex/folder-listing -> [(kind, name, size)].  Regex, not an XML parser: EL71 does not always escape names
    (seen: a listing that ElementTree rejects), so attributes are taken literally up to the closing quote."""
    import html
    import re
    txt = xml.decode("utf-8", "replace")
    out = []
    for m in re.finditer(r'<(file|folder)\s((?:[^>"]|"[^"]*")*)>', txt):
        attrs = dict((k, html.unescape(v)) for k, v in re.findall(r'([\w-]+)\s*=\s*"([^"]*)"', m.group(2)))
        if "name" in attrs:
            out.append((m.group(1), attrs["name"], int(attrs.get("size") or 0)))
    log("listing:", txt[:2000])
    return out


# OBEX root folders of EL71 = its drives (seen: Data, Cache, Config; the memory card appears as another folder)
DRIVES = {"0": "Data", "1": "Cache", "2": "Config", "4": "MMCard"}


def split_path(p):
    """'0:\\ZBin\\a.elf' -> ['Data', 'ZBin', 'a.elf']; '' or '\\' -> [] (the OBEX root with the drives)"""
    p = p.replace("/", "\\").strip()
    parts = [x for x in p.split("\\") if x]
    if parts and len(parts[0]) == 2 and parts[0][1] == ":" and parts[0][0].isdigit():
        d = parts[0][0]
        parts[0] = DRIVES.get(d)
        if parts[0] is None:
            raise Err("unknown drive %s:" % d)
    return parts


# ---------------------------------------------------------------- session
class Session:
    def __init__(self, addr):
        self.l = Link(addr)
        self.o = None
        self.listing_cache = {}

    def at_mode(self):
        pending = self.l.drain(0.2)
        if pending:
            log("pending:", pending)
        for i in range(3):
            r = self.l.at("AT", 2)
            if "OK" in r:
                return True
            if i == 0:
                # still in OBEX mode from an interrupted session: OBEX DISCONNECT, then the escape sequence
                self.l.send(bytes([0x81, 0x00, 0x03]))
                self.l.drain(0.5)
                time.sleep(1.1)
                self.l.send(b"+++")
                time.sleep(1.1)
                self.l.drain(0.5)
        raise Err("EL71 does not answer AT (is EL71 running with the cable enabled?)")

    def obex(self):
        if self.o:
            return self.o
        self.at_mode()
        r = self.l.at("AT^SQWE?", 5)
        if "^SQWE: 0" not in r:
            self.l.at("AT^SQWE=0", 5)          # as obexftp: 3 (OBEX) is entered from 0
        r = self.l.at("AT^SQWE=3", 5)
        if "OK" not in r:
            raise Err("AT^SQWE=3 refused: %r" % r)
        time.sleep(1.0)
        self.o = Obex(self.l)
        self.o.connect()
        return self.o

    def close(self):
        if self.o:
            self.o.disconnect()
            time.sleep(1.1)
            self.l.send(b"+++")
            time.sleep(1.1)
            self.l.drain(0.3)
            self.o = None
        self.l.s.close()

    # helpers
    def listdir(self, parts):
        key = tuple(x.lower() for x in parts)
        if key in self.listing_cache:
            return self.listing_cache[key]
        o = self.obex()
        o.cd(parts)
        ents = parse_listing(o.get(None, "x-obex/folder-listing"))
        self.listing_cache[key] = ents
        return ents

    def ls(self, path):
        parts = split_path(path)
        for kind, name, size in self.listdir(parts):
            print("%s %10s  %s" % ("d" if kind == "folder" else "-", "" if kind == "folder" else size, name))

    def get(self, remote, local):
        parts = split_path(remote)
        o = self.obex()
        o.cd(parts[:-1])
        t = time.time()
        data = o.get(parts[-1])
        dt = time.time() - t
        if not local or os.path.isdir(local):
            local = os.path.join(local or ".", parts[-1])
        with open(local, "wb") as f:
            f.write(data)
        print("got %s -> %s (%d bytes, %.1f KB/s)" % (remote, local, len(data), len(data) / 1024 / max(dt, 0.001)))

    def ensure_dir(self, parts):
        o = self.obex()
        o.root()
        for i, p in enumerate(parts):
            if not o.setpath(p):
                if not o.setpath(p, create=True):
                    raise Err("cannot create folder %s" % "\\".join(parts[:i + 1]))
                self.listing_cache.pop(tuple(x.lower() for x in parts[:i]), None)

    def put(self, local, remote):
        parts = split_path(remote or "0:\\")
        if remote.endswith(("\\", "/")) or len(parts) == 1:
            parts.append(os.path.basename(local))
        data = open(local, "rb").read()
        o = self.obex()
        o.cd(parts[:-1])
        t = time.time()
        o.put(parts[-1], data)
        dt = time.time() - t
        print("put %s -> %s (%d bytes, %.1f KB/s)" % (local, "\\".join(parts), len(data),
                                                     len(data) / 1024 / max(dt, 0.001)))

    def putdir(self, local, remote):
        base = split_path(remote)
        t0 = time.time()
        nfile = nskip = nbytes = 0
        for dirpath, dirnames, filenames in os.walk(local):
            dirnames.sort()
            rel = os.path.relpath(dirpath, local)
            parts = base + ([] if rel == "." else rel.split(os.sep))
            self.ensure_dir(parts)
            have = {}
            try:
                for kind, name, size in self.listdir(parts):
                    if kind == "file":
                        have[name.lower()] = size
            except Err:
                pass
            o = self.obex()
            o.cd(parts)
            for fn in sorted(filenames):
                p = os.path.join(dirpath, fn)
                data = open(p, "rb").read()
                if have.get(fn.lower()) == len(data):
                    nskip += 1
                    continue
                o.put(fn, data)
                nfile += 1
                nbytes += len(data)
                if not VERBOSE:
                    line = "%d files, %d KB, %.1f KB/s  %s" % (nfile, nbytes // 1024,
                           nbytes / 1024 / max(time.time() - t0, 0.001), "\\".join(parts + [fn]))
                    print("\r" + line[:110].ljust(110), end="", flush=True)
            self.listing_cache.pop(tuple(x.lower() for x in parts), None)
        print("\nputdir %s -> %s: %d files copied (%d KB), %d unchanged skipped, %.0f s" %
              (local, remote, nfile, nbytes // 1024, nskip, time.time() - t0))

    def mkdir(self, path):
        self.ensure_dir(split_path(path))

    def rm(self, path):
        parts = split_path(path)
        o = self.obex()
        o.cd(parts[:-1])
        o.delete(parts[-1])

    def rmtree(self, path):
        parts = split_path(path)
        if len(parts) < 2:
            raise Err("rmtree: refusing a drive root (%s)" % path)
        n = [0, 0]

        def walk(pp):
            for kind, name, size in self.listdir(pp):
                if kind == "folder":
                    walk(pp + [name])
            o = self.obex()
            o.cd(pp)
            for kind, name, size in self.listdir(pp):
                if kind == "file":
                    o.delete(name)
                    n[0] += 1
            self.listing_cache.pop(tuple(x.lower() for x in pp), None)
            o.cd(pp[:-1])
            o.delete(pp[-1])
            n[1] += 1
            self.listing_cache.pop(tuple(x.lower() for x in pp[:-1]), None)
            if not VERBOSE:
                line = "%d files, %d folders deleted  %s" % (n[0], n[1], "\\".join(pp))
                print("\r" + line[:110].ljust(110), end="", flush=True)
        walk(parts)
        print("\nrmtree %s: %d files, %d folders deleted" % (path, n[0], n[1]))

    def verify(self, local, remote):
        base = split_path(remote)
        nok = bad = 0
        for dirpath, dirnames, filenames in os.walk(local):
            rel = os.path.relpath(dirpath, local)
            parts = base + ([] if rel == "." else rel.split(os.sep))
            try:
                have = dict((name.lower(), size) for kind, name, size in self.listdir(parts) if kind == "file")
            except Err:
                have = {}
            for fn in filenames:
                sz = os.path.getsize(os.path.join(dirpath, fn))
                if have.get(fn.lower()) == sz:
                    nok += 1
                else:
                    bad += 1
                    print("MISMATCH %s: local %d, EL71 %s" % ("\\".join(parts + [fn]), sz, have.get(fn.lower())))
        print("verify %s -> %s: %d files ok, %d missing or different" % (local, remote, nok, bad))
        return bad == 0


def main():
    global VERBOSE
    args = sys.argv[1:]
    addr = os.environ.get("EL71_OBEX_ADDR", "127.0.0.1:2771")
    while args and args[0].startswith("-") and len(args[0]) > 1:
        a = args.pop(0)
        if a == "-v":
            VERBOSE = True
        elif a == "-a":
            addr = args.pop(0)
        else:
            print(__doc__)
            return 2
    if not args:
        print(__doc__)
        return 2
    cmds, cur = [], []
    for a in args:
        if a == ";":
            cmds.append(cur)
            cur = []
        else:
            cur.append(a)
    cmds.append(cur)
    try:
        s = Session(addr)
    except OSError as e:
        print("error: cannot connect to %s (%s): is EL71 running with the cable enabled?" % (addr, e), file=sys.stderr)
        return 1
    rc = 0
    try:
        for c in cmds:
            if not c:
                continue
            op, rest = c[0], c[1:]
            if op == "ls":
                s.ls(rest[0] if rest else "0:\\")
            elif op == "get":
                s.get(rest[0], rest[1] if len(rest) > 1 else None)
            elif op == "put":
                s.put(rest[0], rest[1] if len(rest) > 1 else "0:\\")
            elif op == "putdir":
                s.putdir(rest[0], rest[1])
            elif op == "mkdir":
                s.mkdir(rest[0])
            elif op == "rm":
                s.rm(rest[0])
            elif op == "rmtree":
                s.rmtree(rest[0])
            elif op == "verify":
                if not s.verify(rest[0], rest[1]):
                    rc = 1
            elif op == "df":
                o = s.obex()
                o.root()
                print(o.get(None, "x-obex/folder-listing").decode("utf-8", "replace"))
            elif op == "at":
                if s.o:
                    raise Err("AT is only possible before OBEX commands")
                s.at_mode()
                print(s.l.at(" ".join(rest), 10).strip())
            elif op == "du":                       # recursive listing with totals: du [PATH]
                tot = [0, 0]

                def walk(parts, depth):
                    for kind, name, size in s.listdir(parts):
                        if kind == "folder":
                            walk(parts + [name], depth + 1)
                        else:
                            tot[0] += size
                            tot[1] += 1
                walk(split_path(rest[0] if rest else "0:\\"), 0)
                print("%d files, %d bytes" % (tot[1], tot[0]))
            elif op == "info":
                s.at_mode()
                for q in ("ATI", "AT+CGMI", "AT+CGMM", "AT+CGMR", "AT^SQWE?"):
                    print(s.l.at(q, 5).strip().replace("\r\n", " | ").replace("\r", ""))
            else:
                raise Err("unknown command %s" % op)
    except Err as e:
        print("error:", e, file=sys.stderr)
        rc = 1
    finally:
        try:
            s.close()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
