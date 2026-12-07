#!/usr/bin/env python3
"""el71-com-relay.py [LISTEN_PORT [TARGET_PORT]] — keeps a VirtualBox COM port (tcpclient 127.0.0.1:LISTEN_PORT,
default 2772) connected while the EL71 flash mode behind it (adb forward 127.0.0.1:TARGET_PORT, default 2771) comes and
goes: the VM side stays open, the phone side is (re)connected on demand when the VM sends something; bytes sent
while the phone side is down are dropped, like a cable with the phone switched off.  VirtualBox connects its
tcpclient COM port only once, when the VM starts — without the relay a restarted flash mode (or a replugged USB
cable / adb) needs a VM restart (or `tools/el71-flash.sh vbox reconnect VM`).  Used by `tools/el71-flash.sh vbox relay`."""
import selectors, socket, sys, time

LP = int(sys.argv[1]) if len(sys.argv) > 1 else 2772
TP = int(sys.argv[2]) if len(sys.argv) > 2 else 2771


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def main():
    ls = socket.socket()
    ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ls.bind(('127.0.0.1', LP))
    ls.listen(1)
    sel = selectors.DefaultSelector()
    sel.register(ls, selectors.EVENT_READ, 'listen')
    vm = ph = None
    last_try = 0.0
    dropped = 0
    log('el71-com-relay: VM COM port -> tcpclient 127.0.0.1:%d; phone flash mode at 127.0.0.1:%d' % (LP, TP))

    def close_ph():
        nonlocal ph
        if ph:
            sel.unregister(ph)
            ph.close()
            ph = None
            log('phone side closed (flash mode left / adb forward gone): VM side stays connected')

    def connect_ph():
        nonlocal ph, last_try
        if ph or time.time() - last_try < 1.0:
            return
        last_try = time.time()
        try:
            s = socket.create_connection(('127.0.0.1', TP), timeout=2)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setblocking(False)
            ph = s
            sel.register(ph, selectors.EVENT_READ, 'phone')
            log('phone side connected (EL71 flash mode: press the power key on the Nokia when V_Klay asks)')
        except OSError as e:
            log('phone side: %s (flash mode not running? tools/el71-flash.sh connect)' % e)

    while True:
        for key, _ in sel.select(1.0):
            if key.data == 'listen':
                s, _ = ls.accept()
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.setblocking(False)
                if vm:
                    sel.unregister(vm)
                    vm.close()
                vm = s
                sel.register(vm, selectors.EVENT_READ, 'vm')
                log('VM connected')
                connect_ph()
            elif key.data == 'vm':
                try:
                    d = vm.recv(65536)
                except OSError:
                    d = b''
                if not d:
                    sel.unregister(vm)
                    vm.close()
                    vm = None
                    log('VM disconnected')
                    continue
                connect_ph()
                if ph:
                    try:
                        ph.sendall(d)
                    except OSError:
                        close_ph()
                else:
                    dropped += len(d)
                    if dropped < 64 or dropped % 4096 < len(d):
                        log('phone side down: %d bytes from the VM dropped so far' % dropped)
            elif key.data == 'phone':
                try:
                    d = ph.recv(65536)
                except OSError:
                    d = b''
                if not d:
                    close_ph()
                    continue
                if vm:
                    try:
                        vm.setblocking(True)
                        vm.sendall(d)
                        vm.setblocking(False)
                    except OSError:
                        pass


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
