import errno, fcntl, os, pty, struct, sys, termios
from pathlib import Path
from tempfile import TemporaryDirectory

with TemporaryDirectory() as name:
    root = Path(name)
    config = root / "tmux.conf"
    config.write_text("set -g allow-passthrough on\nset -g status off\n")
    pid, master = pty.fork()
    if pid == 0:
        fcntl.ioctl(0, termios.TIOCSWINSZ, struct.pack("HHHH", 40, 100, 900, 720))
        env = dict(os.environ, TERM="xterm-256color")
        env.pop("TMUX", None)
        env.pop("TMUX_PANE", None)
        env.pop("KITTYFB_TRANSPORT", None)
        os.execvpe("tmux", ["tmux", "-S", str(root / "socket"), "-f", str(config),
                              "new-session", str(Path(sys.argv[1]).resolve())], env)
    wire = bytearray()
    import signal
    signal.alarm(20)
    ready = finished = False
    while True:
        try:
            data = os.read(master, 16384)
        except OSError as e:
            if e.errno == errno.EIO:
                break
            raise
        if not data:
            break
        wire += data
        if not ready and b"L6-READY" in wire:
            os.write(master, b"\r")
            ready = True
        if not finished and b"L6-PANE-SENT" in wire:
            os.write(master, b"\r")
            finished = True
    _, code = os.waitpid(pid, 0)
    assert code == 0, code
    print("pane wrote inline frame:", b"L6-PANE-SENT" in wire,
          "outer saw frame:", b"i=31001" in wire, "outer saw wrapped control:", b"i=31003" in wire)

    assert ready and finished and b"i=31003" in wire and b"i=31004" in wire, "missing pane output or passthrough control"
    assert b"i=31001" in wire, "inline frame missing from outer terminal"
