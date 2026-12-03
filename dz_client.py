"""DreamZero WebSocket client, no openpi/GR00T dependency.

Wire format copied from upstream (dreamzero0/dreamzero eval_utils/policy_client.py, which uses openpi_client.msgpack_numpy):
- on connect the server sends msgpack(metadata dict) -> PolicyServerConfig fields
  (image_resolution, n_external_cameras, needs_wrist_camera, needs_stereo_camera, needs_session_id, action_space)
- client sends msgpack(obs dict) with obs["endpoint"] = "infer" | "reset"
- infer reply: msgpack(np.ndarray (N, 8)) = 7 Franka joint positions [rad] + 1 gripper; a str reply is a server error
- numpy arrays travel as {b"__ndarray__": True, b"data": bytes, b"dtype": str, b"shape": tuple}
"""
import functools
import logging
import time

import msgpack
import numpy as np
import websockets.sync.client

PING_INTERVAL_SECS = 60   # upstream values: server may be busy for minutes during warm-up
PING_TIMEOUT_SECS = 600


def _pack(obj):
    if isinstance(obj, (np.ndarray, np.generic)) and obj.dtype.kind in ("V", "O", "c"):
        raise ValueError(f"unsupported dtype {obj.dtype}")
    if isinstance(obj, np.ndarray):
        return {b"__ndarray__": True, b"data": obj.tobytes(), b"dtype": obj.dtype.str, b"shape": obj.shape}
    if isinstance(obj, np.generic):
        return {b"__npgeneric__": True, b"data": obj.item(), b"dtype": obj.dtype.str}
    return obj


def _unpack(obj):
    if b"__ndarray__" in obj:
        return np.ndarray(buffer=obj[b"data"], dtype=np.dtype(obj[b"dtype"]), shape=obj[b"shape"])
    if b"__npgeneric__" in obj:
        return np.dtype(obj[b"dtype"]).type(obj[b"data"])
    return obj


Packer = functools.partial(msgpack.Packer, default=_pack)
packb = functools.partial(msgpack.packb, default=_pack)
unpackb = functools.partial(msgpack.unpackb, object_hook=_unpack)


class DreamZeroClient:
    """Same behaviour as upstream WebsocketClientPolicy: try ws://, then wss://; retry until connect_timeout_s."""

    def __init__(self, host="localhost", port=8000, uri=None, connect_timeout_s=60.0, retry_s=3.0):
        self._uris = [uri] if uri else [f"ws://{host}:{port}", f"wss://{host}:{port}"]
        self._packer = Packer()
        self._connect_timeout_s, self._retry_s = connect_timeout_s, retry_s
        self.ws, self.metadata, self.uri = None, None, None
        self.connect()

    def connect(self):
        t0, last = time.time(), None
        while True:
            for u in self._uris:
                try:
                    kw = dict(compression=None, max_size=None, open_timeout=15)
                    try:
                        ws = websockets.sync.client.connect(u, ping_interval=PING_INTERVAL_SECS,
                                                            ping_timeout=PING_TIMEOUT_SECS, **kw)
                    except TypeError:  # websockets < 14 (the newest for Python 3.8 / JetPack 5): no keepalive pings at all
                        ws = websockets.sync.client.connect(u, **kw)
                    self.metadata = unpackb(ws.recv())
                    self.ws, self.uri = ws, u
                    logging.info("connected %s metadata=%s", u, self.metadata)
                    return
                except Exception as e:  # noqa: BLE001 - report and retry
                    last = e
            if time.time() - t0 > self._connect_timeout_s:
                raise ConnectionError(f"no DreamZero server at {self._uris} after {self._connect_timeout_s:.0f}s: {last!r}")
            time.sleep(self._retry_s)

    def _call(self, obs):
        self.ws.send(self._packer.pack(obs))
        return self.ws.recv()

    def infer(self, obs):
        resp = self._call(dict(obs, endpoint="infer"))
        if isinstance(resp, str):   # upstream server sends errors (tracebacks) as text frames
            raise RuntimeError(f"DreamZero server error:\n{resp}")
        out = unpackb(resp)
        if not (isinstance(out, np.ndarray) and out.ndim == 2 and out.shape[1] == 8):
            raise RuntimeError(f"unexpected action reply: {type(out)} {getattr(out, 'shape', None)}")
        return np.array(out, dtype=np.float64)  # copy: buffer from msgpack is read-only

    def reset(self, info=None):
        """Upstream server saves its dreamed video (MP4) on reset, on the server's disk; replies "reset successful"."""
        return self._call(dict(info or {}, endpoint="reset"))

    def close(self):
        if self.ws is not None:
            try:
                self.ws.close()
            except Exception:  # noqa: BLE001
                pass
