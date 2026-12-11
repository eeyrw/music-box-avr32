"""USB speaker test for the Music Box (Windows hardware volume + cross-platform).

On Windows this drives the Core Audio IAudioEndpointVolume path through plain
ctypes -- the same native calls the old PowerShell test (since removed) made
via C# COM interop, but with no extra packages beyond the project venv.

On Linux/macOS a per-endpoint hardware volume control is not exposed
portably, so the script lists the output devices (marking matches) and prints
the platform mixer command instead.  `--play` sends a short 440 Hz tone
through the matched device on any OS, which is the portable way to verify
audio.

Examples (run with the project venv):

    .venv\\Scripts\\python.exe tools\\usb_audio_test.py --volume 0.5
    python tools/usb_audio_test.py --list
    python tools/usb_audio_test.py --play --seconds 2
"""
from __future__ import annotations

import argparse
import ctypes
import math
import sys

MATCH = "Music Box"
TONE_HZ = 440.0

HRESULT = ctypes.c_long

CLSID_MMDEVICE_ENUMERATOR = "BCDE0395-E52F-467C-8E3D-C4579291692E"
IID_IMMDEVICE_ENUMERATOR = "A95664D2-9614-4F35-A746-DE8DB63617E6"
IID_IAUDIOENDPOINTVOLUME = "5CDF2C82-841E-4546-9722-0CF74078229A"
PKEY_FRIENDLYNAME_FMTID = "A45C254E-DF1C-4EFD-8020-67D146A850E0"
PKEY_FRIENDLYNAME_PID = 14  # PKEY_Device_FriendlyName

CLSCTX_ALL = 23
EDATAFLOW_RENDER = 0
DEVICE_STATE_ACTIVE = 1
VT_LPWSTR = 31


class GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", ctypes.c_uint32),
        ("Data2", ctypes.c_uint16),
        ("Data3", ctypes.c_uint16),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class PROPERTYKEY(ctypes.Structure):
    _fields_ = [("fmtid", GUID), ("pid", ctypes.c_uint32)]


class PROPVARIANT(ctypes.Structure):
    # Larger than the real 16/24-byte union, which is safe to over-allocate;
    # `pwsz` must sit at offset 8 (after vt + 3 reserved words).
    _fields_ = [
        ("vt", ctypes.c_uint16),
        ("reserved", ctypes.c_uint16 * 3),
        ("pwsz", ctypes.c_wchar_p),
        ("_rest", ctypes.c_byte * 16),
    ]


def _guid(text: str) -> GUID:
    import uuid

    u = uuid.UUID(text)
    g = GUID()
    g.Data1 = u.time_low
    g.Data2 = u.time_mid
    g.Data3 = u.time_hi_version
    g.Data4 = (ctypes.c_ubyte * 8)(*u.bytes[8:])
    return g


class _Com:
    """Minimal vtable wrapper for a raw COM interface pointer."""

    def __init__(self, ptr):
        self.ptr = ptr

    def method(self, index, *argtypes):
        vtbl = ctypes.cast(
            self.ptr, ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p))
        )[0]
        proto = ctypes.WINFUNCTYPE(HRESULT, ctypes.c_void_p, *argtypes)
        fn = proto(vtbl[index])

        def call(*args):
            return fn(self.ptr, *args)

        return call


_OLE32 = None


def _ole32():
    global _OLE32
    if _OLE32 is None:
        _OLE32 = ctypes.OleDLL("ole32")
        _OLE32.PropVariantClear.argtypes = [ctypes.POINTER(PROPVARIANT)]
        _OLE32.PropVariantClear.restype = HRESULT
    return _OLE32


def _clear_propvariant(prop: PROPVARIANT) -> None:
    try:
        _ole32().PropVariantClear(ctypes.byref(prop))
    except OSError:
        pass


def _friendly_name(device) -> str:
    store = ctypes.c_void_p()
    hr = _Com(device).method(
        4, ctypes.c_uint32, ctypes.POINTER(ctypes.c_void_p)
    )(0, ctypes.byref(store))
    if hr != 0 or not store.value:
        return "(unnamed)"

    key = PROPERTYKEY(_guid(PKEY_FRIENDLYNAME_FMTID), PKEY_FRIENDLYNAME_PID)
    prop = PROPVARIANT()
    hr = _Com(store).method(5, ctypes.POINTER(PROPERTYKEY),
                            ctypes.POINTER(PROPVARIANT))(
        ctypes.byref(key), ctypes.byref(prop)
    )
    name = "(unnamed)"
    if hr == 0:
        if prop.vt == VT_LPWSTR and prop.pwsz:
            name = prop.pwsz
        _clear_propvariant(prop)
    return name


def _active_volume(device):
    iid = _guid(IID_IAUDIOENDPOINTVOLUME)
    out = ctypes.c_void_p()
    hr = _Com(device).method(
        3,
        ctypes.POINTER(GUID),
        ctypes.c_int,
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_void_p),
    )(ctypes.byref(iid), CLSCTX_ALL, None, ctypes.byref(out))
    if hr != 0 or not out.value:
        return None
    return _Com(out)


def _windows_endpoints(match: str):
    """Return [(name, volume_com_or_None)] for active render endpoints."""
    ole32 = _ole32()
    ole32.CoInitialize(None)

    clsid = _guid(CLSID_MMDEVICE_ENUMERATOR)
    iid = _guid(IID_IMMDEVICE_ENUMERATOR)
    ptr = ctypes.c_void_p()
    hr = ole32.CoCreateInstance(
        ctypes.byref(clsid), None, CLSCTX_ALL, ctypes.byref(iid),
        ctypes.byref(ptr),
    )
    if hr != 0 or not ptr.value:
        raise OSError(f"CoCreateInstance failed (hr=0x{hr & 0xFFFFFFFF:08X})")
    enumerator = _Com(ptr)

    collection = ctypes.c_void_p()
    hr = enumerator.method(
        3, ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_void_p)
    )(EDATAFLOW_RENDER, DEVICE_STATE_ACTIVE, ctypes.byref(collection))
    if hr != 0 or not collection.value:
        raise OSError(
            f"EnumAudioEndpoints failed (hr=0x{hr & 0xFFFFFFFF:08X})"
        )

    coll = _Com(collection)
    count = ctypes.c_uint32()
    hr = coll.method(3, ctypes.POINTER(ctypes.c_uint32))(ctypes.byref(count))
    if hr != 0:
        raise OSError(f"GetCount failed (hr=0x{hr & 0xFFFFFFFF:08X})")

    endpoints = []
    for index in range(count.value):
        device = ctypes.c_void_p()
        hr = coll.method(4, ctypes.c_uint32, ctypes.POINTER(ctypes.c_void_p))(
            index, ctypes.byref(device)
        )
        if hr != 0 or not device.value:
            continue
        name = _friendly_name(device)
        if match.lower() not in name.lower():
            continue
        endpoints.append((name, _active_volume(device)))
    return endpoints


def _empty_guid() -> GUID:
    return GUID()  # zero-initialised


def _windows_info(name: str, vol) -> str:
    if vol is None:
        return f"{name}: no IAudioEndpointVolume"

    def failed(hr):
        return hr != 0 and f"{name}: query failed (hr=0x{hr & 0xFFFFFFFF:08X})"

    hw = ctypes.c_uint32()
    hr = vol.method(19, ctypes.POINTER(ctypes.c_uint32))(ctypes.byref(hw))
    if failed(hr):
        return failed(hr)
    lo, hi, step = ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
    hr = vol.method(
        20,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
    )(ctypes.byref(lo), ctypes.byref(hi), ctypes.byref(step))
    if failed(hr):
        return failed(hr)
    cur = ctypes.c_float()
    hr = vol.method(9, ctypes.POINTER(ctypes.c_float))(ctypes.byref(cur))
    if failed(hr):
        return failed(hr)
    mute = ctypes.c_int()
    hr = vol.method(15, ctypes.POINTER(ctypes.c_int))(ctypes.byref(mute))
    if failed(hr):
        return failed(hr)
    return (
        f"{name}: hw=0x{hw.value:X} range=[{lo.value},{hi.value}] "
        f"step={step.value} scalar={cur.value:.3f} mute={mute.value}"
    )


def _windows_set_volume(vol, scalar: float) -> str:
    before = ctypes.c_float()
    vol.method(9, ctypes.POINTER(ctypes.c_float))(ctypes.byref(before))
    ctx = _empty_guid()
    hr = vol.method(7, ctypes.c_float, ctypes.POINTER(GUID))(
        ctypes.c_float(scalar), ctypes.byref(ctx)
    )
    after = ctypes.c_float()
    vol.method(9, ctypes.POINTER(ctypes.c_float))(ctypes.byref(after))
    if hr != 0:
        return f"set volume failed (hr=0x{hr & 0xFFFFFFFF:08X})"
    return f"volume {before.value:.3f} -> {after.value:.3f}"


def _windows_set_mute(vol, mute: bool) -> str:
    ctx = _empty_guid()
    hr = vol.method(14, ctypes.c_int, ctypes.POINTER(GUID))(
        1 if mute else 0, ctypes.byref(ctx)
    )
    now = ctypes.c_int()
    vol.method(15, ctypes.POINTER(ctypes.c_int))(ctypes.byref(now))
    if hr != 0:
        return f"set mute failed (hr=0x{hr & 0xFFFFFFFF:08X})"
    return f"mute={now.value}"


def _load_sounddevice():
    try:
        import sounddevice as sd
    except (ImportError, OSError) as exc:
        pip = "pip install sounddevice"
        if isinstance(exc, ImportError):
            hint = pip
        elif sys.platform == "win32":
            hint = f"{pip} (bundles PortAudio)"
        elif sys.platform == "darwin":
            hint = f"{pip} or brew install portaudio"
        else:
            hint = f"{pip} or apt install libportaudio2"
        sys.exit(f"sounddevice/PortAudio not available ({exc}); {hint}")
    return sd


def _output_devices():
    sd = _load_sounddevice()
    return [
        (i, d)
        for i, d in enumerate(sd.query_devices())
        if d["max_output_channels"] > 0
    ]


def _matching_devices(match: str):
    return [
        (i, d)
        for i, d in _output_devices()
        if match.lower() in d["name"].lower()
    ]


def _print_devices(match: str) -> bool:
    devices = _output_devices()
    print("--- output devices (sounddevice) ---")
    matched = False
    for index, dev in devices:
        hit = match.lower() in dev["name"].lower()
        matched = matched or hit
        mark = " *" if hit else ""
        rate = float(dev.get("default_samplerate") or 0)
        print(
            f"  [{index}] {dev['name']}{mark} "
            f"ch={dev['max_output_channels']} sr={rate:.0f}"
        )
    if not matched:
        print(f"no output device matching {match!r}")
    return matched


def _portable_hints() -> None:
    print("hardware volume/mute is not exposed portably; use the OS mixer:")
    if sys.platform == "darwin":
        print("  osascript -e 'set volume output volume 50'   (system output)")
        print("  or set the USB device level in Audio MIDI Setup")
    else:
        print("  pactl set-sink-volume @DEFAULT_SINK@ 50%    (PulseAudio/PipeWire)")
        print("  amixer -c <card> sset 'PCM' 50%             (ALSA)")
    print("use --play to verify that the device actually outputs audio")


def _play_tone(args) -> bool:
    try:
        import numpy as np
    except ImportError as exc:
        sys.exit(f"numpy is required for --play: {exc}")
    sd = _load_sounddevice()

    hits = _matching_devices(args.match)
    if not hits:
        print(f"no output device matching {args.match!r}; not playing")
        return False
    device, info = hits[0]

    # Do not force 32 kHz: the speaker may only accept its default rate.
    rate = int(info.get("default_samplerate") or 44100)
    seconds = max(args.seconds, 0.1)
    frames = int(rate * seconds)
    t = np.arange(frames, dtype=np.float64) / rate
    tone = (0.2 * np.sin(2.0 * np.pi * TONE_HZ * t)).astype(np.float32)
    fade = min(int(rate * 0.02), frames)
    if 0 < fade < frames:
        ramp = np.linspace(0.0, 1.0, fade, dtype=np.float32)
        tone[:fade] *= ramp
        tone[-fade:] *= ramp[::-1]

    print(f"playing {TONE_HZ:.0f} Hz for {seconds:.1f}s on device [{device}]")
    try:
        sd.play(tone, rate, device=device, blocking=True)
    except sd.PortAudioError as exc:
        sys.exit(f"playback failed on device [{device}]: {exc}")
    return True


def _volume_scalar(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a number: {text!r}")
    if not 0.0 <= value <= 1.0:
        raise argparse.ArgumentTypeError("volume must be between 0 and 1")
    return value


def _seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a number: {text!r}")
    if not math.isfinite(value) or value <= 0.0:
        raise argparse.ArgumentTypeError("duration must be a positive number")
    if value > 60.0:
        raise argparse.ArgumentTypeError("duration must be at most 60 s")
    return value


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Test the Music Box USB speaker (Core Audio volume on Windows)."
    )
    ap.add_argument("--volume", type=_volume_scalar, default=None,
                    help="volume scalar 0..1 (0.5 if omitted, Windows only)")
    ap.add_argument("--mute", action="store_true",
                    help="mute the matched endpoint; also sets --volume "
                         "(default 0.5 when omitted), Windows only")
    ap.add_argument("--play", action="store_true",
                    help="play a short test tone through the matched device")
    ap.add_argument("--seconds", type=_seconds, default=2.0,
                    help="test-tone duration (default 2 s, with --play)")
    ap.add_argument("--match", default=MATCH,
                    help=f"device name substring (default {MATCH!r})")
    ap.add_argument("--list", action="store_true",
                    help="list output devices and exit")
    args = ap.parse_args(argv)

    if args.list:
        _print_devices(args.match)
        return 0

    status = 0
    if sys.platform == "win32":
        core_audio_failed = False
        try:
            endpoints = _windows_endpoints(args.match)
        except OSError as exc:
            print(f"Core Audio unavailable: {exc}")
            core_audio_failed = True
            endpoints = []

        if endpoints:
            print("--- Music Box render endpoints ---")
            for name, vol in endpoints:
                print(_windows_info(name, vol))
            # Match the old script's Find(): act on the first usable endpoint.
            target = next((e for e in endpoints if e[1] is not None), None)
            if target is None:
                print(f"{args.match!r}: no matched endpoint exposes "
                      "IAudioEndpointVolume")
                status = 1
            else:
                name, vol = target
                scalar = 0.5 if args.volume is None else args.volume
                result = _windows_set_volume(vol, scalar)
                print(f"{name}: {result}")
                if result.startswith("set "):
                    status = 1
                if args.mute:
                    result = _windows_set_mute(vol, True)
                    print(f"{name}: {result}")
                    if result.startswith("set "):
                        status = 1
        elif core_audio_failed:
            status = 1
        else:
            print(f"no Windows render endpoint matching {args.match!r}")
            _print_devices(args.match)
            status = 1
    else:
        if not _print_devices(args.match):
            status = 1
        _portable_hints()
        if args.mute or args.volume is not None:
            print("note: --volume/--mute are Windows-only and were ignored",
                  file=sys.stderr)

    if args.play and not _play_tone(args):
        status = 1
    return status


if __name__ == "__main__":
    sys.exit(main())
