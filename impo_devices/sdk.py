"""Load only the existing pinned SDK; never initialize another identity."""
from pathlib import Path
import sys


def sdk_imports():
    source = str(Path(__file__).resolve().parent.parent / "vendor/impo_gadget_sdk/linux/src")
    if source not in sys.path:
        sys.path.insert(0, source)
    from impogadget import config
    from impogadget.link_client import DeviceDescription, LinkSession, Outcome
    from impogadget.service import Service, DEFAULT_NOISE_HOST
    return config, DeviceDescription, LinkSession, Outcome, Service, DEFAULT_NOISE_HOST
