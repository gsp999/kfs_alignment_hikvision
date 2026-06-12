"""Hikvision industrial camera capture using MVS SDK.

Provides a simple ``HikvisionCamera`` class that wraps the Hikvision MVS
Python SDK and exposes a minimal interface for grabbing frames as numpy
arrays, suitable for plugging into cube_pose_node's capture pipeline.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from ctypes import POINTER, byref, c_ubyte, cast, memset, memmove, sizeof
from typing import Optional

import numpy as np

_MVS_ROOT = "/opt/MVS"
_MVS_PYTHON_DIR = os.path.join(_MVS_ROOT, "Samples", "64", "Python", "MvImport")

# Ensure the SDK can find its native library.
# The SDK constructs the .so path as: $MVCAM_COMMON_RUNENV/64/libMvCameraControl.so
# The actual .so lives at /opt/MVS/lib/64/libMvCameraControl.so, so we set
# MVCAM_COMMON_RUNENV to /opt/MVS/lib.
if "MVCAM_COMMON_RUNENV" not in os.environ or not os.environ["MVCAM_COMMON_RUNENV"]:
    os.environ["MVCAM_COMMON_RUNENV"] = os.path.join(_MVS_ROOT, "lib")

# Add MVS Python bindings to the import path.
if _MVS_PYTHON_DIR not in sys.path:
    sys.path.insert(0, _MVS_PYTHON_DIR)

# MVS SDK modules (runtime imports – the IDE may not resolve these).
# pyright: ignore[reportMissingImports]
from CameraParams_header import (  # type: ignore[import-untyped]
    MV_CC_DEVICE_INFO,
    MV_CC_DEVICE_INFO_LIST,
    MV_FRAME_OUT,
    MV_FRAME_OUT_INFO_EX,
)
import MvCameraControl_class  # type: ignore[import-untyped]  # noqa: E402 – for constants via getattr
from MvCameraControl_class import MvCamera  # type: ignore[import-untyped]  # noqa: E402
from PixelType_header import (  # type: ignore[import-untyped]  # noqa: E402
    PixelType_Gvsp_BayerBG8,
    PixelType_Gvsp_BayerGB8,
    PixelType_Gvsp_BayerGR8,
    PixelType_Gvsp_BayerRG8,
    PixelType_Gvsp_BGR8_Packed,
    PixelType_Gvsp_Mono8,
    PixelType_Gvsp_Mono10,
    PixelType_Gvsp_Mono10_Packed,
    PixelType_Gvsp_Mono12,
    PixelType_Gvsp_Mono12_Packed,
    PixelType_Gvsp_Mono14,
    PixelType_Gvsp_Mono16,
    PixelType_Gvsp_RGB8_Packed,
)

# SDK constants (defined in MvCameraControl_class module, resolved via getattr for IDE safety)
_MCC = MvCameraControl_class
MV_GIGE_DEVICE = getattr(_MCC, "MV_GIGE_DEVICE", 0x1)  # type: ignore[arg-type]
MV_USB_DEVICE = getattr(_MCC, "MV_USB_DEVICE", 0x2)  # type: ignore[arg-type]
MV_GENTL_GIGE_DEVICE = getattr(_MCC, "MV_GENTL_GIGE_DEVICE", 0x4)  # type: ignore[arg-type]
MV_GENTL_CAMERALINK_DEVICE = getattr(_MCC, "MV_GENTL_CAMERALINK_DEVICE", 0x8)  # type: ignore[arg-type]
MV_GENTL_CXP_DEVICE = getattr(_MCC, "MV_GENTL_CXP_DEVICE", 0x10)  # type: ignore[arg-type]
MV_GENTL_XOF_DEVICE = getattr(_MCC, "MV_GENTL_XOF_DEVICE", 0x20)  # type: ignore[arg-type]
MV_TRIGGER_MODE_OFF = getattr(_MCC, "MV_TRIGGER_MODE_OFF", 0)  # type: ignore[arg-type]

# ---------------------------------------------------------------------------
# Pixel-format helpers
# ---------------------------------------------------------------------------

_MONO_FORMATS = frozenset(
    {
        PixelType_Gvsp_Mono8,
        PixelType_Gvsp_Mono10,
        PixelType_Gvsp_Mono10_Packed,
        PixelType_Gvsp_Mono12,
        PixelType_Gvsp_Mono12_Packed,
        PixelType_Gvsp_Mono14,
        PixelType_Gvsp_Mono16,
    }
)


def _to_bgr(buf: bytes, width: int, height: int, pixel_type: int):
    """Convert a raw MVS frame buffer to a BGR (or gray) numpy array."""
    import cv2  # lazy – avoid overhead if never used

    np_arr = np.frombuffer(buf, dtype=np.uint8)

    if pixel_type in _MONO_FORMATS:
        # Mono images: reshape to (H, W), then let the caller decide grayscale.
        if pixel_type == PixelType_Gvsp_Mono8:
            return np_arr.reshape((height, width))
        elif pixel_type in (PixelType_Gvsp_Mono10, PixelType_Gvsp_Mono12):
            return np_arr.reshape((height, width))
        elif pixel_type in (PixelType_Gvsp_Mono10_Packed, PixelType_Gvsp_Mono12_Packed):
            return np_arr.reshape((height, width))
        elif pixel_type == PixelType_Gvsp_Mono14:
            return np_arr.reshape((height, width))
        elif pixel_type == PixelType_Gvsp_Mono16:
            return np_arr.view(np.uint16).reshape((height, width))
        else:
            return np_arr.reshape((height, width))

    if pixel_type == PixelType_Gvsp_BGR8_Packed:
        return np_arr.reshape((height, width, 3))

    if pixel_type == PixelType_Gvsp_RGB8_Packed:
        rgb = np_arr.reshape((height, width, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    # Bayer patterns
    bayer_map = {
        PixelType_Gvsp_BayerRG8: cv2.COLOR_BayerRG2BGR,
        PixelType_Gvsp_BayerGR8: cv2.COLOR_BayerGR2BGR,
        PixelType_Gvsp_BayerBG8: cv2.COLOR_BayerBG2BGR,
        PixelType_Gvsp_BayerGB8: cv2.COLOR_BayerGB2BGR,
    }
    if pixel_type in bayer_map:
        raw = np_arr.reshape((height, width))
        return cv2.cvtColor(raw, bayer_map[pixel_type])

    # Fallback: return reshaped buffer (may be garbled visually, but won't crash).
    if np_arr.size == width * height:
        return np_arr.reshape((height, width))
    elif np_arr.size == width * height * 3:
        return np_arr.reshape((height, width, 3))

    return np_arr  # last resort


# ---------------------------------------------------------------------------
# Camera wrapper
# ---------------------------------------------------------------------------


class HikvisionCamera:
    """Thin wrapper around a single Hikvision MVS camera.

    Typical usage::

        cam = HikvisionCamera(index=0)
        cam.open()
        cam.start_grabbing()
        frame, frame_id = cam.get_frame(timeout_ms=1000)
        cam.stop_grabbing()
        cam.close()
    """

    def __init__(
        self,
        index: int = 0,
        exposure_time: float = 5000.0,
        gain: float = 0.0,
        frame_rate: float = 30.0,
    ):
        self._index = index
        self._exposure_time = exposure_time
        self._gain = gain
        self._frame_rate = frame_rate

        self._device_list: Optional[MV_CC_DEVICE_INFO_LIST] = None
        self._cam: Optional[MvCamera] = None
        self._opened = False
        self._grabbing = False

        self._frame_lock = threading.Lock()
        self._latest_frame: Optional[bytes] = None
        self._latest_frame_info: Optional[MV_FRAME_OUT_INFO_EX] = None

        # SDK-level init (once per process – handles repeated calls gracefully).
        MvCamera.MV_CC_Initialize()
        self._enumerate()

    # ------------------------------------------------------------------
    # Enumeration
    # ------------------------------------------------------------------

    def _enumerate(self):
        device_list = MV_CC_DEVICE_INFO_LIST()
        n_layer_type = (
            MV_GIGE_DEVICE | MV_USB_DEVICE | MV_GENTL_CAMERALINK_DEVICE
            | MV_GENTL_CXP_DEVICE | MV_GENTL_XOF_DEVICE
        )
        ret = MvCamera.MV_CC_EnumDevices(n_layer_type, device_list)
        if ret != 0:
            raise RuntimeError(f"MV_CC_EnumDevices failed: 0x{ret:x}")
        if device_list.nDeviceNum == 0:
            raise RuntimeError("No Hikvision camera found")
        if self._index >= device_list.nDeviceNum:
            raise RuntimeError(
                f"Camera index {self._index} out of range "
                f"(found {device_list.nDeviceNum} device(s))"
            )
        self._device_list = device_list
        self._device_count = device_list.nDeviceNum

    @property
    def device_count(self) -> int:
        return self._device_count

    # ------------------------------------------------------------------
    # Open / Close
    # ------------------------------------------------------------------

    def open(self):
        if self._opened:
            return

        st_device = cast(
            self._device_list.pDeviceInfo[int(self._index)],
            POINTER(MV_CC_DEVICE_INFO),
        ).contents

        self._cam = MvCamera()
        ret = self._cam.MV_CC_CreateHandle(st_device)
        if ret != 0:
            raise RuntimeError(f"MV_CC_CreateHandle failed: 0x{ret:x}")

        ret = self._cam.MV_CC_OpenDevice()
        if ret != 0:
            raise RuntimeError(f"MV_CC_OpenDevice failed: 0x{ret:x}")

        # Optimal packet size for GigE cameras
        if st_device.nTLayerType in (MV_GIGE_DEVICE, MV_GENTL_GIGE_DEVICE):
            packet_size = self._cam.MV_CC_GetOptimalPacketSize()
            if packet_size > 0:
                self._cam.MV_CC_SetIntValue("GevSCPSPacketSize", packet_size)

        # Continuous acquisition (trigger off)
        self._cam.MV_CC_SetEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF)

        # Apply user params
        if self._exposure_time > 0:
            self._cam.MV_CC_SetFloatValue("ExposureTime", float(self._exposure_time))
        if self._gain >= 0:
            self._cam.MV_CC_SetFloatValue("Gain", float(self._gain))
        if self._frame_rate > 0:
            self._cam.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", True)
            self._cam.MV_CC_SetFloatValue(
                "AcquisitionFrameRate", float(self._frame_rate)
            )

        self._opened = True

    def close(self):
        if self._grabbing:
            self.stop_grabbing()
        if self._cam is not None:
            self._cam.MV_CC_CloseDevice()
            self._cam.MV_CC_DestroyHandle()
        self._opened = False

    # ------------------------------------------------------------------
    # Grabbing
    # ------------------------------------------------------------------

    def start_grabbing(self):
        if not self._opened:
            raise RuntimeError("Camera not opened")
        if self._grabbing:
            return

        ret = self._cam.MV_CC_StartGrabbing()
        if ret != 0:
            raise RuntimeError(f"MV_CC_StartGrabbing failed: 0x{ret:x}")
        self._grabbing = True

    def stop_grabbing(self):
        if not self._grabbing:
            return
        self._cam.MV_CC_StopGrabbing()
        self._grabbing = False

    # ------------------------------------------------------------------
    # Frame acquisition
    # ------------------------------------------------------------------

    def get_frame(self, timeout_ms: int = 1000):
        """Grab one frame.

        Returns ``(numpy_array, frame_id)`` on success or ``(None, None)``
        on timeout / error.  The caller owns the returned array.
        """
        if not self._grabbing:
            return None, None

        st_out_frame = MV_FRAME_OUT()
        memset(byref(st_out_frame), 0, sizeof(st_out_frame))

        ret = self._cam.MV_CC_GetImageBuffer(st_out_frame, timeout_ms)
        if ret != 0:
            return None, None

        frame_info = st_out_frame.stFrameInfo
        width = frame_info.nWidth
        height = frame_info.nHeight
        pixel_type = frame_info.enPixelType
        frame_len = frame_info.nFrameLen
        frame_num = frame_info.nFrameNum

        # Copy raw buffer
        buf = (c_ubyte * frame_len)()
        memmove(byref(buf), st_out_frame.pBufAddr, frame_len)
        raw_bytes = bytes(buf)

        # Release SDK buffer
        self._cam.MV_CC_FreeImageBuffer(st_out_frame)

        # Convert to numpy
        img = _to_bgr(raw_bytes, width, height, pixel_type)
        return img, frame_num

    # ------------------------------------------------------------------
    # Convenience: capture-loop worker
    # ------------------------------------------------------------------

    def capture_loop(
        self,
        running_flag: threading.Event,
        frame_lock: threading.Lock,
        latest: dict,
        timeout_ms: int = 1000,
    ):
        """Blocking capture loop, designed to run in a daemon thread.

        Parameters
        ----------
        running_flag: ``threading.Event`` that is ``set()`` while the loop
                      should keep running.
        frame_lock:   held while writing into *latest*.
        latest:       dict with keys ``"frame"``, ``"stamp"``, ``"seq"``.
        timeout_ms:   poll timeout for ``MV_CC_GetImageBuffer``.
        """
        while running_flag.is_set():
            img, frame_id = self.get_frame(timeout_ms=timeout_ms)
            if img is None:
                continue
            with frame_lock:
                latest["frame"] = img
                latest["stamp"] = time.perf_counter()
                latest["seq"] = latest.get("seq", 0) + 1

    @staticmethod
    def finalize_sdk():
        """Call once at process exit to clean up SDK resources."""
        MvCamera.MV_CC_Finalize()
