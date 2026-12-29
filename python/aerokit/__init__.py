"""AeroKit C++20 zero-heap GNC SDK Python package."""

from ._aerokit import (
    MAX_DETECTIONS,
    MAX_TRACKS,
    REAL_DTYPE,
    VISION_MAX_PACKET_BYTES,
    AttitudeResult,
    Detection2DCore,
    DetectionWire,
    GuidanceController3DCore,
    GuidanceMode,
    GuidanceStatus,
    OCSORTCore,
    OglSingerFovParams,
    ParsedDetectionFrame,
    PropagatedTargetState,
    PursuitResult,
    TargetInEKFCore,
    TrackOutputCore,
    VisionUartParser,
    crc16_ccitt,
    encode_detection_packet,
    is_eigen_no_malloc_compiled,
    propagate_target_state,
)

# Short SDK aliases matching roadmap naming
Detection2D = Detection2DCore
TrackOutput = TrackOutputCore
OCSORT = OCSORTCore
InEKF = TargetInEKFCore
OGLSingerFOV = GuidanceController3DCore
UartParser = VisionUartParser

__all__ = [
    "MAX_DETECTIONS",
    "MAX_TRACKS",
    "REAL_DTYPE",
    "VISION_MAX_PACKET_BYTES",
    "AttitudeResult",
    "Detection2D",
    "Detection2DCore",
    "DetectionWire",
    "GuidanceController3DCore",
    "GuidanceMode",
    "GuidanceStatus",
    "InEKF",
    "OCSORT",
    "OCSORTCore",
    "OGLSingerFOV",
    "OglSingerFovParams",
    "ParsedDetectionFrame",
    "PropagatedTargetState",
    "PursuitResult",
    "TargetInEKFCore",
    "TrackOutput",
    "TrackOutputCore",
    "UartParser",
    "VisionUartParser",
    "crc16_ccitt",
    "encode_detection_packet",
    "is_eigen_no_malloc_compiled",
    "propagate_target_state",
]
