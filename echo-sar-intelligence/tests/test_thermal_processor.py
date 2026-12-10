"""Tests for the thermal frame processor."""

import time
import numpy as np
import pytest

from echo_sar_intelligence.perception.sync import ThermalFrame
from echo_sar_intelligence.perception.thermal.processor import (
    ThermalProcessor,
    ThermalProcessorConfig,
)
from echo_sar_intelligence.types import GeoPosition


def _pos() -> GeoPosition:
    return GeoPosition(latitude=51.5, longitude=-0.1, altitude_m=30.0, uncertainty_m=5.0)


def _frame(temps: np.ndarray, frame_id: int = 1) -> ThermalFrame:
    return ThermalFrame(
        timestamp_ns=time.time_ns(),
        temperatures_celsius=temps.astype(np.float32),
        frame_id=frame_id,
    )


def _uniform(temp: float = 25.0) -> np.ndarray:
    """24×32 uniform temperature frame."""
    return np.full((24, 32), temp, dtype=np.float32)


class TestThermalProcessor:

    def test_uniform_background_no_detection(self) -> None:
        """All pixels at same temperature → no anomaly."""
        proc = ThermalProcessor(ThermalProcessorConfig(temporal_persistence_frames=1))
        frame = _frame(_uniform(25.0))
        events = proc.process(frame, _pos())
        assert events == []

    def test_hot_spot_triggers_detection(self) -> None:
        """A warm human-temperature hot spot should trigger an anomaly."""
        cfg = ThermalProcessorConfig(
            min_temp_delta_celsius=3.0,
            min_human_temp_celsius=32.0,
            max_human_temp_celsius=40.5,
            min_region_pixels=2,
            temporal_persistence_frames=1,
        )
        proc = ThermalProcessor(cfg)

        temps = _uniform(22.0)
        temps[10:13, 14:17] = 37.0  # 3×3 = 9 hot pixels at body temp
        frame = _frame(temps)
        events = proc.process(frame, _pos())
        assert len(events) > 0
        assert events[0].confidence > 0.0
        assert events[0].peak_temp_celsius >= 37.0

    def test_too_hot_not_detected_as_human(self) -> None:
        """Fire-temperature pixels should NOT be detected as humans."""
        cfg = ThermalProcessorConfig(
            max_human_temp_celsius=40.5,
            min_region_pixels=2,
            temporal_persistence_frames=1,
        )
        proc = ThermalProcessor(cfg)
        temps = _uniform(22.0)
        temps[10:13, 14:17] = 200.0  # Fire — way too hot
        frame = _frame(temps)
        events = proc.process(frame, _pos())
        assert events == []

    def test_too_cool_not_detected(self) -> None:
        """Cold anomaly should NOT trigger detection."""
        cfg = ThermalProcessorConfig(
            min_human_temp_celsius=32.0,
            min_region_pixels=2,
            temporal_persistence_frames=1,
        )
        proc = ThermalProcessor(cfg)
        temps = _uniform(22.0)
        temps[10:12, 14:16] = 28.0  # Cool anomaly — below human min
        frame = _frame(temps)
        events = proc.process(frame, _pos())
        assert events == []

    def test_temporal_persistence_gate(self) -> None:
        """Detection requires multiple frames before firing."""
        cfg = ThermalProcessorConfig(
            min_region_pixels=2,
            temporal_persistence_frames=3,
        )
        proc = ThermalProcessor(cfg)

        temps = _uniform(22.0)
        temps[10:13, 14:17] = 37.0

        # First two frames — should NOT fire
        for i in range(2):
            events = proc.process(_frame(temps, frame_id=i + 1), _pos())
            assert events == [], f"Should not fire on frame {i+1}"

        # Third frame — should fire
        events = proc.process(_frame(temps, frame_id=3), _pos())
        assert len(events) > 0

    def test_callback_invoked(self) -> None:
        """on_anomaly callback should be invoked when anomaly confirmed."""
        received = []
        cfg = ThermalProcessorConfig(min_region_pixels=2, temporal_persistence_frames=1)
        proc = ThermalProcessor(cfg, on_anomaly=received.append)

        temps = _uniform(22.0)
        temps[10:13, 14:17] = 37.0
        proc.process(_frame(temps), _pos())
        assert len(received) > 0

    def test_anomaly_confidence_in_range(self) -> None:
        cfg = ThermalProcessorConfig(min_region_pixels=2, temporal_persistence_frames=1)
        proc = ThermalProcessor(cfg)
        temps = _uniform(22.0)
        temps[10:13, 14:17] = 37.0
        events = proc.process(_frame(temps), _pos())
        if events:
            assert 0.0 <= events[0].confidence <= 1.0
