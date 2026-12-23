# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify episode boundaries, physical object trajectories, clock alignment, and rendered movement."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import av
import numpy as np
import pyarrow.parquet as pq
from ovannotators import DiskBackend, DiskBackendConfig, validate_groot_lerobot_v2

NUM_EPISODES = 2


def main() -> None:
    """Run physics episodes and validate their persisted samples and videos."""
    with tempfile.TemporaryDirectory(prefix="episode_test_") as directory:
        root = Path(directory).resolve()
        output = root / "dataset"
        # Pass a relative --output, resolved against the run's working directory. Run from the temporary directory's
        # parent: on Windows the directory a process runs in cannot be removed, and cleanup failed with WinError 32 on
        # it when the run used the temporary directory itself.
        result = subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--output",
                str(output.relative_to(root.parent)),
                "--num-episodes",
                str(NUM_EPISODES),
            ],
            cwd=root.parent,
            stdout=subprocess.PIPE,
            text=True,
            check=True,
            timeout=550,
        )
        print(result.stdout, end="")
        assert f"Output directory: {output}" in result.stdout.splitlines()
        dataset = output / "dataset"
        backend = DiskBackend(DiskBackendConfig(root_dir=dataset))
        validation = validate_groot_lerobot_v2(backend)
        assert validation.serialization == validation.structural == "passed", validation.messages
        assert (dataset / "_ovannotators/_SUCCESS").is_file()
        replay = json.loads((output / "replay/manifest.json").read_text())
        assert len(replay["episodes"]) == NUM_EPISODES and replay["fps"] == 30
        assert {body["name"] for body in replay["bodies"]} == {"cube", "sphere"}
        for episode in replay["episodes"]:
            assert (output / episode["scene"]).is_file()
            assert (output / episode["data"]).is_file()
            assert (output / episode["video"]).is_file()
        info = json.loads((dataset / "meta/info.json").read_text())
        episodes = [json.loads(line) for line in (dataset / "meta/episodes.jsonl").read_text().splitlines()]
        assert info["total_episodes"] == info["total_videos"] == len(episodes) == NUM_EPISODES
        features = info["features"]["observation.state"]["names"]
        assert len(features) == 26
        assert info["features"]["action"]["names"] == ["simulation.running"]
        starts = []
        previous_index = -1
        total_frames = 0
        for index, episode in enumerate(episodes):
            assert episode["episode_id"] == f"episode-{index:03d}"
            rows = pq.read_table(dataset / f"data/chunk-000/episode_{index:06d}.parquet").to_pylist()
            count = len(rows)
            assert count == episode["length"] and 30 <= count <= 120
            assert [row["frame_index"] for row in rows] == list(range(count))
            assert {row["episode_index"] for row in rows} == {index}
            assert [row["index"] for row in rows] == list(range(previous_index + 1, previous_index + count + 1))
            previous_index = rows[-1]["index"]
            total_frames += count
            times = np.array([row["timestamp_ns"] for row in rows])
            # The camera renders no frame at time zero, so sampling starts at the first frame time.
            expected_times = np.rint(np.arange(1, count + 1) * 1_000_000_000 / 30).astype(np.int64)
            # Rational scheduling keeps samples on the frame cadence to nanosecond precision.
            np.testing.assert_allclose(times, expected_times, rtol=0, atol=1)
            assert np.all(np.diff(times) > 0)
            # The episode's clock starts at its first sample.
            np.testing.assert_allclose([row["timestamp"] for row in rows], (times - times[0]) / 1e9, atol=1e-6)
            # Physics has advanced by every sample.
            assert all(row["action"] == [1.0] for row in rows)
            state = np.array([row["observation.state"] for row in rows])
            assert np.isfinite(state).all()
            starts.append(state[0, [2, 15]])
            for name in ("cube", "sphere"):
                height = state[:, features.index(f"{name}.position.z")]
                vertical_velocity = state[:, features.index(f"{name}.linear_velocity.z")]
                assert height[0] > 1.5
                assert height[-1] < 0.5 and height[0] - height[-1] > 1.0
                assert vertical_velocity.min() < -1.0
                assert abs(vertical_velocity[-1]) < 0.02
                # Before impact, the saved displacement must agree with the measured velocity.
                assert np.all(np.diff(height[:10]) < 0)
                finite_difference = np.diff(height[:10]) * 30
                average_velocity = (vertical_velocity[:9] + vertical_velocity[1:10]) / 2
                np.testing.assert_allclose(finite_difference, average_velocity, atol=0.05)
                orientation_columns = [features.index(f"{name}.orientation.{axis}") for axis in "xyzw"]
                np.testing.assert_allclose(np.linalg.norm(state[:, orientation_columns], axis=1), 1.0, atol=1e-4)
            video_path = dataset / f"videos/chunk-000/observation.images.front/episode_{index:06d}.mp4"
            with av.open(str(video_path)) as container:
                assert float(container.streams.video[0].average_rate) == 30
                frames = list(container.decode(video=0))
                assert len(frames) == count
                images = [frames[position].to_ndarray(format="rgb24") for position in (0, count // 2, count - 1)]
                assert all(image.shape == (320, 480, 3) for image in images)
                assert all(int(image.max()) - int(image.min()) > 30 for image in images)
                assert np.abs(images[0].astype(float) - images[-1]).mean() > 1.0
                # Orange and blue object pixels should move downward with their recorded world heights.
                for color in ("orange", "blue"):
                    centers = []
                    for image in (images[0], images[-1]):
                        pixels = image.astype(np.int16)
                        mask = (
                            (pixels[..., 0] > pixels[..., 2] + 30)
                            if color == "orange"
                            else (pixels[..., 2] > pixels[..., 0] + 30)
                        )
                        assert mask.sum() > 50
                        centers.append(float(np.where(mask)[0].mean()))
                    assert centers[-1] > centers[0] + 10
        assert info["total_frames"] == total_frames
        np.testing.assert_allclose(starts[1] - starts[0], [0.4, 0.4], atol=1e-5)

        # Replacing a longer recording must update the data, checksums and replay bundle together.
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("main.py")),
                "--output",
                str(output),
                "--num-episodes",
                "1",
                "--overwrite",
            ],
            check=True,
            timeout=270,
        )
        validation = validate_groot_lerobot_v2(DiskBackend(DiskBackendConfig(root_dir=dataset)))
        assert validation.serialization == validation.structural == "passed", validation.messages
        info = json.loads((dataset / "meta/info.json").read_text())
        assert info["total_episodes"] == info["total_videos"] == 1
        replay = json.loads((output / "replay/manifest.json").read_text())
        (episode,) = replay["episodes"]
        assert episode["episode_index"] == 0
        for key in ("scene", "data", "video"):
            assert (output / episode[key]).is_file()
        assert not list(output.rglob("episode_000001.*"))
    print("Episode output validation passed.")


if __name__ == "__main__":
    main()
