"""Summarize crane telemetry and plot its time-series measurements."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

from ams_personal.constants import CRANE


class CraneAnalyzer:
    """Load, summarize, and plot a decoded crane telemetry CSV."""

    def load(self, input_file: Path) -> pd.DataFrame:
        data = pd.read_csv(input_file)
        data["time"] = pd.to_datetime(
            data["inner_timestamp_ns"],
            unit="ns",
            utc=True,
        )
        data["timestamp_delay_ms"] = (
            data["outer_timestamp_ns"] - data["inner_timestamp_ns"]
        ) / CRANE.timestamp_units_per_millisecond
        data["interval_ms"] = (
            data["inner_timestamp_ns"].diff()
            / CRANE.timestamp_units_per_millisecond
        )
        return data

    @staticmethod
    def print_summary(data: pd.DataFrame) -> None:
        print("\n========== DATASET SUMMARY ==========")
        print("Total records:", len(data))
        print("\nMeasurement ranges:")
        print(data[list(CRANE.measurement_columns)].describe())
        print("\nTimestamp delay statistics:")
        print(data["timestamp_delay_ms"].describe())
        print("\nMeasurement interval statistics:")
        print(data["interval_ms"].describe())
        print("\nUnique measurement counts:")
        for column in CRANE.measurement_columns:
            print(column, ":", data[column].nunique())

    @staticmethod
    def plot(data: pd.DataFrame, output_dir: Path, show: bool = True) -> None:
        output_dir.mkdir(parents=True, exist_ok=True)
        figure, axes = plt.subplots(
            len(CRANE.plot_measurements),
            1,
            figsize=CRANE.trajectory_figure_size,
        )

        for axis, (column, label) in zip(axes, CRANE.plot_measurements):
            axis.plot(data["time"], data[column])
            axis.set_ylabel(label)
            axis.grid(True)

        axes[-1].set_xlabel("Time (UTC)")
        figure.tight_layout()
        figure.savefig(
            output_dir / CRANE.trajectory_output_name,
            dpi=CRANE.plot_dpi,
        )

        delay_figure, delay_axis = plt.subplots(figsize=CRANE.delay_figure_size)
        delay_axis.plot(data["time"], data["timestamp_delay_ms"])
        delay_axis.set_xlabel("Time (UTC)")
        delay_axis.set_ylabel("Outer - Inner (ms)")
        delay_axis.set_title("Crane Recording Timestamp Delay")
        delay_axis.grid(True)
        delay_figure.tight_layout()
        delay_figure.savefig(
            output_dir / CRANE.delay_output_name,
            dpi=CRANE.plot_dpi,
        )

        if show:
            plt.show()
        else:
            plt.close(figure)
            plt.close(delay_figure)

    def run(
        self,
        input_file: Path = CRANE.output_file,
        output_dir: Path = CRANE.output_file.parent,
        show: bool = True,
    ) -> None:
        data = self.load(input_file)
        self.print_summary(data)
        self.plot(data, output_dir, show)
        print("\nAnalysis completed!")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=CRANE.output_file)
    parser.add_argument("--output-dir", type=Path, default=CRANE.output_file.parent)
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Save plots without opening interactive windows",
    )
    args = parser.parse_args()
    CraneAnalyzer().run(args.input, args.output_dir, show=not args.no_show)


if __name__ == "__main__":
    main()
