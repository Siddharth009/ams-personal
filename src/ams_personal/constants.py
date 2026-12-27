"""Project paths, protocol values, defaults, and documented assumptions."""

from dataclasses import dataclass
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DATA_DIR = PROJECT_ROOT / "data"
OUTPUT_DIR = PROJECT_ROOT / "outputs"


@dataclass(frozen=True)
class CraneConstants:
    input_file: Path = DATA_DIR / "Crane" / "data.bin"
    output_file: Path = OUTPUT_DIR / "crane_telemetry.csv"
    wrapper_field_size_bytes: int = 8
    wrapper_integer_format: str = ">Q"
    packet_size_bytes: int = 64
    measurements_offset_bytes: int = 6
    timestamp_offset_bytes: int = 48
    measurements_format: str = "<H I i i i i"
    timestamp_format: str = "<Q"
    position_units_per_meter: float = 1000.0
    rotation_units_per_degree: float = 100.0
    timestamp_units_per_second: float = 1_000_000_000.0
    timestamp_units_per_millisecond: float = 1_000_000.0
    measurement_columns: tuple[str, ...] = (
        "load_height_m",
        "crane_pos_m",
        "trolley_pos_m",
        "trolley_rot_deg",
        "hoist_pos_m",
    )
    plot_measurements: tuple[tuple[str, str], ...] = (
        ("crane_pos_m", "Crane Position (m)"),
        ("trolley_pos_m", "Trolley Position (m)"),
        ("trolley_rot_deg", "Trolley Rotation (degrees)"),
        ("hoist_pos_m", "Hoist Position (m)"),
    )
    trajectory_output_name: str = "crane_trajectory.png"
    delay_output_name: str = "crane_timestamp_delay.png"
    trajectory_figure_size: tuple[int, int] = (14, 12)
    delay_figure_size: tuple[int, int] = (14, 4)
    plot_dpi: int = 150


@dataclass(frozen=True)
class LidarConstants:
    sensor_ids: tuple[str, ...] = (
        "Sensor122448001690",
        "Sensor122449000982",
        "Sensor122450000300",
        "Sensor122451000631",
    )
    default_sensor_id: str = "Sensor122448001690"
    recording_filename: str = "data.bin"
    decoded_output_directory: str = "decoded"
    map_output_directory: str = "kiss_icp"
    scan_summary_filename: str = "scan_summary.csv"
    decoder_report_filename: str = "decoder_report.txt"
    map_filename: str = "accumulated_map.ply"
    map_poses_filename: str = "kiss_icp_poses.csv"
    map_svg_filename: str = "accumulated_map_visualization.svg"
    map_png_filename: str = "accumulated_map_visualization.png"
    map_report_filename: str = "kiss_icp_report.txt"
    required_metadata_files: tuple[str, ...] = (
        "beam.json",
        "conf.json",
        "lidar_data_format.json",
    )
    metadata_files: tuple[str, ...] = (
        "beam.json",
        "conf.json",
        "lidar_data_format.json",
        "ptp.json",
        "ptp_profile.json",
    )
    wrapped_header_size_bytes: int = 16
    wrapped_header_format: str = ">QQ"
    maximum_packet_size_bytes: int = 100_000
    timestamp_units_per_second: float = 1_000_000_000.0
    coordinate_count: int = 3
    expected_columns_per_frame: int = 1024
    expected_pixels_per_column: int = 32
    columns_per_packet: int = 16
    recording_frames_per_second: int = 10
    preview_scan_count: int = 10
    preview_filename_prefix: str = "scan_"
    inspection_word_count: int = 20
    inspection_column_sample_count: int = 3
    inspection_header_sample_bytes: int = 16
    inspection_measurement_sample_bytes: int = 24
    invalid_packet_log_limit: int = 5
    progress_log_scan_interval: int = 100
    identity_lidar_to_sensor_transform: tuple[float, ...] = (
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    )
    calibration_is_verified: bool = False
    calibration_note: str = (
        "Identity transform is provisional; supplied files do not contain "
        "the complete factory calibration."
    )
    height_color_stops: tuple[tuple[int, int, int], ...] = (
        (35, 83, 180),
        (40, 190, 190),
        (235, 205, 55),
        (210, 65, 50),
    )
    height_color_percentiles: tuple[int, int] = (2, 98)
    color_channel_max: float = 255.0
    viewer_point_size: float = 2.5
    viewer_width: int = 1280
    viewer_height: int = 800
    viewer_background_rgb: tuple[float, float, float] = (0.06, 0.08, 0.10)
    coordinate_frame_scale: float = 0.1
    coordinate_frame_min_size: float = 0.1
    ply_float_format: str = "%.5f %.5f %.5f"
    kiss_icp_max_range_m: float = 100.0
    kiss_icp_deskew: bool = True
    map_voxel_size_m: float = 0.25
    map_merge_every_scans: int = 50
    map_max_plot_points: int = 150_000
    map_random_seed: int = 42
    kiss_icp_version: str = "1.3.0"
    svg_azimuth_degrees: float = 45.0
    svg_elevation_degrees: float = 25.0
    svg_grid_divisions: int = 5
    svg_panel_padding: int = 16
    svg_point_radius: float = 1.65
    svg_point_opacity: float = 0.78
    svg_title_y: int = 42
    svg_subtitle_y: int = 70
    svg_canvas_size: tuple[int, int] = (1600, 850)
    svg_plot_panels: tuple[tuple[int, int, int, int], ...] = (
        (70, 125, 680, 620),
        (850, 125, 680, 620),
    )
    scan_timestamp_start_fraction: float = 0.0
    scan_timestamp_end_fraction: float = 1.0


CRANE = CraneConstants()
LIDAR = LidarConstants()
